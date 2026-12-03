#pragma once

#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>
#include <esp_attr.h>
#include <esp_timer.h>
#include <string.h>

// Fast FLRC datapath adapted from OpenFLRC (Franco Arenas et al.).
// RadioLib still programs the modem. Each packet after that is one 18 MHz
// SPI burst: RadioLib's per-packet setup (and its byte-by-byte SPI HAL)
// is what held the turnaround above the stereo packet interval.
//
// Receive stays in continuous RX. The FIFO is copied and the IRQ is cleared
// before the caller parses audio, which is the paper's inverted pipeline.

class FlrcLink {
public:
    enum : uint32_t { kSpiHz = 18000000 };
    enum : size_t { kScratch = 132 };

    FlrcLink(SPIClass& spi, uint8_t cs, uint8_t busy, uint8_t rxEn, uint8_t txEn)
        : spi_(spi), cs_(cs), busy_(busy), rxEn_(rxEn), txEn_(txEn) {}

    void setPaIdle()
    {
        digitalWrite(rxEn_, LOW);
        digitalWrite(txEn_, LOW);
    }

    void setPaRx()
    {
        digitalWrite(txEn_, LOW);
        digitalWrite(rxEn_, HIGH);
    }

    //Activate AutoFS feature so switching to TX or RX is faster 
    bool enableAutoFs()
    {
        const uint8_t cmd[] = { RADIOLIB_SX128X_CMD_SET_AUTO_FS, 0x01 };
        return write(cmd, sizeof(cmd));
    }

    // Register 0x09CD, low nibble: how many wrong bits still count as a sync
    // match. Reset value is 4. Noise matches that, the payload then fails the
    // CRC, and the host sees -7 with the transmitter off. Bits 7:4 are left
    // as the chip set them. 0 requires an exact sync word.
    bool setSyncErrorTolerance(uint8_t bits)
    {
        if (bits > 15) {
            bits = 15;
        }
        uint8_t current = 0;
        if (!readRegister(RADIOLIB_SX128X_REG_SYNCH_ADDRESS_CONTROL, &current)) {
            return false;
        }
        const uint8_t next = (uint8_t)((current & 0xF0) | (bits & 0x0F));
        return writeRegister(RADIOLIB_SX128X_REG_SYNCH_ADDRESS_CONTROL, next);
    }

    // DIO1 rises on TxDone. The ISR only notifies the radio task.
    bool armTxIrq()
    {
        const uint16_t mask = RADIOLIB_SX128X_IRQ_TX_DONE | RADIOLIB_SX128X_IRQ_RX_TX_TIMEOUT;
        uint8_t cmd[9] = {
            RADIOLIB_SX128X_CMD_SET_DIO_IRQ_PARAMS,
            (uint8_t)(mask >> 8), (uint8_t)(mask),
            (uint8_t)(mask >> 8), (uint8_t)(mask),
            0, 0, 0, 0
        };
        return write(cmd, sizeof(cmd));
    }

    // Write the FIFO, clear the previous IRQ so DIO1 can rise again, then SetTx.
    // Returns after the command is accepted, not after the packet has gone on air.
    bool fastTransmit(const uint8_t* data, uint8_t len)
    {
        if (len == 0 || len > 127) {
            return false;
        }

        uint8_t* tx = scratchTx();
        tx[0] = RADIOLIB_SX128X_CMD_WRITE_BUFFER;
        tx[1] = 0x00;
        memcpy(tx + 2, data, len);
        if (!write(tx, len + 2)) {
            return false;
        }

        const uint8_t clear[] = { RADIOLIB_SX128X_CMD_CLEAR_IRQ_STATUS, 0xFF, 0xFF };
        if (!write(clear, sizeof(clear))) {
            return false;
        }

        digitalWrite(rxEn_, LOW);
        digitalWrite(txEn_, HIGH);
        const uint8_t setTx[] = { RADIOLIB_SX128X_CMD_SET_TX, 0x02, 0x00, 0x00 };
        if (!write(setTx, sizeof(setTx)) || !waitBusy(5000)) {
            setPaIdle();
            return false;
        }
        return true;
    }

    // Copy one fixed-length packet without leaving continuous RX.
    // RSSI is the FLRC sync RSSI (payload byte 1 of GetPacketStatus).
    bool fastReceive(uint8_t* data, uint8_t len, float* rssi, uint16_t* irq)
    {
        if (len == 0 || len > 127) {
            return false;
        }

        uint8_t* tx = scratchTx();
        uint8_t* rx = scratchRx();

        memset(tx, 0, 4);
        tx[0] = RADIOLIB_SX128X_CMD_GET_RX_BUFFER_STATUS;
        if (!read(tx, rx, 4)) {
            return false;
        }
        const uint8_t offset = rx[3];

        memset(tx, 0, len + 3);
        tx[0] = RADIOLIB_SX128X_CMD_READ_BUFFER;
        tx[1] = offset;
        if (!read(tx, rx, len + 3)) {
            return false;
        }
        memcpy(data, rx + 3, len);

        memset(tx, 0, 7);
        tx[0] = RADIOLIB_SX128X_CMD_GET_PACKET_STATUS;
        if (!read(tx, rx, 7)) {
            return false;
        }
        if (rssi != nullptr) {
            *rssi = -1.0f * (float)rx[3] / 2.0f;
        }

        memset(tx, 0, 4);
        tx[0] = RADIOLIB_SX128X_CMD_GET_IRQ_STATUS;
        if (!read(tx, rx, 4)) {
            return false;
        }
        if (irq != nullptr) {
            *irq = ((uint16_t)rx[2] << 8) | rx[3];
        }

        const uint8_t clear[] = { RADIOLIB_SX128X_CMD_CLEAR_IRQ_STATUS, 0xFF, 0xFF };
        return write(clear, sizeof(clear));
    }

private:
    bool waitBusy(uint32_t timeoutUs)
    {
        const int64_t deadline = esp_timer_get_time() + (int64_t)timeoutUs;
        while (digitalRead(busy_)) {
            if (esp_timer_get_time() > deadline) {
                return false;
            }
        }
        return true;
    }

    bool readRegister(uint16_t addr, uint8_t* value)
    {
        // ReadRegister is opcode, 16-bit address, one status byte, then data.
        const uint8_t tx[] = {
            RADIOLIB_SX128X_CMD_READ_REGISTER,
            (uint8_t)(addr >> 8),
            (uint8_t)addr,
            RADIOLIB_SX128X_CMD_NOP,
            0x00
        };
        uint8_t rx[sizeof(tx)] = {};
        if (!read(tx, rx, sizeof(tx))) {
            return false;
        }
        *value = rx[sizeof(tx) - 1];
        return true;
    }

    bool writeRegister(uint16_t addr, uint8_t value)
    {
        const uint8_t cmd[] = {
            RADIOLIB_SX128X_CMD_WRITE_REGISTER,
            (uint8_t)(addr >> 8),
            (uint8_t)addr,
            value
        };
        return write(cmd, sizeof(cmd));
    }

    bool write(const uint8_t* bytes, size_t len)
    {
        uint8_t* tx = scratchTx();
        if (bytes != tx) {
            memcpy(tx, bytes, len);
        }
        if (!waitBusy(2000)) {
            return false;
        }
        spi_.beginTransaction(SPISettings(kSpiHz, MSBFIRST, SPI_MODE0));
        digitalWrite(cs_, LOW);
        spi_.writeBytes(tx, len);
        digitalWrite(cs_, HIGH);
        spi_.endTransaction();
        return true;
    }

    bool read(const uint8_t* txIn, uint8_t* rxOut, size_t len)
    {
        uint8_t* tx = scratchTx();
        uint8_t* rx = scratchRx();
        if (txIn != tx) {
            memcpy(tx, txIn, len);
        }
        if (!waitBusy(2000)) {
            return false;
        }
        spi_.beginTransaction(SPISettings(kSpiHz, MSBFIRST, SPI_MODE0));
        digitalWrite(cs_, LOW);
        spi_.transferBytes(tx, rx, len);
        digitalWrite(cs_, HIGH);
        spi_.endTransaction();
        if (rxOut != nullptr && rxOut != rx) {
            memcpy(rxOut, rx, len);
        }
        return true;
    }

    static uint8_t* scratchTx()
    {
        static uint8_t DMA_ATTR buf[kScratch];
        return buf;
    }

    static uint8_t* scratchRx()
    {
        static uint8_t DMA_ATTR buf[kScratch];
        return buf;
    }

    SPIClass& spi_;
    uint8_t cs_;
    uint8_t busy_;
    uint8_t rxEn_;
    uint8_t txEn_;
};
