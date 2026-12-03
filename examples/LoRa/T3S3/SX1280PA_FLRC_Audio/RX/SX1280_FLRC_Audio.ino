/*
  RX pipeline:
    1) DIO1 only wakes the radio task
    2) That task copies the FLRC FIFO and clears the IRQ before parsing PCM
    3) I2S master plays the interleaved stereo stream

  The copy stays in continuous RX. RadioLib's readData() drops the radio into
  standby for the whole SPI transaction, and the next packet arrives during
  that gap.
*/

#include <RadioLib.h>
#include "PcmRingBuffer.h"
#include "I2sLink.h"
#include "FlrcLink.h"

#define I2C_SDA                     18
#define I2C_SCL                     17
#define RADIO_SCLK_PIN              5
#define RADIO_MISO_PIN              3
#define RADIO_MOSI_PIN              6
#define RADIO_CS_PIN                7
#define SDCARD_MOSI                 11
#define SDCARD_MISO                 2
#define SDCARD_SCLK                 14
#define SDCARD_CS                   13
#define BOARD_LED                   37
#define LED_ON                      HIGH
#define BUTTON_PIN                  0
#define ADC_PIN                     1
#define RADIO_RST_PIN               8
#define RADIO_DIO1_PIN              9
#define RADIO_BUSY_PIN              36
#define RADIO_RX_PIN                21
#define RADIO_TX_PIN                10
#define BOARD_VARIANT_NAME          "T3-S3-SX1280PA"

#define CONFIG_RADIO_FREQ           2480.0  // RF carrier frequency in MHz. Supported range: 2400-2500 MHz.
#define CONFIG_FLRC_BIT_RATE        1300     // FLRC data rate in kbps. Supported values: 260, 325, 520, 650, 1000, or 1300.

// Comment out USE_FLRC to build the SX1280 LoRa path instead.
#define USE_FLRC

const uint8_t CONFIG_FLRC_CODING_RATE = 4;  // FLRC coding rate: 2-4 (2=1/2, 3=3/4, 4=uncoded). OpenFLRC runs uncoded.
const uint16_t CONFIG_FLRC_PREAMBLE_BITS = 16;  // FLRC preamble length in bits. Range: 4-32, in multiples of 4.
const uint8_t CONFIG_FLRC_DATA_SHAPING = RADIOLIB_SHAPING_0_5;  // FLRC Gaussian shaping: RADIOLIB_SHAPING_NONE, RADIOLIB_SHAPING_0_5, or RADIOLIB_SHAPING_1_0.

const float CONFIG_LORA_BANDWIDTH_KHZ = 1625;  // LoRa bandwidth in kHz. Supported values: 203.125, 406.25, 812.5, or 1625.
const uint8_t CONFIG_LORA_SPREADING_FACTOR = 5;  // LoRa spreading factor. Range: 5-12.
const uint8_t CONFIG_LORA_CODING_RATE = 5;  // LoRa coding-rate denominator. Range: 4-8 (coding rates 4/4 through 4/8).
const uint8_t CONFIG_LORA_SYNC_WORD = RADIOLIB_SX128X_SYNC_WORD_PRIVATE;  // LoRa sync word byte. Range: 0x00-0xFF; 0x12 is the private sync word.
const uint16_t CONFIG_LORA_PREAMBLE_SYMBOLS = 16;  // LoRa preamble length in symbols. Range: 2-65534, even values only.

/*
 * SX1280 output power range: -18 to 13 dBm. The 2.4G version without a PA
 * supports up to 13 dBm; for the built-in PA version, do not exceed 3 dBm.
 */
// Transmit output power in dBm. Keep within the SX1280 and board limits above.
#define CONFIG_RADIO_OUTPUT_POWER   0

const uint16_t SAMPLE_RATE = 22050;
const size_t PACKET_HEADER_SIZE = 4;

#if defined(USE_FLRC)
const size_t PCM_CHANNELS = 2;
const size_t FRAMES_PER_PACKET = 30;
const size_t SAMPLES_PER_PACKET = FRAMES_PER_PACKET * PCM_CHANNELS;
const uint32_t RADIO_SPI_HZ = FlrcLink::kSpiHz;
#else
const size_t PCM_CHANNELS = 1;
const size_t FRAMES_PER_PACKET = 120;
const size_t SAMPLES_PER_PACKET = FRAMES_PER_PACKET * PCM_CHANNELS;
const uint32_t RADIO_SPI_HZ = 8000000;
#endif

const size_t PACKET_SIZE = PACKET_HEADER_SIZE + SAMPLES_PER_PACKET * sizeof(int16_t);
const size_t PLAYOUT_PREROLL_SAMPLES = SAMPLES_PER_PACKET * 16;
const size_t PCM_BUFFER_SAMPLES = 4096;
const uint32_t STATS_PERIOD_MS = 1000;

SPISettings radioSpiSettings(RADIO_SPI_HZ, MSBFIRST, SPI_MODE0);
SX1280 radio = new Module(RADIO_CS_PIN, RADIO_DIO1_PIN, RADIO_RST_PIN, RADIO_BUSY_PIN, SPI, radioSpiSettings);
#if defined(USE_FLRC)
FlrcLink flrc(SPI, RADIO_CS_PIN, RADIO_BUSY_PIN, RADIO_RX_PIN, RADIO_TX_PIN);
#endif
PcmRingBuffer pcmBuffer(PCM_BUFFER_SAMPLES);

uint8_t rxPacket[PACKET_SIZE];
TaskHandle_t radioTaskHandle = nullptr;
volatile bool radioReady = false;

uint32_t expectedSequence = 0;
bool receivedFirstPacket = false;
uint32_t packetsReceived = 0;
uint32_t packetsInvalid = 0;
uint32_t packetsMissing = 0;
uint32_t packetsOutOfOrder = 0;
uint32_t receiveErrors = 0;

int16_t lastPlayedSample = 0;
uint32_t samplesPlayed = 0;

uint32_t lastGetLengthUs = 0;
uint32_t lastReadDataUs = 0;
uint32_t lastStartReceiveUs = 0;
uint32_t maxGetLengthUs = 0;
uint32_t maxReadDataUs = 0;
uint32_t maxStartReceiveUs = 0;

float rssiSum = 0.0f;
float snrSum = 0.0f;
float rssiMin = 1.0e6f;
float rssiMax = -1.0e6f;
float snrMin = 1.0e6f;
float snrMax = -1.0e6f;

bool haveArrival = false;
uint32_t lastArrivalUs = 0;
uint32_t lastIatUs = 0;
uint64_t iatSumUs = 0;
uint32_t iatCount = 0;
uint32_t iatMinUs = 0xFFFFFFFFUL;
uint32_t iatMaxUs = 0;
int32_t jitterUs = 0;

uint32_t lastStatsPacketsReceived = 0;
uint32_t lastStatsPacketsMissing = 0;
uint32_t lastStatsMs = 0;

void IRAM_ATTR setFlag(void)
{
    BaseType_t woken = pdFALSE;
    if (radioTaskHandle != nullptr) {
        vTaskNotifyGiveFromISR(radioTaskHandle, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

void audioPlayTask(void* /*pv*/)
{
#if defined(USE_FLRC)
    int16_t frames[I2S_LINK_DMA_LEN * 2];
    int16_t lastL = 0;
    int16_t lastR = 0;

    while (pcmBuffer.available() < PLAYOUT_PREROLL_SAMPLES) {
        vTaskDelay(1);
    }
    i2sLinkStart();

    while (true) {
        const size_t need = I2S_LINK_DMA_LEN * 2;
        const size_t got = pcmBuffer.popN(frames, need);
        const size_t even = got & ~((size_t)1);
        if (even >= 2) {
            lastL = frames[even - 2];
            lastR = frames[even - 1];
            lastPlayedSample = lastL;
            samplesPlayed += even / 2;
        }
        for (size_t i = even; i < need; i += 2) {
            frames[i] = lastL;
            frames[i + 1] = lastR;
        }

        size_t bytesWritten = 0;
        i2s_write(I2S_LINK_PORT, frames, need * sizeof(int16_t), &bytesWritten, portMAX_DELAY);
    }
#else
    int16_t stereo[I2S_LINK_DMA_LEN * 2];

    while (pcmBuffer.available() < PLAYOUT_PREROLL_SAMPLES) {
        vTaskDelay(1);
    }
    i2sLinkStart();

    while (true) {
        for (size_t i = 0; i < I2S_LINK_DMA_LEN; i++) {
            int16_t sample = lastPlayedSample;
            if (pcmBuffer.pop(&sample)) {
                lastPlayedSample = sample;
                samplesPlayed++;
            }
            stereo[i * 2] = lastPlayedSample;
            stereo[i * 2 + 1] = lastPlayedSample;
        }

        size_t bytesWritten = 0;
        i2s_write(I2S_LINK_PORT, stereo, sizeof(stereo), &bytesWritten, portMAX_DELAY);
    }
#endif
}

void processPacket(size_t packetLength, int state, float packetRssi, float packetSnr)
{
    if (state != RADIOLIB_ERR_NONE) {
        // Noise that passes the sync correlator fails the CRC. Count it.
        // Printing here runs on the radio task for every false detect.
        receiveErrors++;
        return;
    }

    if (packetLength != PACKET_SIZE || (packetLength - PACKET_HEADER_SIZE) % 2 != 0) {
        packetsInvalid++;
        return;
    }

    const uint32_t sequence = (uint32_t)rxPacket[0]
        | ((uint32_t)rxPacket[1] << 8)
        | ((uint32_t)rxPacket[2] << 16)
        | ((uint32_t)rxPacket[3] << 24);

    if (!receivedFirstPacket) {

        // Establish a baseline from the first valid packet.
        expectedSequence = sequence + 1;
        receivedFirstPacket = true;

    } else {

        // Unsigned subtraction handles normal uint32_t wraparound.
        const uint32_t delta = sequence - expectedSequence;

        if (delta == 0) {

            // Exactly the packet we expected.
            expectedSequence = sequence + 1;

        } else if (delta < 0x80000000UL) {

            // A forward jump: count the missing sequence numbers.
            packetsMissing += delta;
            expectedSequence = sequence + 1;

        } else {

            // Old, duplicate, or out-of-order packet.
            // Do not move expectedSequence backwards.
            packetsOutOfOrder++;
            return;
        }
    }

    packetsReceived++;

    rssiSum += packetRssi;
    snrSum += packetSnr;
    if (packetRssi < rssiMin) {
        rssiMin = packetRssi;
    }
    if (packetRssi > rssiMax) {
        rssiMax = packetRssi;
    }
    if (packetSnr < snrMin) {
        snrMin = packetSnr;
    }
    if (packetSnr > snrMax) {
        snrMax = packetSnr;
    }

    const uint32_t nowUs = micros();
    if (haveArrival) {
        const uint32_t iatUs = nowUs - lastArrivalUs;
        iatSumUs += iatUs;
        iatCount++;
        if (iatUs < iatMinUs) {
            iatMinUs = iatUs;
        }
        if (iatUs > iatMaxUs) {
            iatMaxUs = iatUs;
        }
        if (lastIatUs != 0) {
            int32_t delta = (int32_t)iatUs - (int32_t)lastIatUs;
            if (delta < 0) {
                delta = -delta;
            }
            jitterUs += (delta - jitterUs) / 16;
        }
        lastIatUs = iatUs;
    }
    lastArrivalUs = nowUs;
    haveArrival = true;

    const size_t sampleCount = (packetLength - PACKET_HEADER_SIZE) / sizeof(int16_t);
    pcmBuffer.pushN(
        reinterpret_cast<const int16_t*>(&rxPacket[PACKET_HEADER_SIZE]),
        sampleCount
    );
}

void radioReceiveTask(void* /*pv*/)
{
    while (!radioReady) {
        vTaskDelay(1);
    }

    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

#if defined(USE_FLRC)
        // A queued notify can wake us after the IRQ was already cleared.
        while (digitalRead(RADIO_DIO1_PIN) == HIGH) {
            uint32_t t0 = micros();
            float packetRssi = 0.0f;
            uint16_t irq = 0;
            const bool ok = flrc.fastReceive(rxPacket, PACKET_SIZE, &packetRssi, &irq);
            lastReadDataUs = micros() - t0;
            if (lastReadDataUs > maxReadDataUs) {
                maxReadDataUs = lastReadDataUs;
            }

            if (!ok) {
                receiveErrors++;
                t0 = micros();
                const int rxState = radio.startReceive();
                lastStartReceiveUs = micros() - t0;
                if (lastStartReceiveUs > maxStartReceiveUs) {
                    maxStartReceiveUs = lastStartReceiveUs;
                }
                if (rxState != RADIOLIB_ERR_NONE) {
                    receiveErrors++;
                }
                break;
            }

            const bool good = (irq & RADIOLIB_SX128X_IRQ_RX_DONE)
                && !(irq & (RADIOLIB_SX128X_IRQ_CRC_ERROR | RADIOLIB_SX128X_IRQ_HEADER_ERROR));
            processPacket(
                PACKET_SIZE,
                good ? RADIOLIB_ERR_NONE : RADIOLIB_ERR_CRC_MISMATCH,
                packetRssi,
                0.0f
            );
        }
#else
        uint32_t t0 = micros();
        const int state = radio.readData(rxPacket, PACKET_SIZE);
        lastReadDataUs = micros() - t0;
        if (lastReadDataUs > maxReadDataUs) {
            maxReadDataUs = lastReadDataUs;
        }

        // Packet status is cleared once RX is rearmed, so read it first.
        // FLRC has no SNR register, so getSNR() stays 0 in that mode.
        const float packetRssi = (state == RADIOLIB_ERR_NONE) ? radio.getRSSI(true) : 0.0f;
        const float packetSnr = (state == RADIOLIB_ERR_NONE) ? radio.getSNR() : 0.0f;

        t0 = micros();
        const int rxState = radio.startReceive();
        lastStartReceiveUs = micros() - t0;
        if (lastStartReceiveUs > maxStartReceiveUs) {
            maxStartReceiveUs = lastStartReceiveUs;
        }

        if (rxState != RADIOLIB_ERR_NONE) {
            receiveErrors++;
            continue;
        }

        processPacket(PACKET_SIZE, state, packetRssi, packetSnr);
#endif
    }
}

void printStats()
{
    const uint32_t nowMs = millis();
    const uint32_t elapsedMs = (lastStatsMs == 0) ? STATS_PERIOD_MS : (nowMs - lastStatsMs);
    const uint32_t rxDelta = packetsReceived - lastStatsPacketsReceived;
    const uint32_t missDelta = packetsMissing - lastStatsPacketsMissing;
    const uint32_t offeredDelta = rxDelta + missDelta;
    const uint32_t offeredTotal = packetsReceived + packetsMissing;
    const float pdrTotal = (offeredTotal == 0) ? 0.0f : (100.0f * (float)packetsReceived / (float)offeredTotal);
    const size_t payloadBytes = PACKET_SIZE - PACKET_HEADER_SIZE;
    const float kbps = (elapsedMs == 0) ? 0.0f : (8.0f * (float)rxDelta * (float)payloadBytes / (float)elapsedMs);
    const float rssiAvg = (packetsReceived == 0) ? 0.0f : (rssiSum / (float)packetsReceived);
    const float snrAvg = (packetsReceived == 0) ? 0.0f : (snrSum / (float)packetsReceived);
    const uint32_t iatAvgUs = (iatCount == 0) ? 0 : (uint32_t)(iatSumUs / iatCount);

    Serial.print(F("[RX] packets="));
    Serial.print(packetsReceived);
    Serial.print(F(" missing="));
    Serial.print(packetsMissing);
    Serial.print(F(" outOfOrder="));
    Serial.print(packetsOutOfOrder);
    Serial.print(F(" err="));
    Serial.print(receiveErrors);
    Serial.print(F(" invalid="));
    Serial.print(packetsInvalid);
    Serial.print(F(" pdr%="));
    if (offeredTotal == 0) {
        Serial.print(F("n/a"));
    } else {
        Serial.print(pdrTotal, 2);
    }
    Serial.print(F(" kbps="));
    Serial.print(kbps, 2);
    Serial.print(F(" rssi="));
    if (packetsReceived == 0) {
        Serial.print(F("n/a"));
    } else {
        Serial.print(rssiAvg, 1);
        Serial.print('/');
        Serial.print(rssiMin, 1);
        Serial.print('/');
        Serial.print(rssiMax, 1);
    }
    Serial.print(F(" snr="));
    if (packetsReceived == 0) {
        Serial.print(F("n/a"));
    } else {
        Serial.print(snrAvg, 1);
        Serial.print('/');
        Serial.print(snrMin, 1);
        Serial.print('/');
        Serial.print(snrMax, 1);
    }
    Serial.print(F(" iatUs="));
    Serial.print(lastIatUs);
    Serial.print('/');
    Serial.print(iatAvgUs);
    Serial.print('/');
    Serial.print(iatMinUs == 0xFFFFFFFFUL ? 0 : iatMinUs);
    Serial.print('/');
    Serial.print(iatMaxUs);
    Serial.print(F(" jitterUs="));
    Serial.print(jitterUs);
    Serial.print(F(" played="));
    Serial.print(samplesPlayed);
    Serial.print(F(" last="));
    Serial.print(lastPlayedSample);
    Serial.print(F(" buf="));
    Serial.print(pcmBuffer.available());
    Serial.print('/');
    Serial.print(pcmBuffer.capacity);
    Serial.print(F(" min="));
    Serial.print(pcmBuffer.windowMinOccupancy());
    Serial.print(F(" max="));
    Serial.print(pcmBuffer.windowMaxOccupancy());
    Serial.print(F(" (life "));
    Serial.print(pcmBuffer.minOccupancy());
    Serial.print('/');
    Serial.print(pcmBuffer.maxOccupancy());
    Serial.print(F(") ovf="));
    Serial.print(pcmBuffer.overflowCount());
    Serial.print(F(" und="));
    Serial.print(pcmBuffer.underflowCount());
    Serial.print(F(" lenUs="));
    Serial.print(lastGetLengthUs);
    Serial.print('/');
    Serial.print(maxGetLengthUs);
    Serial.print(F(" readUs="));
    Serial.print(lastReadDataUs);
    Serial.print('/');
    Serial.print(maxReadDataUs);
    Serial.print(F(" rxUs="));
    Serial.print(lastStartReceiveUs);
    Serial.print('/');
    Serial.println(maxStartReceiveUs);

    lastStatsPacketsReceived = packetsReceived;
    lastStatsPacketsMissing = packetsMissing;
    lastStatsMs = nowMs;
    pcmBuffer.resetOccupancyWindow();
}

void printConfiguration()
{
    Serial.println(F("[CONFIG] role=RX"));
#if defined(USE_FLRC)
    Serial.print(F("[CONFIG] mode=FLRC frequencyMHz="));
    Serial.print(CONFIG_RADIO_FREQ, 1);
    Serial.print(F(" bitrateKbps="));
    Serial.print(CONFIG_FLRC_BIT_RATE);
    Serial.print(F(" codingRate="));
    switch (CONFIG_FLRC_CODING_RATE) {
        case 2: Serial.print(F("1/2")); break;
        case 3: Serial.print(F("3/4")); break;
        case 4: Serial.print(F("uncoded")); break;
        default:
            Serial.print(F("code "));
            Serial.print(CONFIG_FLRC_CODING_RATE);
            break;
    }
    Serial.print(F(" preambleBits="));
    Serial.println(CONFIG_FLRC_PREAMBLE_BITS);
#else
    Serial.print(F("[CONFIG] mode=LoRa frequencyMHz="));
    Serial.print(CONFIG_RADIO_FREQ, 1);
    Serial.print(F(" bandwidthKHz="));
    Serial.print(CONFIG_LORA_BANDWIDTH_KHZ, 1);
    Serial.print(F(" spreadingFactor="));
    Serial.print(CONFIG_LORA_SPREADING_FACTOR);
    Serial.print(F(" codingRate=4/"));
    Serial.print(CONFIG_LORA_CODING_RATE);
    Serial.print(F(" preambleSymbols="));
    Serial.print(CONFIG_LORA_PREAMBLE_SYMBOLS);
    Serial.print(F(" syncWord="));
    Serial.println(CONFIG_LORA_SYNC_WORD == RADIOLIB_SX128X_SYNC_WORD_PRIVATE ? F("private") : F("custom"));
#endif
    Serial.print(F("[CONFIG] configuredPowerDbm="));
    Serial.print(CONFIG_RADIO_OUTPUT_POWER);
    Serial.print(F(" sampleRateHz="));
    Serial.print(SAMPLE_RATE);
    Serial.print(F(" packetBytes="));
    Serial.print(PACKET_SIZE);
    Serial.print(F(" samplesPerPacket="));
    Serial.print(SAMPLES_PER_PACKET);
    Serial.print(F(" channels="));
    Serial.print(PCM_CHANNELS);
    Serial.print(F(" pcmBufferSamples="));
    Serial.print(PCM_BUFFER_SAMPLES);
    Serial.print(F(" playoutPrerollSamples="));
    Serial.print(PLAYOUT_PREROLL_SAMPLES);
    Serial.print(F(" spiHz="));
    Serial.print(RADIO_SPI_HZ);
    Serial.print(F(" i2s=masterTx bck="));
    Serial.print(I2S_LINK_BCK_PIN);
    Serial.print(F(" ws="));
    Serial.print(I2S_LINK_WS_PIN);
    Serial.print(F(" dout="));
    Serial.println(I2S_LINK_SD_PIN);
}

void setup()
{
    Serial.begin(115200);
    delay(1500);   // adding delay so we do not miss any log statements, by giving time for the serial monitor to start
    pinMode(BOARD_LED, OUTPUT);
    SPI.begin(RADIO_SCLK_PIN, RADIO_MISO_PIN, RADIO_MOSI_PIN);

    Serial.print(F("[SX1280PA] Initializing ... "));
    int state;
#if defined(USE_FLRC)
    ConfigFLRC_t config;
    config.frequency = CONFIG_RADIO_FREQ;
    config.bitRate = CONFIG_FLRC_BIT_RATE;
    config.codingRate = CONFIG_FLRC_CODING_RATE;
    config.power = CONFIG_RADIO_OUTPUT_POWER;
    config.preambleLength = CONFIG_FLRC_PREAMBLE_BITS;
    config.dataShaping = CONFIG_FLRC_DATA_SHAPING;
    state = radio.beginFLRC(config);                        // Apply the FLRC settings and initialize the radio; returns a status code.
    Serial.println(F("Running FLRC mode"));
#else
    ConfigLoRa_t config;
    config.frequency = CONFIG_RADIO_FREQ;
    config.bandwidth = CONFIG_LORA_BANDWIDTH_KHZ;
    config.spreadingFactor = CONFIG_LORA_SPREADING_FACTOR;
    config.codingRate = CONFIG_LORA_CODING_RATE;
    config.syncWord = CONFIG_LORA_SYNC_WORD;
    config.power = CONFIG_RADIO_OUTPUT_POWER;
    config.preambleLength = CONFIG_LORA_PREAMBLE_SYMBOLS;
    state = radio.begin(config);                            // Apply the LoRa settings and initialize the radio; returns a status code.
    Serial.println(F("Running LoRa mode"));
#endif

    if (state == RADIOLIB_ERR_NONE) {
        Serial.println(F("success!"));
    } else {
        Serial.print(F("failed, code "));
        Serial.println(state);
        while (true) {
            delay(10);
        }
    }

    radio.setPacketReceivedAction(setFlag);
    radio.setRfSwitchPins(RADIO_RX_PIN, RADIO_TX_PIN);

#if defined(USE_FLRC)
    uint8_t syncWord[] = {0x03, 0x23, 0x45, 0x68};
    state = radio.setSyncWord(syncWord, 4);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.print(F("Unable to set configuration, code "));
        Serial.println(state);
        while (true) {
            delay(10);
        }
    }

    state = radio.fixedPacketLengthMode((uint8_t)PACKET_SIZE);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.print(F("Unable to set fixed packet length, code "));
        Serial.println(state);
        while (true) {
            delay(10);
        }
    }
    if (!flrc.setSyncErrorTolerance(2)) {
        Serial.println(F("Unable to set FLRC sync word tolerance"));
        while (true) {
            delay(10);
        }
    }
#endif

    printConfiguration();
    Serial.print(F("[SX1280PA] Starting to listen, expecting "));
    Serial.print(PACKET_SIZE);
    Serial.println(F(" byte packets"));

    if (!i2sLinkBeginMasterTx(SAMPLE_RATE)) {
        Serial.println(F("[I2S] master TX init failed"));
        while (true) {
            delay(10);
        }
    }
    Serial.println(F("[I2S] master TX armed, clocks start after preroll"));

    xTaskCreatePinnedToCore(audioPlayTask, "pcmOut", 4096, NULL, 2, NULL, 0);
    xTaskCreatePinnedToCore(radioReceiveTask, "radioRx", 4096, NULL, 3, &radioTaskHandle, 1);
    radioReady = true;

    state = radio.startReceive();
    if (state == RADIOLIB_ERR_NONE) {
        Serial.println(F("success!"));
    } else {
        Serial.print(F("failed, code "));
        Serial.println(state);
        while (true) {
            delay(10);
        }
    }
}

void loop()
{
    static uint32_t lastPrintMs = 0;
    const uint32_t now = millis();
    if (now - lastPrintMs >= STATS_PERIOD_MS) {
        lastPrintMs = now;
        printStats();
    }
}
