/*
  RX pipeline:
    1) DIO1 only wakes the radio task
    2) FLRC copies the FIFO and clears the IRQ before parsing. LoRa uses readData()
    3) With USE_CODEC, the codec payload is decoded to PCM and pushed into the ring
    4) I2S master plays that stereo PCM

  The codec is selected in platformio.ini and USE_FLRC in LinkConfig.h so this
  sketch matches TX.

  The FLRC copy stays in continuous RX. RadioLib's readData() drops the radio
  into standby for the whole SPI transaction, and the next packet arrives
  during that gap.
*/

#include <RadioLib.h>
#include "LinkConfig.h"
#include "PcmRingBuffer.h"
#include "I2sLink.h"
#include "FlrcLink.h"
#if defined(USE_CODEC)
#include "CodecLink.h"
#endif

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

/*
 * SX1280 output power range: -18 to 13 dBm. The 2.4G version without a PA
 * supports up to 13 dBm; for the built-in PA version, do not exceed 3 dBm.
 */
#define CONFIG_RADIO_OUTPUT_POWER   -3

constexpr size_t PCM_BUFFER_SAMPLES = 8192;
// Preroll target, rounded up to whole packets.
constexpr uint32_t PLAYOUT_PREROLL_MS = 40;
constexpr size_t PLAYOUT_PREROLL_FRAMES = (size_t)SAMPLE_RATE * PLAYOUT_PREROLL_MS / 1000;
constexpr size_t PLAYOUT_PREROLL_PACKETS = (PLAYOUT_PREROLL_FRAMES + FRAMES_PER_PACKET - 1) / FRAMES_PER_PACKET;
constexpr size_t PLAYOUT_PREROLL_SAMPLES = PLAYOUT_PREROLL_PACKETS * SAMPLES_PER_PACKET;
static_assert(PLAYOUT_PREROLL_SAMPLES > 0 && PLAYOUT_PREROLL_SAMPLES <= PCM_BUFFER_SAMPLES,
              "Playout preroll must fit in the PCM ring");
#if defined(USE_FLRC)
const uint32_t RADIO_SPI_HZ = FlrcLink::kSpiHz;
#else
const uint32_t RADIO_SPI_HZ = 8000000;
#endif
const uint32_t STATS_PERIOD_MS = 1000;

SPISettings radioSpiSettings(RADIO_SPI_HZ, MSBFIRST, SPI_MODE0);
SX1280 radio = new Module(RADIO_CS_PIN, RADIO_DIO1_PIN, RADIO_RST_PIN, RADIO_BUSY_PIN, SPI, radioSpiSettings);
#if defined(USE_FLRC)
FlrcLink flrc(SPI, RADIO_CS_PIN, RADIO_BUSY_PIN, RADIO_RX_PIN, RADIO_TX_PIN);
#endif
PcmRingBuffer pcmBuffer(PCM_BUFFER_SAMPLES);
#if defined(USE_CODEC)
// Global because the decoder keeps its codec memory inline.
LinkDecoder decoder;
int16_t decodedPcm[SAMPLES_PER_PACKET];
uint32_t decodeFailures = 0;
uint32_t lastDecodeUs = 0;
uint32_t maxDecodeUs = 0;
#endif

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
}

void processPacket(size_t packetLength, int state, float packetRssi, float packetSnr)
{
    if (state != RADIOLIB_ERR_NONE) {
        // Noise that passes the sync correlator fails the CRC. Count it.
        // Printing here runs on the radio task for every false detect.
        receiveErrors++;
        return;
    }

    if (packetLength != PACKET_SIZE) {
        packetsInvalid++;
        return;
    }

#if defined(USE_CODEC)
    const uint16_t codecBytes = (uint16_t)rxPacket[4] | ((uint16_t)rxPacket[5] << 8);
    if (codecBytes == 0 || codecBytes > CODEC_PAYLOAD_BYTES) {
        packetsInvalid++;
        return;
    }
#else
    if ((packetLength - PACKET_HEADER_SIZE) % 2 != 0) {
        packetsInvalid++;
        return;
    }
#endif

    const uint32_t sequence = (uint32_t)rxPacket[0]
        | ((uint32_t)rxPacket[1] << 8)
        | ((uint32_t)rxPacket[2] << 16)
        | ((uint32_t)rxPacket[3] << 24);

    uint32_t concealFrames = 0;
    bool resetDecoder = false;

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
#if defined(USE_CODEC)
            if (delta <= CODEC_MAX_CONCEAL_FRAMES) {
                concealFrames = delta;
            } else {
                resetDecoder = true;
            }
#endif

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

#if defined(USE_CODEC)
    if (resetDecoder) {
        decoder.reset();
    }
    for (uint32_t i = 0; i < concealFrames; i++) {
        const int concealed = decoder.conceal(decodedPcm);
        if (concealed > 0) {
            pcmBuffer.pushN(decodedPcm, (size_t)concealed * PCM_CHANNELS);
        }
    }
    const uint32_t decodeStartUs = micros();
    const int decoded = decoder.decode(rxPacket + PACKET_HEADER_SIZE, (int)codecBytes, decodedPcm);
    lastDecodeUs = micros() - decodeStartUs;
    if (lastDecodeUs > maxDecodeUs) {
        maxDecodeUs = lastDecodeUs;
    }
    if (decoded < 1) {
        decodeFailures++;
        return;
    }
    pcmBuffer.pushN(decodedPcm, (size_t)decoded * PCM_CHANNELS);
#else
    const size_t sampleCount = (packetLength - PACKET_HEADER_SIZE) / sizeof(int16_t);
    pcmBuffer.pushN(
        reinterpret_cast<const int16_t*>(&rxPacket[PACKET_HEADER_SIZE]),
        sampleCount
    );
#endif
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
#if defined(USE_CODEC)
    Serial.print(F(" dec="));
    Serial.print(decodeFailures);
    Serial.print(F(" plc="));
    Serial.print(decoder.concealedCount());
    Serial.print(F(" decUs="));
    Serial.print(lastDecodeUs);
    Serial.print('/');
    Serial.print(maxDecodeUs);
#endif
    // ESP-IDF reports the high-water mark in bytes.
    Serial.print(F(" rxStackFree="));
    Serial.print(radioTaskHandle != nullptr ? (uint32_t)uxTaskGetStackHighWaterMark(radioTaskHandle) : 0);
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
    Serial.print(F(" codec="));
    Serial.print(CODEC_NAME);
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
    uint8_t syncWord[4];
    linkCopyFlrcSyncWord(syncWord);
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

#if defined(USE_CODEC)
    if (!decoder.begin()) {
        Serial.print(F("[CODEC] decoder init failed: "));
        Serial.println(CODEC_NAME);
        while (true) {
            delay(10);
        }
    }
#endif

    xTaskCreatePinnedToCore(audioPlayTask, "pcmOut", 4096, NULL, 2, NULL, 0);
    if (xTaskCreatePinnedToCore(radioReceiveTask, "radioRx", CODEC_DECODER_STACK_BYTES, NULL, 3, &radioTaskHandle, 1) != pdPASS) {
        Serial.println(F("[RX] radioRx task creation failed"));
        while (true) {
            delay(10);
        }
    }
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
