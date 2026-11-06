/*
  RX pipeline:
    1) DIO interrupt only sets a flag
    2) Radio task reads the packet, validates it, and writes PCM into a ring buffer
    3) A 16 kHz consumer drains that buffer (stand-in for I2S DMA to a DAC)
*/

#include <RadioLib.h>
#include "PcmRingBuffer.h"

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

#define CONFIG_RADIO_FREQ           2400.0
#define CONFIG_FLRC_BIT_RATE        1300

#define USE_FLRC
// Comment out USE_FLRC to test with LoRa instead.

/*
* Important: SX1280 PA Version
* The 2.4G version does not have a power amplifier (PA). The permissible power setting is 13dBm.
* If it is a version with a built-in PA, do not set the maximum power beyond 3dBm.
*/
#define CONFIG_RADIO_OUTPUT_POWER   3

const uint16_t SAMPLE_RATE = 16000;
const uint32_t PLAY_BATCH_SAMPLES = 16;
const uint32_t PLAY_BATCH_PERIOD_US = 1000;
const size_t PACKET_HEADER_SIZE = 4;

#if defined(USE_FLRC)
const size_t SAMPLES_PER_PACKET = 60;
#else
const size_t SAMPLES_PER_PACKET = 120;
#endif

const size_t PACKET_SIZE = PACKET_HEADER_SIZE + SAMPLES_PER_PACKET * sizeof(int16_t);
const size_t PLAYOUT_PREROLL_SAMPLES = SAMPLES_PER_PACKET * 3;
const size_t PCM_BUFFER_SAMPLES = 2048;
const uint32_t STATS_PERIOD_MS = 1000;

SPISettings radioSpiSettings(8000000, MSBFIRST, SPI_MODE0);
SX1280 radio = new Module(RADIO_CS_PIN, RADIO_DIO1_PIN, RADIO_RST_PIN, RADIO_BUSY_PIN, SPI, radioSpiSettings);
PcmRingBuffer pcmBuffer(PCM_BUFFER_SAMPLES);

uint8_t rxPacket[PACKET_SIZE];
TaskHandle_t radioTaskHandle = nullptr;
volatile bool radioReady = false;

uint32_t expectedSequence = 0;
bool receivedFirstPacket = false;
uint32_t packetsReceived = 0;
uint32_t packetsInvalid = 0;
uint32_t packetsMissing = 0;
uint32_t receiveErrors = 0;

int16_t lastPlayedSample = 0;
uint32_t samplesPlayed = 0;

uint32_t lastGetLengthUs = 0;
uint32_t lastReadDataUs = 0;
uint32_t lastStartReceiveUs = 0;
uint32_t maxGetLengthUs = 0;
uint32_t maxReadDataUs = 0;
uint32_t maxStartReceiveUs = 0;

void IRAM_ATTR setFlag(void)
{
    BaseType_t woken = pdFALSE;
    if (radioTaskHandle != nullptr) {
        vTaskNotifyGiveFromISR(radioTaskHandle, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

void audioConsumeTask(void* /*pv*/)
{
    while (pcmBuffer.available() < PLAYOUT_PREROLL_SAMPLES) {
        vTaskDelay(1);
    }

    uint32_t nextBatchUs = micros();

    while (true) {
        uint32_t now = micros();
        int batches = 0;

        while ((int32_t)(now - nextBatchUs) >= 0) {
            for (uint32_t i = 0; i < PLAY_BATCH_SAMPLES; i++) {
                int16_t sample = 0;
                if (pcmBuffer.pop(&sample)) {
                    lastPlayedSample = sample;
                    samplesPlayed++;
                }
            }
            nextBatchUs += PLAY_BATCH_PERIOD_US;
            batches++;
            if (batches >= 8) {
                break;
            }
            now = micros();
        }

        if ((int32_t)(now - nextBatchUs) > 10000) {
            nextBatchUs = now;
        }

        vTaskDelay(1);
    }
}

void processPacket(size_t packetLength, int state, float packetRssi, float packetSnr)
{
    if (state != RADIOLIB_ERR_NONE) {
        receiveErrors++;
        Serial.print(F("[RX] Receive error="));
        Serial.print(state);
        Serial.print(F(" bytes="));
        Serial.print(packetLength);
        Serial.print(F(" RSSI="));
        Serial.print(packetRssi);
        Serial.print(F(" dBm SNR="));
        Serial.print(packetSnr);
        Serial.println(F(" dB"));
        return;
    }

    if (packetLength != PACKET_SIZE || (packetLength - PACKET_HEADER_SIZE) % 2 != 0) {
        packetsInvalid++;
        Serial.print(F("[RX] Invalid packet length="));
        Serial.print(packetLength);
        Serial.print(F(" expected="));
        Serial.print(PACKET_SIZE);
        Serial.print(F(" RSSI="));
        Serial.print(packetRssi);
        Serial.print(F(" dBm SNR="));
        Serial.print(packetSnr);
        Serial.println(F(" dB"));
        return;
    }

    const uint32_t sequence = (uint32_t)rxPacket[0]
        | ((uint32_t)rxPacket[1] << 8)
        | ((uint32_t)rxPacket[2] << 16)
        | ((uint32_t)rxPacket[3] << 24);

    if (receivedFirstPacket && sequence != expectedSequence) {
        packetsMissing += sequence - expectedSequence;
    }

    expectedSequence = sequence + 1;
    receivedFirstPacket = true;
    packetsReceived++;

    const size_t sampleCount = (packetLength - PACKET_HEADER_SIZE) / sizeof(int16_t);
    for (size_t i = 0; i < sampleCount; i++) {
        const size_t offset = PACKET_HEADER_SIZE + i * sizeof(int16_t);
        const int16_t sample = (int16_t)((uint16_t)rxPacket[offset]
            | ((uint16_t)rxPacket[offset + 1] << 8));
        pcmBuffer.push(sample);
    }
}

void radioReceiveTask(void* /*pv*/)
{
    while (!radioReady) {
        vTaskDelay(1);
    }

    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        uint32_t t0 = micros();
        const size_t packetLength = radio.getPacketLength();
        lastGetLengthUs = micros() - t0;
        if (lastGetLengthUs > maxGetLengthUs) {
            maxGetLengthUs = lastGetLengthUs;
        }

        t0 = micros();
        const int state = radio.readData(rxPacket, sizeof(rxPacket));
        lastReadDataUs = micros() - t0;
        if (lastReadDataUs > maxReadDataUs) {
            maxReadDataUs = lastReadDataUs;
        }

        const float packetRssi = radio.getRSSI();
        const float packetSnr = radio.getSNR();

        t0 = micros();
        const int rxState = radio.startReceive();
        lastStartReceiveUs = micros() - t0;
        if (lastStartReceiveUs > maxStartReceiveUs) {
            maxStartReceiveUs = lastStartReceiveUs;
        }

        if (rxState != RADIOLIB_ERR_NONE) {
            receiveErrors++;
            Serial.print(F("[RX] Restart receive failed, code="));
            Serial.println(rxState);
            continue;
        }

        processPacket(packetLength, state, packetRssi, packetSnr);
    }
}

void printStats()
{
    Serial.print(F("[RX] packets="));
    Serial.print(packetsReceived);
    Serial.print(F(" missing="));
    Serial.print(packetsMissing);
    // Serial.print(F(" invalid="));
    // Serial.print(packetsInvalid);
    // Serial.print(F(" err="));
    // Serial.print(receiveErrors);
    Serial.print(F(" played="));
    Serial.print(samplesPlayed);
    Serial.print(F(" last="));
    Serial.print(lastPlayedSample);
    Serial.print(F(" buf="));
    Serial.print(pcmBuffer.available());
    Serial.print('/');
    Serial.print(pcmBuffer.capacity);
    Serial.print(F(" ("));
    Serial.print(pcmBuffer.occupancyPercent());
    Serial.print(F("%) ovf="));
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
}

void setup()
{
    Serial.begin(115200);
    pinMode(BOARD_LED, OUTPUT);
    SPI.begin(RADIO_SCLK_PIN, RADIO_MISO_PIN, RADIO_MOSI_PIN);

    Serial.print(F("[SX1280PA] Initializing ... "));
    int state;
#if defined(USE_FLRC)
    ConfigFLRC_t config;
    config.frequency = CONFIG_RADIO_FREQ;
    config.bitRate = CONFIG_FLRC_BIT_RATE;
    config.codingRate = RADIOLIB_FLRC_CR_2_3;
    config.power = CONFIG_RADIO_OUTPUT_POWER;
    config.preambleLength = 16;
    config.dataShaping = RADIOLIB_SHAPING_1_0;
    state = radio.beginFLRC(config);
    Serial.println(F("Running FLRC mode"));
#else
    ConfigLoRa_t config;
    config.frequency = CONFIG_RADIO_FREQ;
    config.bandwidth = 812.5;
    config.spreadingFactor = 5;
    config.codingRate = 7;
    config.syncWord = RADIOLIB_SX128X_SYNC_WORD_PRIVATE;
    config.power = CONFIG_RADIO_OUTPUT_POWER;
    config.preambleLength = 12;
    state = radio.begin(config);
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
#endif

    Serial.print(F("[SX1280PA] Starting to listen, expecting "));
    Serial.print(PACKET_SIZE);
    Serial.println(F(" byte packets"));

    xTaskCreatePinnedToCore(audioConsumeTask, "pcmOut", 4096, NULL, 2, NULL, 0);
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
    static uint32_t lastStatsMs = 0;
    const uint32_t now = millis();
    if (now - lastStatsMs >= STATS_PERIOD_MS) {
        lastStatsMs = now;
        printStats();
    }
}
