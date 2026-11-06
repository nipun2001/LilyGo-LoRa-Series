/*
  TX pipeline:
    1) Audio generation writes 16 kHz PCM into a ring buffer
    2) Radio task pulls a packet's worth of samples when the SX1280 is idle
    3) Packet = 4-byte sequence number + PCM samples
*/

#include <RadioLib.h>
#include <math.h>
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
const uint16_t TONE_FREQUENCY = 440;
const uint32_t GENERATE_BATCH_SAMPLES = 16;
const uint32_t GENERATE_BATCH_PERIOD_US = 1000;
const size_t PACKET_HEADER_SIZE = 4;

#if defined(USE_FLRC)
// FLRC payload max is 127 bytes, so 60 samples + 4-byte header = 124 bytes. 
const size_t SAMPLES_PER_PACKET = 60;
#else
const size_t SAMPLES_PER_PACKET = 120;
#endif

const size_t PACKET_SIZE = PACKET_HEADER_SIZE + SAMPLES_PER_PACKET * sizeof(int16_t);
const size_t PCM_BUFFER_SAMPLES = 2048;
const uint32_t STATS_PERIOD_MS = 1000;

SPISettings radioSpiSettings(8000000, MSBFIRST, SPI_MODE0);
SX1280 radio = new Module(RADIO_CS_PIN, RADIO_DIO1_PIN, RADIO_RST_PIN, RADIO_BUSY_PIN, SPI, radioSpiSettings);
PcmRingBuffer pcmBuffer(PCM_BUFFER_SAMPLES);

uint8_t txPacket[PACKET_SIZE];
int16_t packetSamples[SAMPLES_PER_PACKET];

TaskHandle_t radioTaskHandle = nullptr;
volatile bool radioReady = false;

float phase = 0.0f;
uint32_t packetSequence = 0;
uint32_t packetsSent = 0;
uint32_t txStartFailures = 0;
uint32_t txStarveEvents = 0;

uint32_t lastStartTransmitUs = 0;
uint32_t lastFinishTransmitUs = 0;
uint32_t maxStartTransmitUs = 0;
uint32_t maxFinishTransmitUs = 0;

void IRAM_ATTR setFlag(void)
{
    BaseType_t woken = pdFALSE;
    if (radioTaskHandle != nullptr) {
        vTaskNotifyGiveFromISR(radioTaskHandle, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

int16_t generatePcmSample()
{
    int16_t sample = (int16_t)(12000.0f * sinf(phase));
    phase += 2.0f * PI * (float)TONE_FREQUENCY / (float)SAMPLE_RATE;
    if (phase >= 2.0f * PI) {
        phase -= 2.0f * PI;
    }
    return sample;
}

void audioGenerateTask(void* /*pv*/)
{
    uint32_t nextBatchUs = micros();

    while (true) {
        uint32_t now = micros();
        int batches = 0;

        while ((int32_t)(now - nextBatchUs) >= 0) {
            for (uint32_t i = 0; i < GENERATE_BATCH_SAMPLES; i++) {
                pcmBuffer.push(generatePcmSample());
            }
            nextBatchUs += GENERATE_BATCH_PERIOD_US;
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

void waitForSamples()
{
    if (pcmBuffer.available() >= SAMPLES_PER_PACKET) { // check if the buffer has packets ready
        return;
    }

    txStarveEvents++;
    while (pcmBuffer.available() < SAMPLES_PER_PACKET) { // check if the buffer has no packets
        vTaskDelay(1);
    }
}

bool startAudioPacket()
{
    if (pcmBuffer.popN(packetSamples, SAMPLES_PER_PACKET) != SAMPLES_PER_PACKET) {
        return false;
    }

    txPacket[0] = packetSequence & 0xFF;
    txPacket[1] = (packetSequence >> 8) & 0xFF;
    txPacket[2] = (packetSequence >> 16) & 0xFF;
    txPacket[3] = (packetSequence >> 24) & 0xFF;
    packetSequence++;

    for (size_t i = 0; i < SAMPLES_PER_PACKET; i++) {
        const size_t offset = PACKET_HEADER_SIZE + i * sizeof(int16_t);
        const uint16_t encodedSample = (uint16_t)packetSamples[i];
        txPacket[offset] = encodedSample & 0xFF;
        txPacket[offset + 1] = encodedSample >> 8;
    }

    const uint32_t t0 = micros();
    const int state = radio.startTransmit(txPacket, PACKET_SIZE);
    lastStartTransmitUs = micros() - t0;
    if (lastStartTransmitUs > maxStartTransmitUs) {
        maxStartTransmitUs = lastStartTransmitUs;
    }

    if (state != RADIOLIB_ERR_NONE) {
        txStartFailures++;
        Serial.print(F("[SX1280PA] Transmit start failed, code "));
        Serial.println(state);
        return false;
    }

    packetsSent++;
    return true;
}

void radioTransmitTask(void* /*pv*/)
{
    while (!radioReady) {
        vTaskDelay(1);
    }

    waitForSamples();
    startAudioPacket();

    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        uint32_t t0 = micros();
        radio.finishTransmit();
        lastFinishTransmitUs = micros() - t0;
        if (lastFinishTransmitUs > maxFinishTransmitUs) {
            maxFinishTransmitUs = lastFinishTransmitUs;
        }

        waitForSamples();
        startAudioPacket();
    }
}

void printStats()
{
    Serial.print(F("[TX] packets="));
    Serial.print(packetsSent);
    Serial.print(F(" seq="));
    Serial.print(packetSequence);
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
    Serial.print(F(" starve="));
    Serial.print(txStarveEvents);
    Serial.print(F(" startUs="));
    Serial.print(lastStartTransmitUs);
    Serial.print('/');
    Serial.print(maxStartTransmitUs);
    Serial.print(F(" finishUs="));
    Serial.print(lastFinishTransmitUs);
    Serial.print('/');
    Serial.print(maxFinishTransmitUs);
    Serial.print(F(" fail="));
    Serial.println(txStartFailures);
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

    radio.setPacketSentAction(setFlag);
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

    Serial.print(F("[SX1280PA] Packet size "));
    Serial.print(PACKET_SIZE);
    Serial.print(F(" bytes, "));
    Serial.print(SAMPLES_PER_PACKET);
    Serial.println(F(" samples"));

    xTaskCreatePinnedToCore(audioGenerateTask, "pcmGen", 4096, NULL, 2, NULL, 0);
    xTaskCreatePinnedToCore(radioTransmitTask, "radioTx", 4096, NULL, 3, &radioTaskHandle, 1);
    radioReady = true;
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
