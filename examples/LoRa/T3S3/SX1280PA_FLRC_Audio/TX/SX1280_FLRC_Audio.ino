/*
  TX pipeline:
    1) A 16 kHz producer writes dummy PCM into a ring buffer
       (same size as real audio; no sine synthesis)
    2) Radio task pulls a packet's worth of samples when the SX1280 is idle
    3) Packet = 4-byte sequence number + PCM samples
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
#define CONFIG_RADIO_OUTPUT_POWER   0           // MAX 3dBM for PA version

const uint16_t SAMPLE_RATE = 16000;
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

uint32_t packetSequence = 0;
uint32_t packetsSent = 0;
uint32_t txStartFailures = 0;
uint32_t txWaitForSamplesEvents = 0;

uint32_t lastStartTransmitUs = 0;
uint32_t lastFinishTransmitUs = 0;
uint32_t maxStartTransmitUs = 0;
uint32_t maxFinishTransmitUs = 0;
uint32_t lastStatsPacketsSent = 0;
uint32_t lastStatsMs = 0;

void IRAM_ATTR setFlag(void)
{
    BaseType_t woken = pdFALSE;
    if (radioTaskHandle != nullptr) {
        vTaskNotifyGiveFromISR(radioTaskHandle, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

void audioGenerateTask(void* /*pv*/)
{
    uint32_t nextBatchUs = micros();
    uint16_t dummySample = 0;

    while (true) {
        uint32_t now = micros();
        int batches = 0;

        while ((int32_t)(now - nextBatchUs) >= 0) {
            for (uint32_t i = 0; i < GENERATE_BATCH_SAMPLES; i++) {
                pcmBuffer.push((int16_t)dummySample);
                dummySample++;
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

    txWaitForSamplesEvents++;
    while (pcmBuffer.available() < SAMPLES_PER_PACKET) { // check if the buffer has no packets
        vTaskDelay(1);
    }
}

bool startAudioPacket()
{
    // Reading sample data from the buffer and Writing the data samples into 'packetSamples' 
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
    const uint32_t nowMs = millis();
    const uint32_t elapsedMs = (lastStatsMs == 0) ? STATS_PERIOD_MS : (nowMs - lastStatsMs);
    const uint32_t txDelta = packetsSent - lastStatsPacketsSent;
    const size_t payloadBytes = PACKET_SIZE - PACKET_HEADER_SIZE;
    const float kbps = (elapsedMs == 0) ? 0.0f : (8.0f * (float)txDelta * (float)payloadBytes / (float)elapsedMs);

    Serial.print(F("[TX] packets="));
    Serial.print(packetsSent);
    Serial.print(F(" seq="));
    Serial.print(packetSequence);
    Serial.print(F(" kbps="));
    Serial.print(kbps, 2);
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
    Serial.print(F(" starve="));
    Serial.print(txWaitForSamplesEvents);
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

    lastStatsPacketsSent = packetsSent;
    lastStatsMs = nowMs;
    pcmBuffer.resetOccupancyWindow();
}

void printConfiguration()
{
    Serial.println(F("[CONFIG] role=TX"));
#if defined(USE_FLRC)
    Serial.print(F("[CONFIG] mode=FLRC frequencyMHz="));
    Serial.print(CONFIG_RADIO_FREQ, 1);
    Serial.print(F(" bitrateKbps="));
    Serial.print(CONFIG_FLRC_BIT_RATE);
    Serial.println(F(" codingRate=2/3 preambleSymbols=16"));
#else
    Serial.print(F("[CONFIG] mode=LoRa frequencyMHz="));
    Serial.print(CONFIG_RADIO_FREQ, 1);
    Serial.print(F(" bandwidthKHz=1625 spreadingFactor=5 codingRate=4/5"));
    Serial.println(F(" preambleSymbols=12 syncWord=private"));
#endif
    Serial.print(F("[CONFIG] powerDbm="));
    Serial.print(CONFIG_RADIO_OUTPUT_POWER);
    Serial.print(F(" sampleRateHz="));
    Serial.print(SAMPLE_RATE);
    Serial.print(F(" packetBytes="));
    Serial.print(PACKET_SIZE);
    Serial.print(F(" samplesPerPacket="));
    Serial.print(SAMPLES_PER_PACKET);
    Serial.print(F(" pcmBufferSamples="));
    Serial.println(PCM_BUFFER_SAMPLES);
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
    config.codingRate = RADIOLIB_FLRC_CR_2_3;
    config.power = CONFIG_RADIO_OUTPUT_POWER;
    config.preambleLength = 16;
    config.dataShaping = RADIOLIB_SHAPING_1_0;
    state = radio.beginFLRC(config);
    Serial.println(F("Running FLRC mode"));
#else
    ConfigLoRa_t config;
    config.frequency = CONFIG_RADIO_FREQ;
    config.bandwidth = 1625;  //  Bandwidth: 203.125 kHz, 406.25 kHz, 812.5 kHz, 1625 kHz
    config.spreadingFactor = 5;  // Spreading Factor: SF5 to SF12
    config.codingRate = 5;     //  Coding rates: 4/5, 4/6, 4/7, 4/8, 4/5 LI (requires SF5–SF10) 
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

    printConfiguration();
    Serial.print(F("[SX1280PA] Packet size "));
    Serial.print(PACKET_SIZE);
    Serial.print(F(" bytes, "));
    Serial.print(SAMPLES_PER_PACKET);
    Serial.println(F(" samples"));

    xTaskCreatePinnedToCore(
        audioGenerateTask, 
        "pcmGen", 
        4096, 
        NULL, 
        2, 
        NULL, 
        0
    );
    xTaskCreatePinnedToCore(
        radioTransmitTask, 
        "radioTx", 
        4096, 
        NULL, 
        3, 
        &radioTaskHandle, 
        1
    );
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
