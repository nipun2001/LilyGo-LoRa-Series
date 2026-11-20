/*
  TX pipeline:
    1) PCM source writes 16 kHz mono into a ring buffer
    2) Radio task pulls a packet's worth of samples when the SX1280 is idle
    3) Packet = 4-byte sequence number + PCM samples

  USE_I2S_INPUT 0: local 440 Hz sine (no ESP32, isolates the radio/RX path)
  USE_I2S_INPUT 1: I2S slave from the ESP32
*/

#include <math.h>
#include <string.h>
#include <RadioLib.h>
#include "PcmRingBuffer.h"

#define USE_I2S_INPUT 1

#if USE_I2S_INPUT
#include "I2sLink.h"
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

#define CONFIG_RADIO_FREQ           2400.0
#define CONFIG_FLRC_BIT_RATE        1300

// #define USE_FLRC
// Comment out USE_FLRC to test with LoRa instead.

const uint8_t CONFIG_FLRC_CODING_RATE = 2;
const uint16_t CONFIG_FLRC_PREAMBLE_BITS = 16;
const uint8_t CONFIG_FLRC_DATA_SHAPING = RADIOLIB_SHAPING_1_0;
const float CONFIG_LORA_BANDWIDTH_KHZ = 1625;
const uint8_t CONFIG_LORA_SPREADING_FACTOR = 5;
const uint8_t CONFIG_LORA_CODING_RATE = 5;
const uint8_t CONFIG_LORA_SYNC_WORD = RADIOLIB_SX128X_SYNC_WORD_PRIVATE;
const uint16_t CONFIG_LORA_PREAMBLE_SYMBOLS = 12;

/*
* Important: SX1280 PA Version
* The 2.4G version does not have a power amplifier (PA). The permissible power setting is 13dBm.
* If it is a version with a built-in PA, do not set the maximum power beyond 3dBm.
*/
#define CONFIG_RADIO_OUTPUT_POWER   0           // MAX 3dBM for PA version

const uint16_t SAMPLE_RATE = 8000;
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
// One on-air packet per 60 samples at 16 kHz. I2S DMA can make 60 samples
// ready immediately after the previous TX; sending then collides with RX
// still reading the last packet (seq jumps, IAT stays ~4 ms).
const uint32_t PACKET_PERIOD_US = (uint32_t)((1000000UL * SAMPLES_PER_PACKET) / SAMPLE_RATE);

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
uint32_t packetsLate = 0;
uint32_t lastTxStartUs = 0;
uint32_t lastGapUs = 0;
uint32_t minGapUs = 0xFFFFFFFFUL;
uint32_t maxGapUs = 0;

uint32_t lastStartTransmitUs = 0;
uint32_t lastFinishTransmitUs = 0;
uint32_t maxStartTransmitUs = 0;
uint32_t maxFinishTransmitUs = 0;
uint32_t lastStatsPacketsSent = 0;
uint32_t lastStatsMs = 0;

int16_t lastCapturedSample = 0;
uint32_t samplesCaptured = 0;

void IRAM_ATTR setFlag(void)
{
    BaseType_t woken = pdFALSE;
    if (radioTaskHandle != nullptr) {
        vTaskNotifyGiveFromISR(radioTaskHandle, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

#if USE_I2S_INPUT
void audioCaptureTask(void* /*pv*/)
{
    int16_t stereo[I2S_LINK_DMA_LEN * 2];
    int16_t mono[I2S_LINK_DMA_LEN];

    while (true) {
        size_t bytesRead = 0;
        const esp_err_t err = i2s_read(
            I2S_LINK_PORT,
            stereo,
            sizeof(stereo),
            &bytesRead,
            portMAX_DELAY
        );
        if (err != ESP_OK || bytesRead < 4) {
            continue;
        }

        const size_t frames = bytesRead / (2 * sizeof(int16_t));
        for (size_t i = 0; i < frames; i++) {
            mono[i] = stereo[i * 2];
        }
        pcmBuffer.pushN(mono, frames);
        lastCapturedSample = mono[frames - 1];
        samplesCaptured += frames;
    }
}
#else
void audioGenerateTask(void* /*pv*/)
{
    const uint32_t batchSamples = 16;
    const uint32_t batchPeriodUs = 1000;
    const float phaseStep = 2.0f * (float)M_PI * 440.0f / (float)SAMPLE_RATE;
    float phase = 0.0f;
    uint32_t nextBatchUs = micros();

    while (true) {
        uint32_t now = micros();
        int batches = 0;

        while ((int32_t)(now - nextBatchUs) >= 0) {
            for (uint32_t i = 0; i < batchSamples; i++) {
                const int16_t sample = (int16_t)(sinf(phase) * 16000.0f);
                pcmBuffer.push(sample);
                lastCapturedSample = sample;
                samplesCaptured++;
                phase += phaseStep;
                if (phase >= 2.0f * (float)M_PI) {
                    phase -= 2.0f * (float)M_PI;
                }
            }
            nextBatchUs += batchPeriodUs;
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
#endif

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

void waitUntilUs(uint32_t deadlineUs)
{
    int32_t remaining = (int32_t)(deadlineUs - micros());
    while (remaining > 2000) {
        vTaskDelay(1);
        remaining = (int32_t)(deadlineUs - micros());
    }
    while ((int32_t)(deadlineUs - micros()) > 0) {
    }
}

bool startAudioPacket()
{
    // Reading sample data from the buffer and Writing the data samples into 'packetSamples' 
    if (pcmBuffer.popN(packetSamples, SAMPLES_PER_PACKET) != SAMPLES_PER_PACKET) {
        return false;
    }

    memcpy(txPacket, &packetSequence, PACKET_HEADER_SIZE);
    packetSequence++;
    memcpy(txPacket + PACKET_HEADER_SIZE, packetSamples, SAMPLES_PER_PACKET * sizeof(int16_t));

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

void noteTxStart(uint32_t startedUs)
{
    if (lastTxStartUs != 0) {
        lastGapUs = startedUs - lastTxStartUs;
        if (lastGapUs < minGapUs) {
            minGapUs = lastGapUs;
        }
        if (lastGapUs > maxGapUs) {
            maxGapUs = lastGapUs;
        }
    }
    lastTxStartUs = startedUs;
}

// Next future slot on the 3.75 ms grid. Catching up by sending early is what
// put the following packet inside the RX SPI window.
uint32_t nextFutureSlot(uint32_t slotUs, uint32_t nowUs)
{
    if ((int32_t)(nowUs - slotUs) < 0) {
        return slotUs;
    }
    const uint32_t lateBy = nowUs - slotUs;
    const uint32_t steps = lateBy / PACKET_PERIOD_US + 1;
    packetsLate += steps;
    return slotUs + steps * PACKET_PERIOD_US;
}

void radioTransmitTask(void* /*pv*/)
{
    while (!radioReady) {
        vTaskDelay(1);
    }

    while (pcmBuffer.available() < SAMPLES_PER_PACKET * 2) {
        vTaskDelay(1);
    }

    uint32_t nextStartUs = micros();
    noteTxStart(nextStartUs);
    startAudioPacket();

    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        uint32_t t0 = micros();
        radio.finishTransmit();
        lastFinishTransmitUs = micros() - t0;
        if (lastFinishTransmitUs > maxFinishTransmitUs) {
            maxFinishTransmitUs = lastFinishTransmitUs;
        }

        nextStartUs += PACKET_PERIOD_US;
        waitForSamples();        nextStartUs = nextFutureSlot(nextStartUs, micros());
        waitUntilUs(nextStartUs);

        const uint32_t startedUs = micros();
        noteTxStart(startedUs);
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
    Serial.print(F(" captured="));
    Serial.print(samplesCaptured);
    Serial.print(F(" last="));
    Serial.print(lastCapturedSample);
    Serial.print(F(" starve="));
    Serial.print(txWaitForSamplesEvents);
    Serial.print(F(" late="));
    Serial.print(packetsLate);
    Serial.print(F(" gapUs="));
    Serial.print(lastGapUs);
    Serial.print('/');
    Serial.print(minGapUs == 0xFFFFFFFFUL ? 0 : minGapUs);
    Serial.print('/');
    Serial.print(maxGapUs);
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
    Serial.print(F("[CONFIG] powerDbm="));
    Serial.print(CONFIG_RADIO_OUTPUT_POWER);
    Serial.print(F(" sampleRateHz="));
    Serial.print(SAMPLE_RATE);
    Serial.print(F(" packetBytes="));
    Serial.print(PACKET_SIZE);
    Serial.print(F(" samplesPerPacket="));
    Serial.print(SAMPLES_PER_PACKET);
    Serial.print(F(" pcmBufferSamples="));
    Serial.print(PCM_BUFFER_SAMPLES);
    Serial.print(F(" packetPeriodUs="));
    Serial.print(PACKET_PERIOD_US);
#if USE_I2S_INPUT
    Serial.print(F(" pcmSource=i2sSlave bck="));
    Serial.print(I2S_LINK_BCK_PIN);
    Serial.print(F(" ws="));
    Serial.print(I2S_LINK_WS_PIN);
    Serial.print(F(" din="));
    Serial.println(I2S_LINK_SD_PIN);
#else
    Serial.println(F(" pcmSource=localSine440"));
#endif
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
    config.frequency = CONFIG_RADIO_FREQ;                  // RF carrier frequency in MHz.
    config.bitRate = CONFIG_FLRC_BIT_RATE;                 // FLRC data rate in kbps.
    config.codingRate = CONFIG_FLRC_CODING_RATE;            // SX1280 API: 2=CR 1/2, 3=CR 3/4, 4=uncoded. Not RADIOLIB_FLRC_CR_*.
    config.power = CONFIG_RADIO_OUTPUT_POWER;              // Transmit output power in dBm.
    config.preambleLength = CONFIG_FLRC_PREAMBLE_BITS;      // FLRC preamble length in bits, used by the receiver to detect the packet.
    config.dataShaping = CONFIG_FLRC_DATA_SHAPING;           // Gaussian pulse shaping (BT = 1.0) to limit the signal's bandwidth.
    state = radio.beginFLRC(config);                        // Apply the FLRC settings and initialize the radio; returns a status code.
    Serial.println(F("Running FLRC mode"));
#else
    ConfigLoRa_t config;
    config.frequency = CONFIG_RADIO_FREQ;                  // RF carrier frequency in MHz.
    config.bandwidth = CONFIG_LORA_BANDWIDTH_KHZ;           // LoRa channel bandwidth in kHz; wider bandwidth generally allows higher data rates.
    config.spreadingFactor = CONFIG_LORA_SPREADING_FACTOR;  // LoRa spreading factor; higher SF trades data rate for sensitivity/range.
    config.codingRate = CONFIG_LORA_CODING_RATE;             // LoRa coding-rate denominator; 5 selects 4/5 forward-error correction.
    config.syncWord = CONFIG_LORA_SYNC_WORD;                 // Private LoRa sync word; helps distinguish networks, but is not encryption.
    config.power = CONFIG_RADIO_OUTPUT_POWER;              // Transmit output power in dBm.
    config.preambleLength = CONFIG_LORA_PREAMBLE_SYMBOLS;   // LoRa preamble length in symbols, used by the receiver to detect the packet.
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

#if USE_I2S_INPUT
    if (!i2sLinkBeginSlaveRx(SAMPLE_RATE)) {
        Serial.println(F("[I2S] slave RX init failed"));
        while (true) {
            delay(10);
        }
    }
    Serial.println(F("[I2S] slave RX ready, waiting for ESP32 clocks"));
    xTaskCreatePinnedToCore(audioCaptureTask, "pcmIn", 4096, NULL, 2, NULL, 0);
#else
    Serial.println(F("[PCM] local 440 Hz sine, I2S off"));
    xTaskCreatePinnedToCore(audioGenerateTask, "pcmGen", 4096, NULL, 2, NULL, 0);
#endif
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
