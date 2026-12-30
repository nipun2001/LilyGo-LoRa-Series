/*
  TX pipeline:
    1) I2S slave captures stereo PCM into a ring buffer (core 0)
    2) With USE_CODEC, core 1 encodes one codec frame once the ring holds it,
       then queues the compressed packet
    3) Radio task on core 1 sends that packet

  The codec is selected by [codec] in platformio.ini and USE_FLRC lives in
  LinkConfig.h, so this sketch matches RX.
  FLRC uses the OpenFLRC fast path (FlrcLink): no per-packet RadioLib setup.
  LoRa stays on a fixed transmit grid.
*/

#include <string.h>
#include <RadioLib.h>
#include "LinkConfig.h"
#include "PcmRingBuffer.h"
#include "FlrcLink.h"
#include "I2sLink.h"
#if defined(USE_CODEC)
#include "CodecLink.h"
#include "PacketQueue.h"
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

// SX1280 range: -18 to 13 dBm; do not exceed 3 dBm on the PA board.
#define CONFIG_RADIO_OUTPUT_POWER   -3

#if defined(USE_FLRC)
const uint32_t RADIO_SPI_HZ = FlrcLink::kSpiHz;
#else
const uint32_t RADIO_SPI_HZ = 8000000;
#endif
const size_t PCM_BUFFER_SAMPLES = 8192;
const uint32_t STATS_PERIOD_MS = 1000;

SPISettings radioSpiSettings(RADIO_SPI_HZ, MSBFIRST, SPI_MODE0);
SX1280 radio = new Module(RADIO_CS_PIN, RADIO_DIO1_PIN, RADIO_RST_PIN, RADIO_BUSY_PIN, SPI, radioSpiSettings);
#if defined(USE_FLRC)
FlrcLink flrc(SPI, RADIO_CS_PIN, RADIO_BUSY_PIN, RADIO_RX_PIN, RADIO_TX_PIN);
#endif
PcmRingBuffer pcmBuffer(PCM_BUFFER_SAMPLES);
#if defined(USE_CODEC)
// Global because the codec keeps its working memory inline.
LinkEncoder encoder;
PacketQueue codecPackets;
TaskHandle_t encodeTaskHandle = nullptr;
uint32_t encodeFailures = 0;
uint32_t lastEncodeUs = 0;
uint32_t maxEncodeUs = 0;
#else
int16_t packetSamples[SAMPLES_PER_PACKET];
#endif

uint8_t txPacket[PACKET_SIZE];

TaskHandle_t radioTaskHandle = nullptr;
volatile bool radioReady = false;
volatile bool txDoneFlag = false;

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
    txDoneFlag = true;
    BaseType_t woken = pdFALSE;
    if (radioTaskHandle != nullptr) {
        vTaskNotifyGiveFromISR(radioTaskHandle, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

void notifyRadioTask()
{
#if defined(USE_FLRC)
    if (radioTaskHandle != nullptr) {
        xTaskNotifyGive(radioTaskHandle);
    }
#endif
}

void audioCaptureTask(void* /*pv*/)
{
    // Always read into this DMA-sized buffer. i2s_read() copies into dest
    // with memcpy and does not accept a null pointer, so the destination
    // cannot be a ring-buffer reservation that becomes null when full.
    int16_t stereo[I2S_LINK_DMA_LEN * 2];

    while (true) {
        size_t bytesRead = 0;
        const esp_err_t err = i2s_read(
            I2S_LINK_PORT,
            stereo,
            sizeof(stereo),
            &bytesRead,
            portMAX_DELAY
        );
        if (err != ESP_OK || bytesRead < 2 * sizeof(int16_t)) {
            continue;
        }

        const size_t frames = bytesRead / (2 * sizeof(int16_t));
        pcmBuffer.pushN(stereo, frames * 2);
        if (frames > 0) {
            lastCapturedSample = stereo[frames * 2 - 2];
        }
        samplesCaptured += frames;
        notifyRadioTask();
    }
}

#if defined(USE_CODEC)
void encodeTask(void* /*pv*/)
{
    static int16_t pcm[SAMPLES_PER_PACKET];
    static uint8_t packet[PACKET_SIZE];

    while (true) {
        if (pcmBuffer.available() < SAMPLES_PER_PACKET) {
            vTaskDelay(1);
            continue;
        }
        if (pcmBuffer.popN(pcm, SAMPLES_PER_PACKET) != SAMPLES_PER_PACKET) {
            vTaskDelay(1);
            continue;
        }

        if (CODEC_HEADROOM_SHIFT != 0) {
            for (size_t i = 0; i < SAMPLES_PER_PACKET; i++) {
                pcm[i] = (int16_t)(pcm[i] / (1 << CODEC_HEADROOM_SHIFT));
            }
        }

        const uint32_t sequence = packetSequence++;
        const uint32_t t0 = micros();
        const int encoded = encoder.encode(pcm, packet + PACKET_HEADER_SIZE);
        lastEncodeUs = micros() - t0;
        if (lastEncodeUs > maxEncodeUs) {
            maxEncodeUs = lastEncodeUs;
        }
        if (encoded < 1 || (size_t)encoded > CODEC_PAYLOAD_BYTES) {
            encodeFailures++;
            vTaskDelay(1);
            continue;
        }

        memcpy(packet, &sequence, sizeof(sequence));
        const uint16_t codecBytes = (uint16_t)encoded;
        memcpy(packet + sizeof(sequence), &codecBytes, sizeof(codecBytes));
        memset(packet + PACKET_HEADER_SIZE + encoded, 0, CODEC_PAYLOAD_BYTES - (size_t)encoded);
        codecPackets.push(packet, PACKET_SIZE);
        notifyRadioTask();
        // The buffer stays full, so this loop would otherwise never block
        // and the idle task on this core would trip the watchdog.
        vTaskDelay(1);
    }
}
#endif

#if !defined(USE_FLRC)
void waitForSamples()
{
#if defined(USE_CODEC)
    if (codecPackets.available() >= 1) {
        return;
    }

    txWaitForSamplesEvents++;
    while (codecPackets.available() < 1) {
        vTaskDelay(1);
    }
#else
    if (pcmBuffer.available() >= SAMPLES_PER_PACKET) { // check if the buffer has packets ready
        return;
    }

    txWaitForSamplesEvents++;
    while (pcmBuffer.available() < SAMPLES_PER_PACKET) { // check if the buffer has no packets
        vTaskDelay(1);
    }
#endif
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
#if defined(USE_CODEC)
    size_t got = 0;
    if (!codecPackets.pop(txPacket, PACKET_SIZE, &got) || got != PACKET_SIZE) {
        return false;
    }
#else
    // Reading sample data from the buffer and Writing the data samples into 'packetSamples' 
    if (pcmBuffer.popN(packetSamples, SAMPLES_PER_PACKET) != SAMPLES_PER_PACKET) {
        return false;
    }

    memcpy(txPacket, &packetSequence, PACKET_HEADER_SIZE);
    packetSequence++;
    memcpy(txPacket + PACKET_HEADER_SIZE, packetSamples, SAMPLES_PER_PACKET * sizeof(int16_t));
#endif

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
#endif

#if defined(USE_FLRC)
bool sendFlrcPacket()
{
#if defined(USE_CODEC)
    size_t got = 0;
    if (!codecPackets.pop(txPacket, PACKET_SIZE, &got) || got != PACKET_SIZE) {
        return false;
    }
#else
    if (pcmBuffer.popN(packetSamples, SAMPLES_PER_PACKET) != SAMPLES_PER_PACKET) {
        return false;
    }

    memcpy(txPacket, &packetSequence, PACKET_HEADER_SIZE);
    packetSequence++;
    memcpy(txPacket + PACKET_HEADER_SIZE, packetSamples, SAMPLES_PER_PACKET * sizeof(int16_t));
#endif

    txDoneFlag = false;
    return flrc.fastTransmit(txPacket, PACKET_SIZE);
}
#endif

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

#if !defined(USE_FLRC)
// LoRa cannot turn the link around at the audio rate, so TX stays on this grid.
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
#endif

void radioTransmitTask(void* /*pv*/)
{
    while (!radioReady) {
        vTaskDelay(1);
    }

#if defined(USE_FLRC)
    while (true) {
#if defined(USE_CODEC)
        while (codecPackets.available() == 0) {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        }
#else
        while (pcmBuffer.available() < SAMPLES_PER_PACKET) {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        }
#endif

        const uint32_t t0 = micros();
        const bool sent = sendFlrcPacket();
        lastStartTransmitUs = micros() - t0;
        if (lastStartTransmitUs > maxStartTransmitUs) {
            maxStartTransmitUs = lastStartTransmitUs;
        }
        if (!sent) {
            txStartFailures++;
            flrc.setPaIdle();
            continue;
        }

        packetsSent++;
        noteTxStart(micros());

        const uint32_t air0 = micros();
        while (!txDoneFlag) {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        }
        lastFinishTransmitUs = micros() - air0;
        if (lastFinishTransmitUs > maxFinishTransmitUs) {
            maxFinishTransmitUs = lastFinishTransmitUs;
        }
        flrc.setPaIdle();
    }
#else
#if defined(USE_CODEC)
    while (codecPackets.available() < 2) {
        vTaskDelay(1);
    }
#else
    while (pcmBuffer.available() < SAMPLES_PER_PACKET * 2) {
        vTaskDelay(1);
    }
#endif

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
        waitForSamples();
        nextStartUs = nextFutureSlot(nextStartUs, micros());
        waitUntilUs(nextStartUs);

        const uint32_t startedUs = micros();
        noteTxStart(startedUs);
        startAudioPacket();
    }
#endif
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
    Serial.print(txStartFailures);
#if defined(USE_CODEC)
    Serial.print(F(" enc="));
    Serial.print(encodeFailures);
    Serial.print(F(" qOvf="));
    Serial.print(codecPackets.overflowCount());
    Serial.print(F(" q="));
    Serial.print(codecPackets.available());
    Serial.print(F(" encUs="));
    Serial.print(lastEncodeUs);
    Serial.print('/');
    Serial.print(maxEncodeUs);
    Serial.print(F(" encStackFree="));
    Serial.print((uint32_t)uxTaskGetStackHighWaterMark(encodeTaskHandle));
#endif
    Serial.println();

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
    const uint32_t payloadBitrate = (uint32_t)((uint64_t)(PACKET_SIZE - PACKET_HEADER_SIZE) * 8 * SAMPLE_RATE / FRAMES_PER_PACKET);
    Serial.print(F(" codec="));
    Serial.print(CODEC_NAME);
    Serial.print(F(" bitrate="));
    Serial.print(payloadBitrate);
    Serial.print(F(" packetBytes="));
    Serial.print(PACKET_SIZE);
    Serial.print(F(" samplesPerPacket="));
    Serial.print(SAMPLES_PER_PACKET);
    Serial.print(F(" channels="));
    Serial.print(PCM_CHANNELS);
    Serial.print(F(" pcmBufferSamples="));
    Serial.print(PCM_BUFFER_SAMPLES);
    Serial.print(F(" framePeriodUs="));
    Serial.print(PACKET_PERIOD_US);
    Serial.print(F(" spiHz="));
    Serial.print(RADIO_SPI_HZ);
    Serial.print(F(" pcmSource=i2sSlave bck="));
    Serial.print(I2S_LINK_BCK_PIN);
    Serial.print(F(" ws="));
    Serial.print(I2S_LINK_WS_PIN);
    Serial.print(F(" din="));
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

    radio.setPacketSentAction(setFlag);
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
    if (!flrc.enableAutoFs() || !flrc.armTxIrq()) {
        Serial.println(F("Unable to arm fast FLRC transmit"));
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

    if (!i2sLinkBeginSlaveRx(SAMPLE_RATE)) {
        Serial.println(F("[I2S] slave RX init failed"));
        while (true) {
            delay(10);
        }
    }
    Serial.println(F("[I2S] slave RX ready, waiting for ESP32 clocks"));
    xTaskCreatePinnedToCore(audioCaptureTask, "pcmIn", 4096, NULL, 2, NULL, 0);
#if defined(USE_CODEC)
    if (!encoder.begin()) {
        Serial.print(F("[CODEC] encoder init failed: "));
        Serial.println(CODEC_NAME);
        while (true) {
            delay(10);
        }
    }
    // Core 1, below the radio task. Core 0 stays with I2S, which blocks, so
    // the idle task on that core can run.
    if (xTaskCreatePinnedToCore(encodeTask, "encode", CODEC_ENCODER_STACK_BYTES, NULL, 2, &encodeTaskHandle, 1) != pdPASS) {
        Serial.println(F("[CODEC] encode task creation failed"));
        while (true) {
            delay(10);
        }
    }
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
