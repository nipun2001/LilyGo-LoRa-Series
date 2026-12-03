/*
  8 kHz stereo sine on I2S. Shares the bus with PCM5122 and T3-S3 TX.
  The wire stays stereo so the PCM5122 and the T3-S3 see the same Philips
  frames. The T3-S3 keeps the left channel. Match SAMPLE_RATE in the TX/RX sketches.

    ESP32 GPIO 25  ->  PCM5122 BCK   and T3-S3 GPIO 15
    ESP32 GPIO 33  ->  PCM5122 WSEL  and T3-S3 GPIO 16
    ESP32 GPIO 32  ->  PCM5122 DIN   and T3-S3 GPIO 38
    ESP32 GND      ->  PCM5122 GND   and T3-S3 GND

  Leave PCM5122 MCK unconnected.
  T3-S3 TX keeps only the left channel for the radio.
*/

#define TEST_SINE 1

#include "AudioTools.h"

const int PIN_BCK = 25;
const int PIN_WS = 33;
const int PIN_DATA = 32;
const uint16_t SAMPLE_RATE = 22050;
// Stereo on the wire. TX keeps the left channel for the radio.
AudioInfo info(SAMPLE_RATE, 2, 16);
I2SStream i2s;

#if TEST_SINE
SineGenerator<int16_t> sineWave(SAMPLE_RATE);
GeneratedSoundStream<int16_t> sound(sineWave);
StreamCopy copier(i2s, sound);
#else
#include "BluetoothA2DPSink.h"
BluetoothA2DPSink a2dp_sink(i2s);
#endif

void setupI2S()
{
    auto cfg = i2s.defaultConfig(TX_MODE);
    cfg.copyFrom(info);
    cfg.pin_bck = PIN_BCK;
    cfg.pin_ws = PIN_WS;
    cfg.pin_data = PIN_DATA;
    if (!i2s.begin(cfg)) {
        Serial.println("I2S begin failed");
        while (true) {
            delay(1000);
        }
    }
}

void setup()
{
    Serial.begin(115200);
    delay(200);
    Serial.println();
    Serial.printf("%u Hz stereo I2S source\n", SAMPLE_RATE);
    Serial.printf("BCK=%d  WSEL=%d  DIN=%d\n", PIN_BCK, PIN_WS, PIN_DATA);

    setupI2S();

#if TEST_SINE
    sineWave.begin(info, 440.0);
    Serial.printf("Playing 440 Hz sine at %u Hz stereo (L=R).\n", SAMPLE_RATE);
#else
    a2dp_sink.start("LilyGo-A2DP");
    Serial.println("Bluetooth sink LilyGo-A2DP. Connect a phone and play audio.");
#endif
}

void loop()
{
#if TEST_SINE
    copier.copy();
#endif
}
