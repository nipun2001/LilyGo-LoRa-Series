/*
  Stereo I2S master for the PCM5122 and the T3-S3 TX slave.
  The wire stays stereo so both devices see the same Philips frames.
  SAMPLE_RATE and stereo must match SAMPLE_RATE and PCM_CHANNELS in
  examples/LoRa/T3S3/SX1280PA_FLRC_Audio/LinkConfig.h.
  This sketch does not depend on the radio codec.

    ESP32 GPIO 25  ->  PCM5122 BCK   and T3-S3 GPIO 15
    ESP32 GPIO 33  ->  PCM5122 WSEL  and T3-S3 GPIO 16
    ESP32 GPIO 32  ->  PCM5122 DIN   and T3-S3 GPIO 38
    ESP32 GND      ->  PCM5122 GND   and T3-S3 GND

  Leave PCM5122 MCK unconnected.
  Both FLRC and LoRa send both channels. Music and sine use this same clock.
  A2DP often arrives at 44100 Hz, which passes straight through. The I2S
  clock stays at SAMPLE_RATE, and the sink resamples only when the phone
  rate is different, such as 48000 Hz.
*/

#define TEST_SINE 0

#include "AudioTools.h"

const int PIN_BCK = 25;
const int PIN_WS = 33;
const int PIN_DATA = 32;
const uint16_t SAMPLE_RATE = 44100;
// Stereo on the wire. Both radio modems send both channels.
AudioInfo info(SAMPLE_RATE, 2, 16);
I2SStream i2s;

#if TEST_SINE
SineGenerator<int16_t> sineWave(SAMPLE_RATE);
GeneratedSoundStream<int16_t> sound(sineWave);
StreamCopy copier(i2s, sound);
#else
#include "BluetoothA2DPSink.h"

// ResampleStream calls flush() on its output before every chunk, and
// I2SStream::flush() zeroes the DMA buffer. Forward writes and drop flush().
class I2sWriteOnly : public Print
{
public:
    size_t write(uint8_t b) override { return i2s.write(&b, 1); }
    size_t write(const uint8_t* data, size_t len) override { return i2s.write(data, len); }
    int availableForWrite() override { return i2s.availableForWrite(); }
    void flush() override {}
};

I2sWriteOnly i2sOut;
// Linear interpolator. Resampling stereo is a light load next to SBC decode.
ResampleStream resample;
BluetoothA2DPSink a2dp_sink(resample);

void onA2dpSampleRate(uint16_t rate)
{
    Serial.printf("A2DP source %u Hz, I2S locked at %u Hz\n", rate, SAMPLE_RATE);
    if (rate == SAMPLE_RATE) {
        Serial.printf("Source already %u Hz, resampling bypassed\n", SAMPLE_RATE);
    } else {
        Serial.printf("Resampling %u Hz -> %u Hz\n", rate, SAMPLE_RATE);
    }
    // Keep the master clock at SAMPLE_RATE even if a library path retunes I2S.
    i2s.setAudioInfo(info);
}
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
    resample.setOutput(i2sOut);
    resample.setTargetSampleRate(SAMPLE_RATE);
    if (!resample.begin(info, SAMPLE_RATE)) {
        Serial.println("Resampler begin failed");
        while (true) {
            delay(1000);
        }
    }
    a2dp_sink.set_sample_rate_callback(onA2dpSampleRate);
    a2dp_sink.start("LilyGo-A2DP");
    Serial.println("Bluetooth sink LilyGo-A2DP. Connect a phone and play audio.");
    Serial.printf("I2S stays %u Hz. Other source rates are resampled.\n", SAMPLE_RATE);
#endif
}

void loop()
{
#if TEST_SINE
    copier.copy();
#endif
}
