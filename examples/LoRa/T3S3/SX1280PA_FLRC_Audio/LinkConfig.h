#pragma once

// Link contract for the T3-S3 TX and RX sketches. Change a mode, then
// rebuild both boards. The ESP32 I2S master must clock SAMPLE_RATE, stereo.
//
// Select the codec with [codec] extends in platformio.ini. codec_pcm sends raw PCM:
// 4-byte sequence + interleaved int16.
// Comment out USE_FLRC for the SX1280 LoRa path.
#define USE_FLRC

#define LINK_CODEC_PCM 1
#define LINK_CODEC_LC3 2

#if !defined(LINK_CODEC)
#error "LINK_CODEC is not set. Build with T3_S3_SX1280_PA_BOARD_1 or T3_S3_SX1280_PA_BOARD_2."
#elif LINK_CODEC == LINK_CODEC_LC3
#define USE_CODEC
#elif LINK_CODEC != LINK_CODEC_PCM
#error "Unknown LINK_CODEC"
#endif

#include <RadioLib.h>
#include <stddef.h>
#include <stdint.h>

// I2S is always stereo at this rate. Both modems send both channels.
constexpr uint32_t SAMPLE_RATE = 44100;
constexpr size_t PCM_CHANNELS = 2;

constexpr float CONFIG_RADIO_FREQ = 2480.0f;

constexpr uint16_t CONFIG_FLRC_BIT_RATE = 1300;
constexpr uint8_t CONFIG_FLRC_CODING_RATE = 4;  // uncoded
constexpr uint16_t CONFIG_FLRC_PREAMBLE_BITS = 16;
constexpr uint8_t CONFIG_FLRC_DATA_SHAPING = RADIOLIB_SHAPING_0_5;

constexpr float CONFIG_LORA_BANDWIDTH_KHZ = 1625.0f;
constexpr uint8_t CONFIG_LORA_SPREADING_FACTOR = 5;
// 4/4 and 12 symbols. TX and RX used to disagree (RX was 4/5 and 16).
constexpr uint8_t CONFIG_LORA_CODING_RATE = 4;
constexpr uint8_t CONFIG_LORA_SYNC_WORD = RADIOLIB_SX128X_SYNC_WORD_PRIVATE;
constexpr uint16_t CONFIG_LORA_PREAMBLE_SYMBOLS = 12;

inline void linkCopyFlrcSyncWord(uint8_t out[4])
{
    out[0] = 0x03;
    out[1] = 0x23;
    out[2] = 0x45;
    out[3] = 0x68;
}

#if LINK_CODEC == LINK_CODEC_LC3
// 480 samples per channel last 10.88 ms at 44.1 kHz. 120 bytes of payload
// (60 per channel) is 88.2 kbps.
constexpr const char* CODEC_NAME = "LC3";
constexpr size_t FRAMES_PER_PACKET = 480;
constexpr size_t CODEC_PAYLOAD_BYTES = 120;
// One bit is 6 dB, applied only to the encoder input.
constexpr int CODEC_HEADROOM_SHIFT = 0;
constexpr uint32_t CODEC_MAX_CONCEAL_FRAMES = 3;
constexpr uint32_t CODEC_ENCODER_STACK_BYTES = 16 * 1024;
constexpr uint32_t CODEC_DECODER_STACK_BYTES = 16 * 1024;
#else
constexpr const char* CODEC_NAME = "PCM";
constexpr uint32_t CODEC_DECODER_STACK_BYTES = 8192;
#endif

#if defined(USE_CODEC)
constexpr size_t SAMPLES_PER_PACKET = FRAMES_PER_PACKET * PCM_CHANNELS;
constexpr size_t PACKET_HEADER_SIZE = 6;
constexpr size_t PACKET_SIZE = PACKET_HEADER_SIZE + CODEC_PAYLOAD_BYTES;
#else
// Raw PCM. Frame count is whatever still fits the modem FIFO.
constexpr size_t PACKET_HEADER_SIZE = 4;
#if defined(USE_FLRC)
// 30 stereo frames: 4 byte sequence + 120 PCM bytes, inside the 127-byte FIFO.
// At 24 kHz that is 1250 us of audio. 44.1 kHz raw stereo cannot fit FLRC.
constexpr size_t FRAMES_PER_PACKET = 30;
#else
// 62 stereo frames: 4 + 248 bytes, inside the 255-byte LoRa payload.
constexpr size_t FRAMES_PER_PACKET = 62;
#endif
constexpr size_t SAMPLES_PER_PACKET = FRAMES_PER_PACKET * PCM_CHANNELS;
constexpr size_t PACKET_SIZE = PACKET_HEADER_SIZE + SAMPLES_PER_PACKET * sizeof(int16_t);
#endif

// LoRa TX uses this grid. FLRC sends on TxDone instead of waiting a slot.
constexpr uint32_t PACKET_PERIOD_US = (uint32_t)((1000000UL * FRAMES_PER_PACKET) / SAMPLE_RATE);

#if defined(USE_FLRC)
static_assert(PACKET_SIZE <= 127, "FLRC FIFO holds 127 bytes");
#else
static_assert(PACKET_SIZE <= 255, "SX1280 LoRa payload max is 255 bytes");
#endif
static_assert(PCM_CHANNELS == 2, "I2S and both modems carry stereo");
