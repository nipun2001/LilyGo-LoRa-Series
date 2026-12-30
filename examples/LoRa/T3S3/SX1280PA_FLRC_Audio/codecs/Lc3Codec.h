#pragma once

#include <lc3.h>
#include <stdint.h>

#include "LinkConfig.h"

// liblc3 rejects 44100. Its documented 44.1 kHz use sets the context up at
// 48000 and passes the 44.1 kHz samples through unchanged.
// The payload is the left frame followed by the right frame.
namespace lc3link {

constexpr int kFrameUs = 10000;
constexpr int kInternalRate = 48000;
constexpr int kPcmRate = 0;
constexpr int kChannelBytes = (int)(CODEC_PAYLOAD_BYTES / PCM_CHANNELS);

static_assert(CODEC_PAYLOAD_BYTES % PCM_CHANNELS == 0, "LC3 payload splits evenly per channel");
static_assert(kChannelBytes >= LC3_MIN_FRAME_BYTES && kChannelBytes <= LC3_MAX_FRAME_BYTES,
              "LC3 frame size out of range");

inline bool frameMatches()
{
    return lc3_frame_samples(kFrameUs, kInternalRate) == (int)FRAMES_PER_PACKET;
}

}  // namespace lc3link

class LinkEncoder {
public:
    bool begin()
    {
        if (!lc3link::frameMatches() ||
            lc3_encoder_size(lc3link::kFrameUs, lc3link::kInternalRate) > sizeof(mem[0])) {
            return false;
        }
        for (size_t ch = 0; ch < PCM_CHANNELS; ch++) {
            enc[ch] = lc3_setup_encoder(lc3link::kFrameUs, lc3link::kInternalRate, lc3link::kPcmRate, &mem[ch]);
            if (enc[ch] == nullptr) {
                return false;
            }
        }
        return true;
    }

    int encode(const int16_t* pcm, uint8_t* out)
    {
        for (size_t ch = 0; ch < PCM_CHANNELS; ch++) {
            if (lc3_encode(enc[ch], LC3_PCM_FORMAT_S16, pcm + ch, (int)PCM_CHANNELS,
                           lc3link::kChannelBytes, out + ch * lc3link::kChannelBytes) < 0) {
                return -1;
            }
        }
        return (int)CODEC_PAYLOAD_BYTES;
    }

private:
    lc3_encoder_mem_48k_t mem[PCM_CHANNELS];
    lc3_encoder_t enc[PCM_CHANNELS] = {};
};

class LinkDecoder {
public:
    bool begin()
    {
        if (!lc3link::frameMatches() ||
            lc3_decoder_size(lc3link::kFrameUs, lc3link::kInternalRate) > sizeof(mem[0])) {
            return false;
        }
        return setup();
    }

    int decode(const uint8_t* in, int bytes, int16_t* pcm)
    {
        if (in == nullptr || bytes != (int)CODEC_PAYLOAD_BYTES) {
            return -1;
        }
        return run(in, pcm);
    }

    int conceal(int16_t* pcm)
    {
        return run(nullptr, pcm);
    }

    void reset()
    {
        setup();
    }

    uint32_t concealedCount() const
    {
        return concealed;
    }

private:
    bool setup()
    {
        for (size_t ch = 0; ch < PCM_CHANNELS; ch++) {
            dec[ch] = lc3_setup_decoder(lc3link::kFrameUs, lc3link::kInternalRate, lc3link::kPcmRate, &mem[ch]);
            if (dec[ch] == nullptr) {
                return false;
            }
        }
        return true;
    }

    int run(const uint8_t* in, int16_t* pcm)
    {
        bool plc = false;
        for (size_t ch = 0; ch < PCM_CHANNELS; ch++) {
            const uint8_t* frame = (in != nullptr) ? in + ch * lc3link::kChannelBytes : nullptr;
            const int ret = lc3_decode(dec[ch], frame, lc3link::kChannelBytes,
                                       LC3_PCM_FORMAT_S16, pcm + ch, (int)PCM_CHANNELS);
            if (ret < 0) {
                return -1;
            }
            plc = plc || ret == 1;
        }
        if (plc) {
            concealed++;
        }
        return (int)FRAMES_PER_PACKET;
    }

    lc3_decoder_mem_48k_t mem[PCM_CHANNELS];
    lc3_decoder_t dec[PCM_CHANNELS] = {};
    uint32_t concealed = 0;
};
