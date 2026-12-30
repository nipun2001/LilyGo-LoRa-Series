#pragma once

#include "LinkConfig.h"

// Compile-time frame codec. One codec frame fills one radio packet.
// Each backend defines the same two classes:
//
// class LinkEncoder {
//     bool begin();
//     // SAMPLES_PER_PACKET interleaved samples in, returns payload bytes or < 0.
//     int encode(const int16_t* pcm, uint8_t* out);
// };
//
// class LinkDecoder {
//     bool begin();
//     // Returns frames per channel written, or < 0.
//     int decode(const uint8_t* in, int bytes, int16_t* pcm);
//     int conceal(int16_t* pcm);
//     void reset();
//     // Stereo frames produced by concealment, from conceal() or a bad frame.
//     uint32_t concealedCount() const;
// };
//
// A codec keeps state across frames and is not safe to call from two tasks.

#if LINK_CODEC == LINK_CODEC_LC3
#include "codecs/Lc3Codec.h"
#elif defined(USE_CODEC)
#error "No codec backend for LINK_CODEC"
#endif
