// g2m/acquire/webp_decode.h - WebP (libwebp) to tightly packed row-major RGBA8, bounded. Mapterhorn tiles are lossless
// WebP with Terrarium heights in RGB, so the decode is exact. No libwebp type appears here.
#pragma once

#include "g2m/core/result.h"

#include <cstdint>
#include <span>
#include <vector>

namespace g2m {

struct DecodedRgba {
    int width = 0;
    int height = 0;
    std::vector<std::uint8_t> rgba;   // width * height * 4
};

// Rejects a stream that is not WebP, whose dimensions are zero, over `max_dimension` on a side or over `max_pixels`
// in total (checked before any pixel buffer is allocated), or that fails to decode.
Result<DecodedRgba> decode_webp_rgba(std::span<const std::uint8_t> bytes, int max_dimension = 1024,
                                     std::uint64_t max_pixels = 1u << 20);

} // namespace g2m
