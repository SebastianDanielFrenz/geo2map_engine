#include "g2m/acquire/webp_decode.h"

#include <webp/decode.h>

namespace g2m {

Result<DecodedRgba> decode_webp_rgba(std::span<const std::uint8_t> bytes, int max_dimension, std::uint64_t max_pixels) {
    int w = 0, h = 0;
    if (bytes.empty() || !WebPGetInfo(bytes.data(), bytes.size(), &w, &h))
        return make_error(ErrorCode::Malformed, "webp: not a WebP stream");
    if (w <= 0 || h <= 0 || w > max_dimension || h > max_dimension ||
        static_cast<std::uint64_t>(w) * static_cast<std::uint64_t>(h) > max_pixels)
        return make_error(ErrorCode::LimitExceeded, "webp: image dimensions " + std::to_string(w) + "x" + std::to_string(h) + " over the limit");
    DecodedRgba out;
    out.width = w;
    out.height = h;
    out.rgba.resize(static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 4);
    if (!WebPDecodeRGBAInto(bytes.data(), bytes.size(), out.rgba.data(), out.rgba.size(), w * 4))
        return make_error(ErrorCode::Malformed, "webp: decode failed");
    return out;
}

} // namespace g2m
