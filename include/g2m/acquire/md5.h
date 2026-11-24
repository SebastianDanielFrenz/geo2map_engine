// g2m/acquire/md5.h - MD5 (RFC 1321), only to check a download against the checksum its host publishes (Geofabrik's
// .md5 files, Mapterhorn's md5sum). Never used for identity: pins and content addressing are SHA-256.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace g2m {

class Md5 {
public:
    using Digest = std::array<std::uint8_t, 16>;
    Md5();
    Md5& update(const void* data, std::size_t size);
    Md5& update(std::string_view s) { return update(s.data(), s.size()); }
    Digest finish();   // the object must not be updated afterwards
    static Digest of(std::string_view s);

private:
    void block(const std::uint8_t* p);
    std::array<std::uint32_t, 4> state_;
    std::array<std::uint8_t, 64> buf_{};
    std::size_t buf_len_ = 0;
    std::uint64_t total_len_ = 0;
};

std::string md5_hex(const Md5::Digest& d);   // lower-case

} // namespace g2m
