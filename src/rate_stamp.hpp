#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>

namespace fsensors {
// The monitored stamped message types all start with std_msgs/Header.
// Humble Fast DDS / Cyclone DDS serialize them as plain CDR, BE or LE.
inline std::optional<uint64_t> cdr_header_stamp(const uint8_t* buf, size_t size) {
    if (!buf || size < 12 || buf[0] != 0 || buf[1] > 1) return std::nullopt;
    auto u32 = [&](const uint8_t* p) {
        uint32_t v = 0;
        for (int i = 0; i < 4; ++i) v = (v << 8) | p[buf[1] ? 3 - i : i];
        return v;
    };
    auto sec = u32(buf + 4), ns = u32(buf + 8);
    if (ns >= 1000000000U || sec > 0x7fffffffU) return std::nullopt;
    return uint64_t(sec) * 1000000000 + ns;
}
}
