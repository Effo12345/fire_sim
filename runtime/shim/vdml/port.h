#pragma once
// An ADI handle packs the smart port of the expander and the ADI port into one integer.
#include <cstdint>

#define get_ports(ports, smart_port, adi_port)                                                                         \
    {                                                                                                                  \
        const std::uint32_t both = static_cast<std::uint32_t>(ports);                                                  \
        smart_port = both & 0xFFFF;                                                                                    \
        adi_port = both >> 16;                                                                                         \
    }

static inline std::uint32_t merge_adi_ports(std::uint8_t smart_port, std::uint8_t adi_port) {
    return (static_cast<std::uint32_t>(adi_port) << 16) | smart_port;
}
