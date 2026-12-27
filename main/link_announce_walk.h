#pragma once

#include <cstdint>

constexpr unsigned LINK_ANNOUNCE_HEADER_BYTES = 20;
constexpr unsigned LINK_ANNOUNCE_ENTRY_HEADER_BYTES = 8;

inline uint32_t link_announce_be32(const uint8_t* p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

template <typename Visit>
inline void link_announce_each_entry(const uint8_t* d, unsigned len, Visit visit)
{
    unsigned off = LINK_ANNOUNCE_HEADER_BYTES;
    while (off <= len && len - off >= LINK_ANNOUNCE_ENTRY_HEADER_BYTES) {
        const uint32_t key = link_announce_be32(d + off);
        const uint32_t size = link_announce_be32(d + off + 4);
        if (size > len - off - LINK_ANNOUNCE_ENTRY_HEADER_BYTES) return;
        visit(key, d + off + LINK_ANNOUNCE_ENTRY_HEADER_BYTES, size);
        off += LINK_ANNOUNCE_ENTRY_HEADER_BYTES + size;
    }
}
