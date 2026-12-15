#pragma once
// LINK_SESS experiment only: Wi-Fi receive and measurement-socket tallies per UDP port.
// Plain C++ so tools/link-rx-probe-witness.cpp can host-test the parser and the tally.

#include <cstddef>
#include <cstdint>

namespace link_rx_probe {

constexpr uint32_t kPiIpHost = 0xC0A80401u; // 192.168.4.1, the Pi AP in the mesh

struct UdpFrame {
    uint32_t srcIp;
    uint32_t dstIp;
    uint16_t srcPort;
    uint16_t dstPort;
};

inline uint16_t be16(const uint8_t* p) { return (uint16_t)((p[0] << 8) | p[1]); }

inline uint32_t be32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

// Ethernet II + IPv4 + UDP only. Other ethertypes, protocols and short frames are rejected.
inline bool parse_udp_frame(const uint8_t* f, size_t len, UdpFrame& out) {
    if (!f || len < 14 + 20 + 8) return false;
    if (be16(f + 12) != 0x0800) return false;
    const uint8_t* ip = f + 14;
    if ((ip[0] >> 4) != 4) return false;
    const size_t ihl = (size_t)(ip[0] & 0x0F) * 4u;
    if (ihl < 20 || len < 14 + ihl + 8) return false;
    if (ip[9] != 17) return false;
    const uint8_t* udp = ip + ihl;
    out.srcIp = be32(ip + 12);
    out.dstIp = be32(ip + 16);
    out.srcPort = be16(udp);
    out.dstPort = be16(udp + 2);
    return true;
}

// Unicast: not IPv4 multicast (224.0.0.0/4) and not the limited broadcast address.
inline bool is_unicast(uint32_t ip) {
    return (ip >> 28) != 0xEu && ip != 0xFFFFFFFFu;
}

// Append-only tally keyed by UDP port. An index never moves, so per-index deltas stay valid.
template <int N>
struct PortTable {
    struct Entry {
        uint16_t port;
        uint32_t count;
    };
    Entry e[N] = {};
    int used = 0;
    uint32_t overflow = 0;

    void add(uint16_t port) {
        for (int i = 0; i < used; ++i) {
            if (e[i].port == port) {
                ++e[i].count;
                return;
            }
        }
        if (used < N) {
            e[used].port = port;
            e[used].count = 1;
            ++used;
        } else {
            ++overflow;
        }
    }
};

} // namespace link_rx_probe
