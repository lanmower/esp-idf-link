// Host witness for main/link_rx_probe.h (LINK_SESS experiment tallies).
// Build: g++ -std=gnu++17 -Wall -Wextra -Werror -I main tools/link-rx-probe-witness.cpp

#include "link_rx_probe.h"

#include <cstdio>
#include <cstring>
#include <vector>

using namespace link_rx_probe;

static int failures = 0;

static void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) ++failures;
}

// Build an Ethernet II frame carrying IPv4 + UDP with the given addresses and ports.
static std::vector<uint8_t> udpFrame(uint32_t src, uint32_t dst, uint16_t sport, uint16_t dport,
                                     uint8_t ihlWords = 5, uint8_t proto = 17) {
    const size_t ihl = (size_t)ihlWords * 4u;
    std::vector<uint8_t> f(14 + ihl + 8 + 12, 0);
    f[12] = 0x08; f[13] = 0x00;
    uint8_t* ip = f.data() + 14;
    ip[0] = (uint8_t)(0x40 | ihlWords);
    ip[9] = proto;
    for (int i = 0; i < 4; ++i) {
        ip[12 + i] = (uint8_t)(src >> (24 - 8 * i));
        ip[16 + i] = (uint8_t)(dst >> (24 - 8 * i));
    }
    uint8_t* udp = ip + ihl;
    udp[0] = (uint8_t)(sport >> 8); udp[1] = (uint8_t)sport;
    udp[2] = (uint8_t)(dport >> 8); udp[3] = (uint8_t)dport;
    return f;
}

int main() {
    const uint32_t pi = kPiIpHost;                  // 192.168.4.1
    const uint32_t esp = 0xC0A80413u;               // 192.168.4.19
    const uint32_t group = 0xE04E4E4Bu;             // 224.76.78.75

    UdpFrame u{};
    {
        auto f = udpFrame(pi, esp, 33138, 57645);
        check(parse_udp_frame(f.data(), f.size(), u), "IPv4/UDP frame parses");
        check(u.srcIp == pi && u.dstIp == esp, "addresses decoded in host order");
        check(u.srcPort == 33138 && u.dstPort == 57645, "ports decoded big-endian");
    }
    {
        auto f = udpFrame(pi, esp, 1, 2, 6);
        check(parse_udp_frame(f.data(), f.size(), u) && u.dstPort == 2, "IHL 6 (options) honoured");
    }
    {
        auto f = udpFrame(pi, esp, 1, 2);
        f[12] = 0x08; f[13] = 0x06; // ARP
        check(!parse_udp_frame(f.data(), f.size(), u), "ARP ethertype rejected");
    }
    {
        auto f = udpFrame(pi, esp, 1, 2, 5, 6); // TCP
        check(!parse_udp_frame(f.data(), f.size(), u), "TCP protocol rejected");
    }
    {
        auto f = udpFrame(pi, esp, 1, 2);
        check(!parse_udp_frame(f.data(), 20, u), "truncated frame rejected");
        check(!parse_udp_frame(nullptr, 0, u), "null frame rejected");
    }
    {
        auto f = udpFrame(pi, esp, 1, 2, 5);
        f[14] = 0x55; // version 5
        check(!parse_udp_frame(f.data(), f.size(), u), "non-IPv4 version rejected");
    }
    check(is_unicast(esp), "192.168.4.19 is unicast");
    check(!is_unicast(group), "224.76.78.75 is not unicast");
    check(!is_unicast(0xFFFFFFFFu), "limited broadcast is not unicast");

    PortTable<4> t;
    t.add(57645); t.add(57646); t.add(57645); t.add(57647); t.add(57648); t.add(57649);
    check(t.used == 4, "table keeps first N distinct ports");
    check(t.e[0].port == 57645 && t.e[0].count == 2, "repeat port counts in place");
    check(t.overflow == 1, "a port past N counted as overflow");

    std::printf("LINK RX PROBE WITNESS: %s (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}
