#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

// Pure election and join-pin helpers for the ticker mesh. Host-compilable.
// The ESP boot join, the hold join and the AP-yield join all elect the lowest
// visible BSSID, and the STA must join that same BSSID: without a pin the driver
// picks the strongest ticker AP (WIFI_CONNECT_AP_BY_SIGNAL), which can differ.

struct TickerBssidRecord {
    uint8_t bssid[6];
    int rssi;
};

// Lowest BSSID among the visible ticker APs, skipping our own SoftAP BSSID.
// Returns the number of eligible peers (0 = none) and writes the winner to out_bssid.
inline int ticker_elect_lowest(const TickerBssidRecord* seen, std::size_t n,
                               const uint8_t* own_ap_mac, uint8_t out_bssid[6])
{
    int best = -1;
    int peers = 0;
    for (std::size_t i = 0; i < n; ++i) {
        if (own_ap_mac && std::memcmp(seen[i].bssid, own_ap_mac, 6) == 0) continue;
        ++peers;
        if (best < 0 || std::memcmp(seen[i].bssid, seen[best].bssid, 6) < 0) {
            best = static_cast<int>(i);
        }
    }
    if (best < 0) return 0;
    std::memcpy(out_bssid, seen[best].bssid, 6);
    return peers;
}

struct TickerStaPin {
    bool set;
    uint8_t bssid[6];
};

// The join target handed to the driver. A pinned BSSID makes the STA join the host
// the election chose; a null BSSID leaves the join to the driver.
inline TickerStaPin ticker_sta_pin(const uint8_t* elected_bssid)
{
    TickerStaPin pin{};
    if (elected_bssid) {
        pin.set = true;
        std::memcpy(pin.bssid, elected_bssid, 6);
    }
    return pin;
}
