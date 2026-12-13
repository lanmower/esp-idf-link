#include "ticker_join.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

static int g_checks = 0;
static int g_fail = 0;

#define CHECK(name, cond)                                  \
    do {                                                   \
        ++g_checks;                                        \
        if (!(cond)) {                                     \
            std::printf("FAIL %s\n", name);               \
            ++g_fail;                                      \
        }                                                  \
    } while (0)

static const uint8_t kLowHost[6]  = {0x10, 0x00, 0x00, 0x00, 0x00, 0x01};
static const uint8_t kMidHost[6]  = {0x10, 0x00, 0x00, 0x00, 0x00, 0x05};
static const uint8_t kHighHost[6] = {0xe4, 0x65, 0xb8, 0x76, 0xcf, 0xc5};

static bool same(const uint8_t* a, const uint8_t* b) { return std::memcmp(a, b, 6) == 0; }

// The driver joins the strongest ticker AP when no BSSID is pinned.
static int strongestIndex(const TickerBssidRecord* seen, int n) {
    int best = 0;
    for (int i = 1; i < n; ++i) {
        if (seen[i].rssi > seen[best].rssi) best = i;
    }
    return best;
}

static void checkTwoVisibleHosts() {
    TickerBssidRecord seen[2] = {};
    std::memcpy(seen[0].bssid, kHighHost, 6);
    seen[0].rssi = -40;
    std::memcpy(seen[1].bssid, kLowHost, 6);
    seen[1].rssi = -75;

    uint8_t elected[6] = {0};
    CHECK("two visible hosts: two peers", ticker_elect_lowest(seen, 2, nullptr, elected) == 2);
    CHECK("election picks the lowest BSSID, not the strongest", same(elected, kLowHost));

    const int strongest = strongestIndex(seen, 2);
    CHECK("the driver default would pick the strongest host", same(seen[strongest].bssid, kHighHost));
    CHECK("an unpinned join would not be the elected host", !same(seen[strongest].bssid, elected));

    const TickerStaPin pin = ticker_sta_pin(elected);
    CHECK("the pin is set to the elected BSSID", pin.set && same(pin.bssid, kLowHost));
}

static void checkOwnApIsNeverElected() {
    TickerBssidRecord seen[2] = {};
    std::memcpy(seen[0].bssid, kLowHost, 6);
    seen[0].rssi = -50;
    std::memcpy(seen[1].bssid, kMidHost, 6);
    seen[1].rssi = -60;

    uint8_t out[6] = {0};
    CHECK("own AP is skipped: one peer left", ticker_elect_lowest(seen, 2, kLowHost, out) == 1);
    CHECK("own AP is never elected even when lowest", same(out, kMidHost));

    uint8_t untouched[6] = {0x77, 0x77, 0x77, 0x77, 0x77, 0x77};
    CHECK("only our own AP visible: no peer", ticker_elect_lowest(seen, 1, kLowHost, untouched) == 0);
    CHECK("no peer leaves the output untouched", untouched[0] == 0x77);
    CHECK("empty scan: no peer", ticker_elect_lowest(seen, 0, nullptr, untouched) == 0);
}

static void checkSingleHost() {
    TickerBssidRecord seen[1] = {};
    std::memcpy(seen[0].bssid, kHighHost, 6);
    seen[0].rssi = -50;
    uint8_t out[6] = {0};
    CHECK("single peer is elected and pinned", ticker_elect_lowest(seen, 1, nullptr, out) == 1 && same(out, kHighHost));
}

static void checkPin() {
    const TickerStaPin set = ticker_sta_pin(kMidHost);
    CHECK("an elected BSSID pins the join", set.set && same(set.bssid, kMidHost));
    const TickerStaPin open = ticker_sta_pin(nullptr);
    CHECK("no elected BSSID leaves the join unpinned", !open.set);
}

int main() {
    checkTwoVisibleHosts();
    checkOwnApIsNeverElected();
    checkSingleHost();
    checkPin();
    if (g_fail == 0) {
        std::printf("TICKER BSSID PIN WITNESS: PASS (%d checks, %d failed)\n", g_checks, g_fail);
        return EXIT_SUCCESS;
    }
    std::printf("TICKER BSSID PIN WITNESS: FAIL (%d checks, %d failed)\n", g_checks, g_fail);
    return EXIT_FAILURE;
}
