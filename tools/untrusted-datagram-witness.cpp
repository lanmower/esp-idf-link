#include "link_platform_shim.hpp"

#include <ableton/link/Beats.hpp>
#include <ableton/link/ClientSessionTimelines.hpp>
#include <ableton/link/Phase.hpp>
#include <ableton/link/Tempo.hpp>
#include <ableton/link/Timeline.hpp>

#include "link_announce_walk.h"
#include "ltmp_request.h"
#include "status_request_guard.h"

#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <vector>

namespace
{
using ableton::link::Beats;
using ableton::link::Tempo;
using ableton::link::Timeline;

int failures = 0;

void check(const char* name, bool ok)
{
    std::printf("%s: %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++failures;
}

void put32(std::vector<uint8_t>& v, uint32_t x)
{
    for (int shift = 24; shift >= 0; shift -= 8) v.push_back(static_cast<uint8_t>(x >> shift));
}

unsigned walk(const std::vector<uint8_t>& d, uint64_t& touched)
{
    std::unique_ptr<uint8_t[]> exact(new uint8_t[d.size()]);
    if (!d.empty()) std::memcpy(exact.get(), d.data(), d.size());
    unsigned entries = 0;
    link_announce_each_entry(exact.get(), static_cast<unsigned>(d.size()),
                             [&](uint32_t, const uint8_t* v, uint32_t size) {
                                 ++entries;
                                 for (uint32_t i = 0; i < size; ++i) touched += v[i];
                             });
    return entries;
}

void announceScenarios()
{
    uint64_t touched = 0;
    const uint32_t hostile[] = {0xFFFFFFF8u, 0xFFFFFFF0u, 0xFFFFFFFFu, 0xFFFFFFE4u, 0x80000000u, 9u};
    bool bounded = true;
    for (uint32_t size : hostile) {
        std::vector<uint8_t> d(20, 0);
        put32(d, 0x73657373u);
        put32(d, size);
        d.resize(d.size() + 8, 1);
        bounded = bounded && walk(d, touched) == 0;
    }
    check("an entry size past the datagram, wrapping sizes included, ends the walk", bounded);

    std::vector<uint8_t> good(20, 0);
    put32(good, 0x73657373u);
    put32(good, 8);
    good.resize(good.size() + 8, 2);
    put32(good, 0x6d657034u);
    put32(good, 6);
    good.resize(good.size() + 6, 3);
    check("well-formed sess and mep4 entries are both visited", walk(good, touched) == 2);
    check("a datagram shorter than the header has no entry", walk(std::vector<uint8_t>(12, 0), touched) == 0);

    std::mt19937 rng(1);
    for (int i = 0; i < 200000; ++i) {
        std::vector<uint8_t> d(rng() % 96);
        for (uint8_t& b : d) b = static_cast<uint8_t>(rng());
        if (d.size() >= 28 && (i & 1)) {
            d[24] = d[25] = d[26] = (i & 2) ? 0xFF : 0x00;
        }
        walk(d, touched);
    }
    check("200000 random datagrams stay inside their own bytes", touched > 0);
}

double beatAfterForce(int64_t beat0Us, double quantum, double bpm, int64_t nowUs, int64_t& nextPulseDueUs)
{
    Timeline tl{Tempo(bpm), Beats{0.0}, std::chrono::microseconds(1000000)};
    const auto at = std::chrono::microseconds(beat0Us);
    const Beats current = ableton::link::toPhaseEncodedBeats(tl, at, Beats{quantum});
    const Beats closest = ableton::link::closestPhaseMatch(current, Beats{0.0}, Beats{quantum});
    tl = ableton::link::shiftClientTimeline(tl, closest - current);
    tl.beatOrigin = tl.beatOrigin + (Beats{0.0} - closest);
    const double beat = ableton::link::toPhaseEncodedBeats(
        tl, std::chrono::microseconds(nowUs), Beats{16.0}).floating();
    const double next = (std::floor(beat * 24.0) + 1.0) / 24.0;
    nextPulseDueUs = ableton::link::fromPhaseEncodedBeats(tl, Beats{next}, Beats{16.0}).count();
    return beat;
}

void ltmpScenarios()
{
    check("the looper's quantum and a recent beat0 are used",
          ltmpPhaseUsable(5000000, 16000000) && ltmpPhaseUsable(-3600000000, 64000000)
          && ltmpPhaseUsable(0, 128000000));

    const int64_t badBeat0[] = {INT64_MAX, INT64_MIN, 1000000000000000000, LTMP_MAX_ABS_BEAT0_US + 1,
                                -LTMP_MAX_ABS_BEAT0_US - 1};
    bool rejected = true;
    for (int64_t beat0 : badBeat0) rejected = rejected && !ltmpPhaseUsable(beat0, 16000000);
    const int64_t badQuantum[] = {INT64_MAX, LTMP_MAX_QUANTUM_UB + 1, 0, -1, INT64_MIN};
    for (int64_t quantumUb : badQuantum) rejected = rejected && !ltmpPhaseUsable(5000000, quantumUb);
    check("a phase outside the Link integer range is dropped", rejected);

    int64_t unboundedDue = 0;
    const double unbounded = beatAfterForce(1000000000000000000, 16.0, 120.0, 60000000, unboundedDue);
    check("control: an unbounded beat0 moves the real Link session by more than 1e12 beats",
          std::fabs(unbounded) > 1.0e12);

    const int64_t edgeBeat0[] = {-LTMP_MAX_ABS_BEAT0_US, -3600000000, 0, 5000000, LTMP_MAX_ABS_BEAT0_US};
    const int64_t edgeQuantum[] = {1, 3, 16000000, 128000000, LTMP_MAX_QUANTUM_UB};
    bool sane = true;
    for (int64_t beat0 : edgeBeat0) {
        for (int64_t quantumUb : edgeQuantum) {
            for (double bpm : {20.0, 999.0}) {
                int64_t due = 0;
                const int64_t now = 60000000;
                const double beat = beatAfterForce(beat0, static_cast<double>(quantumUb) / 1e6, bpm, now, due);
                sane = sane && ltmpPhaseUsable(beat0, quantumUb) && std::isfinite(beat)
                       && std::fabs(beat) < 3.0e10 && due > now - 100 && due < now + 1000000;
            }
        }
    }
    check("every accepted edge value keeps real Link math defined and the next pulse ahead", sane);
}

void statusScenarios()
{
    check("a status request from an ephemeral port is answered", status_request_answerable(54146, 20813));
    check("a status request from the status port itself is not answered",
          !status_request_answerable(20813, 20813));
}
}

int main()
{
    alarm(60);
    announceScenarios();
    ltmpScenarios();
    statusScenarios();
    std::printf("UNTRUSTED DATAGRAM WITNESS: %s\n", failures == 0 ? "PASS" : "FAIL");
    return failures == 0 ? 0 : 1;
}
