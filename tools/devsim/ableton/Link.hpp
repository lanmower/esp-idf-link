#pragma once

#include "link_platform_shim.hpp"

#include <ableton/link/Beats.hpp>
#include <ableton/link/Phase.hpp>
#include <ableton/link/Tempo.hpp>
#include <ableton/link/Timeline.hpp>

#include <chrono>
#include <cstddef>

extern int64_t g_sim_now_us;

namespace ableton {

class Link {
public:
    class SessionState {
    public:
        double tempo() const { return timeline.tempo.bpm(); }
        void setTempo(double bpm, std::chrono::microseconds at) {
            const double clamped = bpm < 20.0 ? 20.0 : (bpm > 999.0 ? 999.0 : bpm);
            const link::Timeline desired{link::Tempo(clamped), timeline.toBeats(at), at};
            timeline.tempo = desired.tempo;
            timeline.timeOrigin = desired.fromBeats(timeline.beatOrigin);
        }
        double beatAtTime(std::chrono::microseconds t, double q) const {
            return link::toPhaseEncodedBeats(timeline, t, link::Beats{q}).floating();
        }
        double phaseAtTime(std::chrono::microseconds t, double q) const {
            return link::phase(link::Beats{beatAtTime(t, q)}, link::Beats{q}).floating();
        }
        std::chrono::microseconds timeAtBeat(double beat, double q) const {
            return link::fromPhaseEncodedBeats(timeline, link::Beats{beat}, link::Beats{q});
        }
        void forceBeatAtTime(double beat, std::chrono::microseconds t, double q) {
            const auto cur = link::Beats{beatAtTime(t, q)};
            const auto closest = link::closestPhaseMatch(cur, link::Beats{beat}, link::Beats{q});
            const link::Beats shift = closest - cur;
            const auto timeDelta = timeline.fromBeats(shift) - timeline.fromBeats(link::Beats{0.});
            timeline.timeOrigin = timeline.timeOrigin - timeDelta;
            timeline.beatOrigin = timeline.beatOrigin + (link::Beats{beat} - closest);
        }
        bool isPlaying() const { return false; }
        link::Timeline timeline{link::Tempo(120.0), link::Beats{0.}, std::chrono::microseconds(0)};
    };

    struct Clock {
        std::chrono::microseconds micros() const { return std::chrono::microseconds(g_sim_now_us); }
    };

    explicit Link(double bpm) { state.setTempo(bpm, std::chrono::microseconds(g_sim_now_us)); }
    Clock clock() const { return {}; }
    std::size_t numPeers() const { return peers; }
    SessionState captureAppSessionState() const { return state; }
    void commitAppSessionState(const SessionState& s) { state = s; }

    SessionState state;
    std::size_t peers = 0;
};

}
