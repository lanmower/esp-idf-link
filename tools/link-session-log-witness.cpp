#include "link_platform_shim.hpp"

#include <ableton/link/Beats.hpp>
#include <ableton/link/GhostXForm.hpp>
#include <ableton/link/SessionId.hpp>
#include <ableton/link/Tempo.hpp>
#include <ableton/link/Timeline.hpp>
#include <ableton/util/Injected.hpp>
#include <ableton/util/Log.hpp>
#include <ableton/link/Sessions.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace
{
std::vector<std::string> gSessLines;
std::function<void(ableton::link::GhostXForm)> gPendingMeasurement;
int gJoinCount = 0;

std::string hex8(const std::uint8_t* id)
{
    static const char digits[] = "0123456789abcdef";
    std::string out;
    for (int i = 0; i < 8; ++i)
    {
        out.push_back(digits[id[i] >> 4]);
        out.push_back(digits[id[i] & 0x0F]);
    }
    return out;
}

const char* eventName(unsigned kind)
{
    switch (kind)
    {
    case 1: return "measure start";
    case 2: return "measure complete";
    case 3: return "measure fail";
    case 4: return "measure fail lwip";
    case 5: return "measure fail pingpong";
    default: return "measure fail pools";
    }
}

ableton::link::SessionId makeId(std::uint8_t byte)
{
    ableton::link::NodeIdArray bytes{};
    bytes.fill(byte);
    return ableton::link::SessionId{bytes};
}

struct FakePeerState
{
    ableton::link::NodeId id;
    ableton::link::NodeId ident() const
    {
        return id;
    }
};

struct FakePeers
{
    using Peer = std::pair<FakePeerState, int>;

    std::vector<Peer> sessionPeers(const ableton::link::SessionId& sid) const
    {
        return {Peer{FakePeerState{sid}, 0}};
    }

    void forgetSession(const ableton::link::SessionId&)
    {
    }
};

struct FakeMeasure
{
    template <typename Handler>
    void operator()(FakePeers::Peer, Handler handler)
    {
        gPendingMeasurement = [handler](ableton::link::GhostXForm xform) { handler(xform); };
    }
};

struct FakeJoin
{
    void operator()(const ableton::link::Session&) const
    {
        ++gJoinCount;
    }
};

struct FakeTimer
{
    using ErrorCode = int;

    void expires_from_now(std::chrono::microseconds)
    {
    }

    template <typename Handler>
    void async_wait(Handler)
    {
    }
};

struct FakeIo
{
    using Timer = FakeTimer;

    ableton::util::NullLog log() const
    {
        return {};
    }

    FakeTimer makeTimer() const
    {
        return {};
    }
};

struct FakeClock
{
    std::chrono::microseconds micros() const
    {
        return std::chrono::microseconds{1000000};
    }
};

using TestSessions = ableton::link::Sessions<FakePeers, FakeMeasure, FakeJoin, FakeIo, FakeClock>;
}

extern "C" void wifi_link_sess_note(unsigned kind, const std::uint8_t* sessionId, const std::uint8_t* currentId, long long detail)
{
    const char* event = eventName(kind);
    char line[200];
    if (kind == 2)
    {
        std::snprintf(line, sizeof line, "LINK_SESS %s session=%s current=%s gdiff_us=%lld heap=stub",
            event, hex8(sessionId).c_str(), hex8(currentId).c_str(), detail);
    }
    else
    {
        std::snprintf(line, sizeof line, "LINK_SESS %s session=%s current=%s heap=stub",
            event, hex8(sessionId).c_str(), hex8(currentId).c_str());
    }
    std::printf("%s\n", line);
    gSessLines.push_back(line);
}

int main()
{
    using namespace ableton::link;
    const SessionId selfId = makeId(0xAA);
    const SessionId firstPeer = makeId(0xBB);
    const SessionId secondPeer = makeId(0xCC);
    const Timeline timeline{Tempo{120.0}, Beats{0.0}, std::chrono::microseconds{0}};
    Session init{selfId, timeline,
        SessionMeasurement{GhostXForm{1.0, std::chrono::microseconds{0}}, std::chrono::microseconds{0}}};
    TestSessions sessions{init, ableton::util::Injected<FakePeers>{FakePeers{}}, FakeMeasure{}, FakeJoin{},
        ableton::util::Injected<FakeIo>{FakeIo{}}, FakeClock{}};

    std::printf("LINK_SESS_HOOK=%d\n", LINK_SESS_HOOK);
    sessions.sawSessionTimeline(firstPeer, timeline);
    gPendingMeasurement(GhostXForm{});
    sessions.sawSessionTimeline(secondPeer, timeline);
    gPendingMeasurement(GhostXForm{1.0, std::chrono::microseconds{250000}});

#if LINK_SESS_HOOK
    const std::vector<std::string> expected = {
        "LINK_SESS measure start session=bbbbbbbbbbbbbbbb current=aaaaaaaaaaaaaaaa heap=stub",
        "LINK_SESS measure fail session=bbbbbbbbbbbbbbbb current=aaaaaaaaaaaaaaaa heap=stub",
        "LINK_SESS measure fail lwip session=bbbbbbbbbbbbbbbb current=aaaaaaaaaaaaaaaa heap=stub",
        "LINK_SESS measure fail pingpong session=bbbbbbbbbbbbbbbb current=aaaaaaaaaaaaaaaa heap=stub",
        "LINK_SESS measure fail pools session=bbbbbbbbbbbbbbbb current=aaaaaaaaaaaaaaaa heap=stub",
        "LINK_SESS measure start session=cccccccccccccccc current=aaaaaaaaaaaaaaaa heap=stub",
        "LINK_SESS measure complete session=cccccccccccccccc current=aaaaaaaaaaaaaaaa gdiff_us=250000 heap=stub",
    };
#else
    const std::vector<std::string> expected{};
#endif
    const bool linesOk = gSessLines == expected;
    const bool policyOk = gJoinCount == 0;
    std::printf("session log lines: %zu of %zu expected match: %s\n", gSessLines.size(), expected.size(), linesOk ? "yes" : "no");
    std::printf("join calls: %d (the ID-order rule keeps the current session, unchanged)\n", gJoinCount);
    if (linesOk && policyOk)
    {
        std::printf("LINK SESSION LOG WITNESS: PASS\n");
        return 0;
    }
    std::printf("LINK SESSION LOG WITNESS: FAIL\n");
    return 1;
}
