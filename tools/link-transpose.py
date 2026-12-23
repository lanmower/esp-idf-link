#!/usr/bin/env python3
"""Rebuild components/link-esp/link from an upstream Link checkout and re-apply the ESP patches.

Usage: tools/link-transpose.py <upstream-link-tree> <repo-root>

upstream-link-tree: e.g. `git -C link archive Link-5.0b4 | tar -x -C /tmp/up`.
The ESP-owned files (OWNED) are read from the current vendored tree, so edit them there.
Each patch is an exact-text replacement that must match once, so an upstream bump that
moves the patched code fails here instead of silently dropping a patch.
"""
import os
import shutil
import sys

up, root = sys.argv[1], sys.argv[2]
dst = os.path.join(root, "components/link-esp/link")

KEEP = ["include", "cmake_include", "AbletonLinkConfig.cmake", "LICENSE.md",
        "GNU-GPL-v2.0.md", "README.md"]
DROP_IN_INCLUDE = ["ableton/test", "ableton/discovery/test", "ableton/link/test",
                   "ableton/util/test", "ableton/link_audio/test"]

# ESP-owned files live only in the vendored tree; carry them across the rebuild.
OWNED = ["platforms/esp32/Hooks.hpp", "platforms/esp32/Context.hpp",
         "platforms/esp32/LockFreeCallbackDispatcher.hpp"]
owned = {}
for rel in OWNED:
    cur = os.path.join(dst, "include/ableton", rel)
    alt = os.path.join(os.path.dirname(os.path.abspath(__file__)), os.path.basename(rel))
    owned[rel] = open(cur if os.path.exists(cur) else alt, encoding="utf-8").read()

shutil.rmtree(dst, ignore_errors=True)
os.makedirs(dst)
for name in KEEP:
    s = os.path.join(up, name)
    d = os.path.join(dst, name)
    if os.path.isdir(s):
        shutil.copytree(s, d)
    else:
        shutil.copy2(s, d)
for rel in DROP_IN_INCLUDE:
    shutil.rmtree(os.path.join(dst, "include", rel), ignore_errors=True)

INC = os.path.join(dst, "include/ableton")
applied = []


def patch(rel, old, new, count=1):
    path = os.path.join(INC, rel)
    text = open(path, encoding="utf-8").read()
    n = text.count(old)
    if n != count:
        raise SystemExit(f"PATCH FAIL {rel}: expected {count} match(es), found {n}:\n{old}")
    text = text.replace(old, new)
    open(path, "w", encoding="utf-8").write(text)
    applied.append(rel)


def write(rel, content):
    path = os.path.join(INC, rel)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    open(path, "w", encoding="utf-8").write(content)
    applied.append(rel + " (rewritten)")


HOOKS_INCLUDE = "#include <ableton/platforms/esp32/Hooks.hpp>\n"

# --- Hooks.hpp: the single seam between Link and the application ---------------------
write("platforms/esp32/Hooks.hpp", owned["platforms/esp32/Hooks.hpp"])

# --- Beats / Tempo: int64 truncation (kept; host witnesses mirror it) ------------------
patch("link/Beats.hpp", "    : mValue(std::llround(beats * 1e6))",
      "    : mValue(static_cast<std::int64_t>(beats * 1e6))")
patch("link/Tempo.hpp",
      "    return std::chrono::microseconds{std::llround(60. * 1e6 / bpm())};",
      "    return std::chrono::microseconds{static_cast<std::int64_t>(60. * 1e6 / bpm())};")
patch("link/Tempo.hpp",
      "      std::llround(beats.floating() * static_cast<double>(microsPerBeat().count()))};",
      "      static_cast<std::int64_t>(beats.floating() * static_cast<double>(microsPerBeat().count()))};")

# --- Steady clock for every Link timer (immune to wall-clock steps) --------------------
patch("platforms/asio/AsioWrapper.hpp", "#include <asio/system_timer.hpp>\n",
      "#include <asio/steady_timer.hpp>\n")
patch("platforms/asio/AsioTimer.hpp",
      "  using TimePoint = std::chrono::system_clock::time_point;",
      "  using TimePoint = std::chrono::steady_clock::time_point;")
patch("platforms/asio/AsioTimer.hpp", "  using SystemTimer = ::asio::system_timer;",
      "  using SystemTimer = ::asio::steady_timer;")
patch("platforms/asio/AsioTimer.hpp",
      "  void expires_at(std::chrono::system_clock::time_point tp)",
      "  void expires_at(TimePoint tp)")
patch("platforms/asio/AsioTimer.hpp",
      "  TimePoint now() const { return std::chrono::system_clock::now(); }",
      "  TimePoint now() const { return std::chrono::steady_clock::now(); }")
patch("discovery/PeerGateway.hpp",
      "  using PeerTimeout = std::pair<std::chrono::system_clock::time_point, NodeId>;",
      "  using PeerTimeout = std::pair<typename Timer::TimePoint, NodeId>;")

# --- Socket: bounded send retry, SoftAP relay hook, RX tally ---------------------------
patch("platforms/asio/Socket.hpp", "#include <ableton/discovery/AsioTypes.hpp>\n",
      "#include <ableton/discovery/AsioTypes.hpp>\n" + HOOKS_INCLUDE)
patch("platforms/asio/Socket.hpp",
      """    assert(numBytes <= MaxPacketSize);
    return mpImpl->mSocket.send_to(::asio::buffer(pData, numBytes), to);
  }""",
      """    assert(numBytes <= MaxPacketSize);
#if LINK_ESP_DIAG || LINK_ESP_SEND_HOOK
    const unsigned dstip = LINK_ESP_V4(to.address());
    LINK_ESP_DIAG_CALL(wifi_link_send_dst(dstip, to.port()));
#endif

    // lwIP returns ENOMEM transiently when its pbuf pool or the Wi-Fi TX queue is full;
    // a short bounded retry turns most of those into a delivered datagram instead of a
    // lost announcement or ping.
    std::size_t sent = 0;
    for (unsigned attempt = 0;; ++attempt)
    {
      ::asio::error_code ec;
      // asio: flags come AFTER the endpoint (opposite of Boost.Asio).
      sent = mpImpl->mSocket.send_to(::asio::buffer(pData, numBytes), to, 0, ec);
      if (!ec)
      {
        LINK_ESP_DIAG_CALL(wifi_link_send_note(attempt == 0 ? 0u : 1u, 0u));
        break;
      }
      LINK_ESP_DIAG_CALL(wifi_link_send_note(2u, static_cast<unsigned>(ec.value())));
      if (attempt + 1 >= LINK_ESP_SEND_ATTEMPTS)
      {
        LINK_ESP_DIAG_CALL(wifi_link_send_note(3u, static_cast<unsigned>(ec.value())));
        throw std::runtime_error{"send_to: " + ec.message()};
      }
      link_esp_send_backoff();
    }

    LINK_ESP_SEND_HOOK_CALL(
      wifi_link_multicast_forward(pData, static_cast<unsigned>(numBytes), to.port(), dstip));
    return sent;
  }""")
patch("platforms/asio/Socket.hpp",
      """        const auto bufBegin = begin(mReceiveBuffer);
        mHandler(""",
      """        const auto bufBegin = begin(mReceiveBuffer);
        LINK_ESP_DIAG_CALL(wifi_link_rx_datagram(LINK_ESP_V4(mSenderEndpoint.address()),
          mSenderEndpoint.port(), static_cast<unsigned>(numBytes), mReceiveBuffer.data()));
        mHandler(""")
patch("platforms/asio/Socket.hpp", "#include <memory>\n",
      "#include <memory>\n#include <stdexcept>\n#include <string>\n")

# --- UdpMessenger: discovery RX tallies ------------------------------------------------
patch("discovery/UdpMessenger.hpp", "#include <ableton/discovery/AsioTypes.hpp>\n",
      "#include <ableton/discovery/AsioTypes.hpp>\n" + HOOKS_INCLUDE)
patch("discovery/UdpMessenger.hpp",
      """      const auto& header = result.first;
      // Ignore messages from self and other groups
      if (header.ident != mState.ident() && header.groupId == 0)
      {
        debug(mIo->log()) << "Received message type "
                          << static_cast<int>(header.messageType) << " from peer "
                          << header.ident;

        switch (header.messageType)
        {
        case v1::kAlive:
          sendResponse(from);""",
      """      const auto& header = result.first;
      const unsigned srcip = LINK_ESP_V4(from.address());
      const unsigned srcport = from.port();
      (void)srcip;
      (void)srcport;
      // Ignore messages from self and other groups
      if (header.ident != mState.ident() && header.groupId == 0)
      {
        debug(mIo->log()) << "Received message type "
                          << static_cast<int>(header.messageType) << " from peer "
                          << header.ident;

        switch (header.messageType)
        {
        case v1::kAlive:
          LINK_ESP_DIAG_CALL(wifi_link_rx_note(1, srcip, srcport));
          sendResponse(from);""")
patch("discovery/UdpMessenger.hpp",
      """        case v1::kResponse:
          receivePeerState(""",
      """        case v1::kResponse:
          LINK_ESP_DIAG_CALL(wifi_link_rx_note(2, srcip, srcport));
          receivePeerState(""")
patch("discovery/UdpMessenger.hpp",
      """        case v1::kByeBye:
          receiveByeBye(std::move(result.first.ident));
          break;
        default:
          info(mIo->log())""",
      """        case v1::kByeBye:
          LINK_ESP_DIAG_CALL(wifi_link_rx_note(3, srcip, srcport));
          receiveByeBye(std::move(result.first.ident));
          break;
        default:
          LINK_ESP_DIAG_CALL(wifi_link_rx_note(4, srcip, srcport));
          info(mIo->log())""")
patch("discovery/UdpMessenger.hpp",
      """          info(mIo->log()) << "Unknown message received of type: " << header.messageType;
        }
      }
      listen(tag);""",
      """          info(mIo->log()) << "Unknown message received of type: " << header.messageType;
        }
      }
      else
      {
        LINK_ESP_DIAG_CALL(
          wifi_link_rx_note(header.ident == mState.ident() ? 5 : 6, srcip, srcport));
      }
      listen(tag);""")
patch("discovery/UdpMessenger.hpp",
      """          return;
        }

        // Handlers must only be called once
        auto handler = std::move(mPeerStateHandler);""",
      """          LINK_ESP_DIAG_CALL(wifi_link_rx_fail("peer state endpoint is not the sender"));
          return;
        }
        LINK_ESP_DIAG_CALL(wifi_link_rx_note(7, 0, 0));

        // Handlers must only be called once
        auto handler = std::move(mPeerStateHandler);""")
patch("discovery/UdpMessenger.hpp",
      """      catch (const std::runtime_error& err)
      {
        info(mIo->log()) << "Ignoring peer state message: " << err.what();""",
      """      catch (const std::runtime_error& err)
      {
        LINK_ESP_DIAG_CALL(wifi_link_rx_fail(err.what()));
        info(mIo->log()) << "Ignoring peer state message: " << err.what();""")

# --- PeerGateways: count and surface gateway init failures -----------------------------
patch("discovery/PeerGateways.hpp", "#include <ableton/discovery/InterfaceScanner.hpp>\n",
      "#include <ableton/discovery/InterfaceScanner.hpp>\n" + HOOKS_INCLUDE)
patch("discovery/PeerGateways.hpp",
      """          info(mIo.log()) << "initializing peer gateway on interface " << addr;
          mGateways.emplace(addr, (*mFactory)(mState, util::injectRef(mIo), addr));
        }
        catch (const runtime_error& e)
        {
          warning(mIo.log()) << "failed to init gateway on interface " << addr
                             << " reason: " << e.what();
        }""",
      """          info(mIo.log()) << "initializing peer gateway on interface " << addr;
          LINK_ESP_DIAG_CALL(::g_link_gw_init_attempts = ::g_link_gw_init_attempts + 1);
          mGateways.emplace(addr, (*mFactory)(mState, util::injectRef(mIo), addr));
          LINK_ESP_DIAG_CALL(::g_link_gw_init_ok = ::g_link_gw_init_ok + 1);
        }
        catch (const std::exception& e)
        {
          // Upstream catches runtime_error only and logs to the (null) Link log, which
          // hides why a gateway never came up; any exception escaping here would also
          // unwind the Link task.
          LINK_ESP_DIAG_CALL(::g_link_gw_init_fail = ::g_link_gw_init_fail + 1);
          link_esp_log_gateway_failure(addr.to_string().c_str(), e.what());
          warning(mIo.log()) << "failed to init gateway on interface " << addr
                             << " reason: " << e.what();
        }""")

# --- Measurement: lossy-Wi-Fi tolerant ping schedule + tallies -------------------------
patch("link/Measurement.hpp", "#include <ableton/discovery/Payload.hpp>\n",
      "#include <ableton/discovery/Payload.hpp>\n" + HOOKS_INCLUDE)
patch("link/Measurement.hpp",
      "  static const std::size_t kNumberMeasurements = 5;",
      "  // Upstream: 5 retries at 50 ms (250 ms of silence fails a session join). Over a\n"
      "  // busy 2.4 GHz SoftAP a pong burst is routinely late by more than that, so the\n"
      "  // ESP build tolerates LINK_ESP_MEASUREMENT_RETRIES x LINK_ESP_MEASUREMENT_RETRY_MS.\n"
      "  static const std::size_t kNumberMeasurements = LINK_ESP_MEASUREMENT_RETRIES;")
patch("link/Measurement.hpp",
      """      const auto ht = HostTime{mClock.micros()};
      sendPing(mEndpoint, discovery::makePayload(ht));
      resetTimer();
    }""",
      """      mData.reserve(kNumberDataPoints + 2);
      LINK_ESP_DIAG_CALL(wifi_link_msr_start(LINK_ESP_V4(mEndpoint.address()), mEndpoint.port()));
      const auto ht = HostTime{mClock.micros()};
      sendPing(mEndpoint, discovery::makePayload(ht));
      resetTimer();
    }""")
patch("link/Measurement.hpp",
      "      mTimer.expires_from_now(std::chrono::milliseconds(50));",
      "      mTimer.expires_from_now(std::chrono::milliseconds(LINK_ESP_MEASUREMENT_RETRY_MS));")
patch("link/Measurement.hpp",
      """      const auto payloadBegin = result.second;

      if (header.messageType == v1::kPong)
      {""",
      """      const auto payloadBegin = result.second;

      LINK_ESP_DIAG_CALL(wifi_link_msr_rx(
        header.messageType, static_cast<unsigned>(std::distance(messageBegin, messageEnd))));
#if LINK_SESS_HOOK && !LINK_SESS_NO_MSRPORT
      wifi_link_msr_rx_port(mSocket.endpoint().port());
#endif

      if (header.messageType == v1::kPong)
      {""")
patch("link/Measurement.hpp",
      """          warning(mLog) << "Failed parsing payload, caught exception: " << err.what();
          return;""",
      """          warning(mLog) << "Failed parsing payload, caught exception: " << err.what();
          LINK_ESP_DIAG_CALL(wifi_link_msr_note(3));
          return;""")
patch("link/Measurement.hpp",
      """        if (mSessionId == sessionId)
        {
          const auto hostTime = mClock.micros();
""",
      """        if (mSessionId == sessionId)
        {
          LINK_ESP_DIAG_CALL(wifi_link_msr_note(1));
          const auto hostTime = mClock.micros();
#if LINK_ESP_DIAG
          const auto rttUs = (hostTime - mLastPingSent).count();
          wifi_link_msr_rtt(rttUs <= 0 ? 0u
                            : (rttUs > 0xffffffffLL ? 0xffffffffu
                                                    : static_cast<unsigned>(rttUs)));
#endif
""")
patch("link/Measurement.hpp",
      """            if (prevGHostTime != Micros{0})
            {
              mData.push_back(""",
      """            if (prevGHostTime != Micros{0})
            {
              LINK_ESP_DIAG_CALL(wifi_link_msr_note(7));
              mData.push_back(""")
patch("link/Measurement.hpp",
      """        else
        {
          fail();
        }
      }
      else
      {
        debug(mLog) << "Received invalid message from " << from;""",
      """        else
        {
          LINK_ESP_DIAG_CALL(wifi_link_msr_note(2));
          fail();
        }
      }
      else
      {
        debug(mLog) << "Received invalid message from " << from;""")
patch("link/Measurement.hpp",
      """      try
      {
        mSocket.send(buffer.data(), numBytes, to);
      }
      catch (const std::runtime_error& err)
      {
        info(mLog) << "Failed to send Ping to " << to.address().to_string() << ": "
                   << err.what();
      }""",
      """#if LINK_ESP_DIAG
      mLastPingSent = mClock.micros();
      wifi_link_msr_ping(static_cast<unsigned>(numBytes));
#endif
      try
      {
        mSocket.send(buffer.data(), numBytes, to);
      }
      catch (const std::runtime_error& err)
      {
        LINK_ESP_DIAG_CALL(wifi_link_msr_note(6));
        info(mLog) << "Failed to send Ping to " << to.address().to_string() << ": "
                   << err.what();
      }""")
patch("link/Measurement.hpp",
      """      mTimer.cancel();
      mSuccess = true;
      debug(mLog) << "Measuring " << mEndpoint << " done.";""",
      """      mTimer.cancel();
      mSuccess = true;
      LINK_ESP_DIAG_CALL(wifi_link_msr_note(4));
      debug(mLog) << "Measuring " << mEndpoint << " done.";""")
patch("link/Measurement.hpp",
      """    void fail()
    {
      debug(mLog) << "Measuring " << mEndpoint << " failed.";""",
      """    void fail()
    {
      // Stop retrying now: upstream leaves the retry timer armed after a session
      // mismatch, so the instance keeps pinging until the callback destroys it.
      mTimer.cancel();
      LINK_ESP_DIAG_CALL(wifi_link_msr_fail_pts(static_cast<unsigned>(mData.size())));
      LINK_ESP_DIAG_CALL(wifi_link_msr_note(5));
      debug(mLog) << "Measuring " << mEndpoint << " failed.";""")
patch("link/Measurement.hpp",
      """    std::size_t mMeasurementsStarted;
    Log mLog;""",
      """    std::size_t mMeasurementsStarted;
#if LINK_ESP_DIAG
    Micros mLastPingSent{0};
#endif
    Log mLog;""")

# --- Peers: count (never drop) measurement endpoints off the gateway's /24 -------------
patch("link/Peers.hpp", "#include <ableton/util/Injected.hpp>\n",
      "#include <ableton/util/Injected.hpp>\n" + HOOKS_INCLUDE)
patch("link/Peers.hpp",
      """    void sawPeerOnGateway(PeerState peerState, discovery::IpAddress gatewayAddr)
    {
      using namespace std;
""",
      """    void sawPeerOnGateway(PeerState peerState, discovery::IpAddress gatewayAddr)
    {
      using namespace std;

#if LINK_ESP_DIAG
      {
        const auto& mep = peerState.measurementEndpoint;
        if (mep.address().is_v4() && gatewayAddr.is_v4()
            && (mep.address().to_v4().to_uint() & 0xffffff00u)
                 != (gatewayAddr.to_v4().to_uint() & 0xffffff00u))
        {
          wifi_link_peer_mep_offlink(mep.address().to_v4().to_uint(), mep.port());
        }
      }
#endif
""")

# --- PingResponder: ping/pong tallies --------------------------------------------------
patch("link/PingResponder.hpp", "#include <ableton/link/GhostXForm.hpp>\n",
      "#include <ableton/link/GhostXForm.hpp>\n" + HOOKS_INCLUDE)
patch("link/PingResponder.hpp",
      """      const auto payloadBegin = result.second;

      // Check Payload size""",
      """      const auto payloadBegin = result.second;

      LINK_ESP_DIAG_CALL(wifi_link_ping_rx(LINK_ESP_V4(from.address()), from.port(),
        header.messageType, static_cast<unsigned>(std::distance(begin, end))));

      // Check Payload size""")
patch("link/PingResponder.hpp",
      """          reply(std::move(payloadBegin), std::move(end), from);
        }
        catch (const std::runtime_error& err)
        {
          info(mLog)""",
      """          reply(std::move(payloadBegin), std::move(end), from);
          LINK_ESP_DIAG_CALL(wifi_link_pong_tx(1, LINK_ESP_V4(from.address()), from.port()));
        }
        catch (const std::runtime_error& err)
        {
          LINK_ESP_DIAG_CALL(wifi_link_pong_tx(0, LINK_ESP_V4(from.address()), from.port()));
          LINK_ESP_DIAG_CALL(wifi_link_pong_fail(err.what()));
          info(mLog)""")

# --- Sessions: LINK_SESS admission log (experiment builds only) ------------------------
patch("link/Sessions.hpp", "#include <ableton/link/Timeline.hpp>\n",
      "#include <ableton/link/Timeline.hpp>\n" + HOOKS_INCLUDE)
patch("link/Sessions.hpp",
      """      session.measurement.timestamp = {};
      mMeasure(""",
      """      session.measurement.timestamp = {};
      LINK_SESS_NOTE(1, session.sessionId.data(), mCurrent.sessionId.data(), 0);
      mMeasure(""")
patch("link/Sessions.hpp",
      """    if (mCurrent.sessionId == id)
    {
      mCurrent.measurement = std::move(measurement);""",
      """    if (mCurrent.sessionId == id)
    {
      LINK_SESS_NOTE(2, id.data(), mCurrent.sessionId.data(), 0);
      mCurrent.measurement = std::move(measurement);""")
patch("link/Sessions.hpp",
      """        const auto ghostDiff = newGhost - curGhost;
""",
      """        const auto ghostDiff = newGhost - curGhost;
        LINK_SESS_NOTE(
          2, id.data(), mCurrent.sessionId.data(), static_cast<long long>(ghostDiff.count()));
""")
patch("link/Sessions.hpp",
      """    debug(mIo->log()) << "Session " << id << " measurement failed.";
""",
      """    debug(mIo->log()) << "Session " << id << " measurement failed.";
    // Kinds 3-6 are four separate log blocks in the application (fail, lwIP pools,
    // ping/pong tallies, pool dump), not duplicates.
    LINK_SESS_NOTE(3, id.data(), mCurrent.sessionId.data(), 0);
    LINK_SESS_NOTE(4, id.data(), mCurrent.sessionId.data(), 0);
    LINK_SESS_NOTE(5, id.data(), mCurrent.sessionId.data(), 0);
    LINK_SESS_NOTE(6, id.data(), mCurrent.sessionId.data(), 0);
""")

# --- Link task stack: PeerState payload --------------------------------------------------
# Upstream builds the announcement payload as a nested Payload<...> by value, through an
# operator+ chain that copies every partial payload: the -fstack-usage frame of
# toPayload(PeerState) was 3200 B on xtensa (2736 B with one makePayload), the largest on
# the Link task. Its one consumer (sendUdpMessage -> encodeMessage) needs only
# sizeInByteStream and toNetworkByteStream, so toPayload returns a view over the PeerState
# that serializes the same eight entries, in the same order, through the same PayloadEntry
# rules (a zero-size entry is counted in sizeInByteStream and skipped on the wire), one
# entry at a time. tools/link-payload-wire-witness.sh holds the upstream bytes. The "::" /
# "0.0.0.0" placeholders are the default v6/v4 addresses, without a string parse per
# announcement.
patch("link/PeerState.hpp",
      """  friend auto toPayload(const PeerState& state)
    -> decltype(std::declval<NodeState::Payload>()
                + discovery::makePayload(MeasurementEndpointV4{{}})
                + discovery::makePayload(MeasurementEndpointV6{{}})
                + discovery::makePayload(AudioEndpointV4{{}})
                + discovery::makePayload(AudioEndpointV6{{}}))
  {
    // This implements a switch if either an IPv4 or IPv6 endpoint is serialized.
    // MeasurementEndpoints that contain an endpoint that does not match the IP protocol
    // version return a sizeInByteStream() of zero and won't be serialized.
    return toPayload(state.nodeState)
           + discovery::makePayload(MeasurementEndpointV4{state.measurementEndpoint})
           + discovery::makePayload(MeasurementEndpointV6{state.measurementEndpoint})
           + discovery::makePayload(AudioEndpointV4{
             state.audioEndpoint
               ? *state.audioEndpoint
               : discovery::UdpEndpoint{discovery::makeAddress("::"), {}}})
           + discovery::makePayload(AudioEndpointV6{
             state.audioEndpoint
               ? *state.audioEndpoint
               : discovery::UdpEndpoint{discovery::makeAddress("0.0.0.0"), {}}

           });
  }""",
      """  // Serializes as upstream's NodeState payload + mep4 + mep6 + aep4 + aep6 would, one
  // entry at a time. An endpoint whose IP version does not match its entry has
  // sizeInByteStream() zero and is not written, which switches between v4 and v6.
  struct PayloadView
  {
    const PeerState& state;

    template <typename Fn>
    void forEachEntry(Fn&& fn) const
    {
      using discovery::PayloadEntry;
      const NodeState& node = state.nodeState;
      const discovery::UdpEndpoint audio4 =
        state.audioEndpoint ? *state.audioEndpoint
                            : discovery::UdpEndpoint{discovery::IpAddressV6{}, 0};
      const discovery::UdpEndpoint audio6 =
        state.audioEndpoint ? *state.audioEndpoint
                            : discovery::UdpEndpoint{discovery::IpAddressV4{}, 0};
      fn(PayloadEntry<Timeline>{node.timeline});
      fn(PayloadEntry<SessionMembership>{SessionMembership{node.sessionId}});
      fn(PayloadEntry<StartStopState>{node.startStopState});
      fn(PayloadEntry<NodeState::OptionalArrangementTimelineEntry>{
        NodeState::OptionalArrangementTimelineEntry{node.arrangementTimeline}});
      fn(PayloadEntry<MeasurementEndpointV4>{
        MeasurementEndpointV4{state.measurementEndpoint}});
      fn(PayloadEntry<MeasurementEndpointV6>{
        MeasurementEndpointV6{state.measurementEndpoint}});
      fn(PayloadEntry<AudioEndpointV4>{AudioEndpointV4{audio4}});
      fn(PayloadEntry<AudioEndpointV6>{AudioEndpointV6{audio6}});
    }

    friend std::size_t sizeInByteStream(const PayloadView& view)
    {
      std::size_t size = 0;
      view.forEachEntry([&](const auto& entry) { size += sizeInByteStream(entry); });
      return size;
    }

    template <typename It>
    friend It toNetworkByteStream(const PayloadView& view, It out)
    {
      view.forEachEntry(
        [&](const auto& entry) { out = toNetworkByteStream(entry, std::move(out)); });
      return out;
    }
  };

  friend PayloadView toPayload(const PeerState& state) { return {state}; }""")
# 224.76.78.75 as a constant: multicastEndpointV4() runs on every announcement and parsed
# the dotted string each time.
patch("discovery/IpInterface.hpp",
      """  return {makeAddress("224.76.78.75"), 20808};""",
      """  return {IpAddressV4{0xE04C4E4Bu}, 20808}; // 224.76.78.75""")

# --- ESP32 platform layer --------------------------------------------------------------
patch("platforms/esp32/ScanIpIfAddrs.hpp",
      """          if (esp_netif_is_netif_up(esp_netif))
          {
            esp_netif_ip_info_t ip_info;
            esp_netif_get_ip_info(esp_netif, &ip_info);
            out.emplace_back(::asio::ip::address_v4(ntohl(ip_info.ip.addr)));
          }""",
      """          if (esp_netif_is_netif_up(esp_netif))
          {
            esp_netif_ip_info_t ip_info;
            esp_netif_get_ip_info(esp_netif, &ip_info);
            // An up netif without an address (STA before DHCP, AP being torn down)
            // cannot bind; a gateway on 0.0.0.0 only fails and is retried every scan.
            if (ip_info.ip.addr != 0)
            {
              out.emplace_back(::asio::ip::address_v4(ntohl(ip_info.ip.addr)));
              LINK_ESP_DIAG_CALL(::g_link_scan_last_ip = ip_info.ip.addr);
            }
          }""")
patch("platforms/esp32/ScanIpIfAddrs.hpp",
      """      &addrs);
    return addrs;""",
      """      &addrs);
    LINK_ESP_DIAG_CALL(::g_link_scan_calls = ::g_link_scan_calls + 1);
    LINK_ESP_DIAG_CALL(::g_link_scan_last_count = static_cast<std::uint32_t>(addrs.size()));
    return addrs;""")
patch("platforms/esp32/ScanIpIfAddrs.hpp", "#include <esp_netif.h>\n",
      "#include <esp_netif.h>\n" + HOOKS_INCLUDE)

for rel in OWNED[1:]:
    write(rel, owned[rel])

print("\n".join(sorted(set(applied))))
print(f"PATCHES APPLIED: {len(applied)}")
