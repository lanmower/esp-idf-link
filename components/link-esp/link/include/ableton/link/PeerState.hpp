/* Copyright 2016, Ableton AG, Berlin. All rights reserved.
 *
 *  This program is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation, either version 2 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 *  If you would like to incorporate Link into a proprietary software application,
 *  please contact <link-devs@ableton.com>.
 */

#pragma once

#include <ableton/discovery/Payload.hpp>
#include <ableton/link/EndpointV4.hpp>
#include <ableton/link/EndpointV6.hpp>
#include <ableton/link/NodeState.hpp>

#include <optional>

namespace ableton
{
namespace link
{

// A state type for peers. PeerState stores the normal NodeState plus
// additional information (the remote endpoint at which to find its
// ping/pong measurement server).

struct PeerState
{
  static constexpr std::int32_t kMep4Key = 'mep4';
  using MeasurementEndpointV4 = EndpointV4<kMep4Key>;
  static_assert(MeasurementEndpointV4::key == 0x6d657034, "Unexpected byte order");

  static constexpr std::int32_t kMep6Key = 'mep6';
  using MeasurementEndpointV6 = EndpointV6<kMep6Key>;
  static_assert(MeasurementEndpointV6::key == 0x6d657036, "Unexpected byte order");

  static constexpr std::int32_t kAep4Key = 'aep4';
  using AudioEndpointV4 = EndpointV4<kAep4Key>;
  static_assert(AudioEndpointV4::key == 0x61657034, "Unexpected byte order");

  static constexpr std::int32_t kAep6Key = 'aep6';
  using AudioEndpointV6 = EndpointV6<kAep6Key>;
  static_assert(AudioEndpointV6::key == 0x61657036, "Unexpected byte order");

  using IdType = NodeId;

  IdType ident() const { return nodeState.ident(); }

  SessionId sessionId() const { return nodeState.sessionId; }

  Timeline timeline() const { return nodeState.timeline; }

  StartStopState startStopState() const { return nodeState.startStopState; }

  std::optional<ArrangementTimeline> arrangementTimeline() const
  {
    return nodeState.arrangementTimeline;
  }

  friend bool operator==(const PeerState& lhs, const PeerState& rhs)
  {
    return lhs.nodeState == rhs.nodeState
           && lhs.measurementEndpoint == rhs.measurementEndpoint
           && lhs.audioEndpoint == rhs.audioEndpoint;
  }

  // Serializes as upstream's NodeState payload + mep4 + mep6 + aep4 + aep6 would, one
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

  friend PayloadView toPayload(const PeerState& state) { return {state}; }

  template <typename It>
  static PeerState fromPayload(NodeId id, It begin, It end)
  {
    using namespace std;
    auto peerState = PeerState{NodeState::fromPayload(std::move(id), begin, end), {}, {}};

    discovery::parsePayload<MeasurementEndpointV4,
                            MeasurementEndpointV6,
                            AudioEndpointV4,
                            AudioEndpointV6>(
      std::move(begin),
      std::move(end),
      [&peerState](MeasurementEndpointV4 me4)
      { peerState.measurementEndpoint = std::move(me4.ep); },
      [&peerState](MeasurementEndpointV6 me6)
      { peerState.measurementEndpoint = std::move(me6.ep); },
      [&peerState](AudioEndpointV4 ae4)
      {
        peerState.audioEndpoint =
          std::optional<discovery::UdpEndpoint>(std::move(ae4.ep));
      },
      [&peerState](AudioEndpointV6 ae6)
      {
        peerState.audioEndpoint =
          std::optional<discovery::UdpEndpoint>(std::move(ae6.ep));
      });
    return peerState;
  }

  friend bool isPeerStateFromSource(const PeerState& state,
                                    const discovery::UdpEndpoint& from)
  {
    if (!discovery::sameAddressIgnoringScope(
          state.measurementEndpoint.address(), from.address()))
    {
      return false;
    }
    return !state.audioEndpoint
           || discovery::sameAddressIgnoringScope(
             state.audioEndpoint->address(), from.address());
  }

  NodeState nodeState;
  discovery::UdpEndpoint measurementEndpoint;
  std::optional<discovery::UdpEndpoint> audioEndpoint;
};

} // namespace link
} // namespace ableton
