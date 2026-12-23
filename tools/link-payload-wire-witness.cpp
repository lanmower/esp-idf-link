// Serializes PeerState announcements with the vendored Link and prints the bytes, so
// tools/link-payload-wire-witness.sh can compare them with the bytes upstream Link-5.0b4
// produces for the same states (the vendored toPayload(PeerState) is a patched view, see
// tools/link-transpose.py). Tempo 120 BPM keeps the truncation patch out of the bytes.
#include <ableton/link/PeerState.hpp>
#include <ableton/discovery/IpInterface.hpp>
#include <cstdio>
#include <vector>
#include <iterator>
using namespace ableton;
using namespace ableton::link;
static void dump(const char* tag, const PeerState& ps) {
  auto p = toPayload(ps);
  std::vector<unsigned char> buf(sizeInByteStream(p));
  auto end = toNetworkByteStream(p, buf.begin());
  std::printf("%s n=%zu used=%zu ", tag, buf.size(), (size_t)(end - buf.begin()));
  for (auto b : buf) std::printf("%02x", b);
  std::printf("\n");
}
int main() {
  NodeState ns{};
  for (std::size_t i = 0; i < ns.nodeId.size(); ++i) ns.nodeId[i] = static_cast<std::uint8_t>(0x41 + i);
  ns.sessionId = ns.nodeId;
  ns.timeline = Timeline{Tempo{120.0}, Beats{12.5}, std::chrono::microseconds{987654321}};
  ns.startStopState = StartStopState{true, Beats{4.0}, std::chrono::microseconds{12345}};
  PeerState a{ns, discovery::UdpEndpoint{discovery::IpAddressV4{0x0A000002u}, 54146}, std::nullopt};
  dump("v4-noaudio", a);
  PeerState b{ns, discovery::UdpEndpoint{discovery::IpAddressV4{0xC0A80401u}, 1234},
              discovery::UdpEndpoint{discovery::IpAddressV4{0xC0A80402u}, 999}};
  dump("v4-audio", b);
  auto v6 = discovery::IpAddressV6::loopback();
  PeerState c{ns, discovery::UdpEndpoint{v6, 7}, discovery::UdpEndpoint{v6, 8}};
  dump("v6", c);
  auto m = discovery::multicastEndpointV4();
  std::printf("mcast %s:%u\n", m.address().to_string().c_str(), m.port());
}
