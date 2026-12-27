// A desktop Ableton Link peer built from the vendored Link headers (Linux platform), for
// the QEMU mesh witness: the reference implementation the ESP32 nodes must agree with.
//
// Line protocol on stdin, one reply line on stdout per command:
//   b          -> "beat <beat at now, quantum> peers <n> bpm <tempo>"
//   t <bpm>    -> commits that tempo, replies "tempo <bpm>"
//   q          -> exits
// The beat is read straight after the command arrives, so the driver can compare it
// with another peer's beat taken at the same moment.
#include <ableton/Link.hpp>

#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>

int main(int argc, char** argv)
{
  const double quantum = argc > 1 ? std::atof(argv[1]) : 4.0;
  ableton::Link link(120.0);
  link.enable(true);
  std::printf("ready quantum %.1f\n", quantum);
  std::fflush(stdout);
  std::string line;
  while (std::getline(std::cin, line))
  {
    if (line == "b")
    {
      const auto now = link.clock().micros();
      const auto state = link.captureAppSessionState();
      std::printf("beat %.5f peers %zu bpm %.3f\n", state.beatAtTime(now, quantum),
                  link.numPeers(), state.tempo());
    }
    else if (line.rfind("t ", 0) == 0)
    {
      const double bpm = std::atof(line.c_str() + 2);
      auto state = link.captureAppSessionState();
      state.setTempo(bpm, link.clock().micros());
      link.commitAppSessionState(state);
      std::printf("tempo %.3f\n", bpm);
    }
    else if (line == "q")
    {
      break;
    }
    std::fflush(stdout);
  }
  return 0;
}
