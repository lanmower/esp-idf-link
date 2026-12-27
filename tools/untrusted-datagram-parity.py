#!/usr/bin/env python3
import os
import sys

root = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")


def read(path):
    full = os.path.join(root, path)
    return open(full, encoding="utf-8", errors="replace").read() if os.path.exists(full) else ""


link = read("main/link_sync.cpp")
wifi = read("main/wifi_config.cpp")

failures = []
if "if (ltmpPhaseUsable(beat0us, quantumUb)) {" not in link:
    failures.append("tempo listener accepts a phase outside the Link integer range")
if "status_request_answerable(ntohs(src.sin_port), LINK_STATUS_PORT)" not in link:
    failures.append("status responder answers datagrams from its own port")
if wifi.count("link_announce_each_entry(") != 2:
    failures.append("wifi_config.cpp does not walk both announce paths through link_announce_each_entry")
if "off + 8 + esize" in wifi:
    failures.append("wifi_config.cpp still adds a wire-supplied size to an offset")

for failure in failures:
    print("PARITY FAIL: " + failure)
if failures:
    sys.exit(1)
print("untrusted datagram parity: PASS")
