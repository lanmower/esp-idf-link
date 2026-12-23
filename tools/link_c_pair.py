#!/usr/bin/env python3
"""link-c beside official Link on this host (tools/link-c-witness.sh): the library's POSIX driver
(tools/link_c_peer.c) and a desktop build of the vendored official Link (tools/link_host_peer.cpp),
both on the address given, must find each other, agree on the beat phase, and follow a tempo set
on either side.

Usage: link_c_pair.py <link_c_peer> <link_host_peer> <our IPv4 address> <workdir>
"""
import os
import statistics
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from qemu_link_witness import HostPeer, phase_error, wait_host_bpm  # noqa: E402


def main():
    lc_bin, host_bin, ip, workdir = sys.argv[1:5]
    os.makedirs(workdir, exist_ok=True)
    results = []

    def check(label, ok, detail=""):
        results.append(ok)
        print(f"{'PASS' if ok else 'FAIL'} {label}{(': ' + detail) if detail else ''}", flush=True)

    official = HostPeer([host_bin, "4"], workdir, "pair-official.log")
    lc = HostPeer([lc_bin, ip, "4"], workdir, "pair-link-c.log")
    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 30 and not (official.beat()[2] == 1 and lc.beat()[2] == 1):
            time.sleep(0.1)
        joined = official.beat()[2] == 1 and lc.beat()[2] == 1
        check("link-c and official Link find each other", joined, f"after {time.monotonic() - t0:.1f} s")
        if not joined:
            return 1
        time.sleep(2.0)

        def phase_ms(samples=60):
            errors = []
            for _ in range(samples):
                a0, b0, _, bpm = official.beat()
                tf, fb, _, _ = lc.beat()
                a1, b1, _, _ = official.beat()
                frac = 0.0 if a1 == a0 else (tf - a0) / (a1 - a0)
                errors.append(phase_error(fb, b0 + (b1 - b0) * frac) * 60000.0 / bpm)
                time.sleep(0.02)
            errors.sort()
            return statistics.median(errors), errors[len(errors) // 20], errors[-1 - len(errors) // 20]

        med, lo, hi = phase_ms()
        check("beat phase matches official Link", abs(med) <= 0.5 and lo >= -2.0 and hi <= 2.0,
              f"link-c - official: median {med:+.3f} ms, 5-95% {lo:+.3f}..{hi:+.3f} ms")

        official.ask("t 137")
        bpm = wait_host_bpm(lc, 137.0)
        check("official Link commits 137 BPM: link-c follows", abs(bpm - 137.0) < 0.01, f"link-c bpm {bpm:.3f}")
        lc.ask("t 91")
        bpm = wait_host_bpm(official, 91.0)
        check("link-c commits 91 BPM: official Link follows", abs(bpm - 91.0) < 0.01, f"official bpm {bpm:.3f}")
        time.sleep(1.0)
        med, lo, hi = phase_ms(40)
        check("after both tempo changes, phase still matches", abs(med) <= 0.5 and lo >= -2.0 and hi <= 2.0,
              f"median {med:+.3f} ms, 5-95% {lo:+.3f}..{hi:+.3f} ms")
    finally:
        lc.stop()
        official.stop()
    ok = all(results)
    print(f"LINK-C PAIR WITNESS: {'PASS' if ok else 'FAIL'} ({sum(results)}/{len(results)})")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
