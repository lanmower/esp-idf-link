#!/usr/bin/env python3
import argparse
import json
import selectors
import socket
import sys
import threading
import time

P6_MIN_REPLY_FRACTION = 0.9
P6_MAX_MISS_FRACTION = 0.1
P0_MIN_PEER_RETENTION = 0.95
P0_MAX_BPM_SPREAD = 0.05
P0_MAX_PHASE_ERR_BEATS = 0.03
P0_MAX_EFF_SPEED_SPREAD = 0.005
P0_MIN_WINDOW_SECONDS = 1800.0


def open_probe(address, message):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setblocking(False)
    sock.connect(address)
    sock.send(message)
    return sock


def sample(address, rate, timeout, seconds, message=b"status", on_sample=None):
    period = 1.0 / rate
    expected = max(1, int(round(seconds * rate)))
    selector = selectors.DefaultSelector()
    pending = {}
    results = []
    start = time.monotonic()
    sent = 0

    def finish(sock, payload):
        index, sent_at = pending.pop(sock)
        selector.unregister(sock)
        sock.close()
        entry = {"index": index, "t": sent_at - start, "rtt": None, "reply": None}
        if payload is not None:
            try:
                entry["reply"] = json.loads(payload.decode("utf-8", "replace"))
                entry["rtt"] = time.monotonic() - sent_at
            except ValueError:
                entry["reply"] = None
        results.append(entry)
        if on_sample:
            on_sample(entry)

    while sent < expected or pending:
        now = time.monotonic()
        while sent < expected and now >= start + sent * period:
            try:
                sock = open_probe(address, message)
            except OSError:
                results.append({"index": sent, "t": now - start, "rtt": None, "reply": None})
            else:
                pending[sock] = (sent, time.monotonic())
                selector.register(sock, selectors.EVENT_READ)
            sent += 1
        deadlines = [sent_at + timeout for _, sent_at in pending.values()]
        if sent < expected:
            deadlines.append(start + sent * period)
        wait = max(0.0, min(deadlines) - time.monotonic()) if deadlines else 0.0
        if pending:
            ready = selector.select(wait)
        else:
            time.sleep(wait)
            ready = []
        for key, _ in ready:
            sock = key.fileobj
            try:
                payload = sock.recv(65535)
            except OSError:
                payload = None
            finish(sock, payload)
        now = time.monotonic()
        for sock in [s for s, (_, sent_at) in pending.items() if now - sent_at >= timeout]:
            finish(sock, None)
    selector.close()
    results.sort(key=lambda entry: entry["index"])
    return expected, results


def spread(values):
    return max(values) - min(values) if values else 0.0


def percentile(values, fraction):
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(fraction * len(ordered)))]


def judge(expected, results, seconds):
    replies = [r for r in results if r["reply"] is not None]
    rtts = [r["rtt"] for r in replies]
    misses = expected - len(replies)
    miss_fraction = misses / expected
    links = []
    for r in replies:
        link = r["reply"].get("link") if isinstance(r["reply"], dict) else None
        if isinstance(link, dict):
            links.append((link, r["reply"]))
    first_peer = next((i for i, (link, _) in enumerate(links) if link.get("peers", 0) >= 1), None)
    after = links[first_peer:] if first_peer is not None else []
    peered = [(link, reply) for link, reply in after if link.get("peers", 0) >= 1]
    drops = sum(
        1 for i in range(1, len(after))
        if after[i - 1][0].get("peers", 0) >= 1 and after[i][0].get("peers", 0) == 0
    )
    retention = len(peered) / len(after) if after else 0.0
    bpm_spread = spread([float(link.get("bpm", 0)) for link, _ in peered])
    phase_max = max([abs(float(link.get("phase_err_beats", 0))) for link, _ in peered] or [0.0])
    eff_spread = spread([float(reply.get("eff_speed", 0)) for _, reply in peered])
    p6 = [
        ("P6 replies", len(replies) >= P6_MIN_REPLY_FRACTION * expected,
         "%d of %d expected" % (len(replies), expected)),
        ("P6 misses", miss_fraction <= P6_MAX_MISS_FRACTION,
         "%d (%.1f%%)" % (misses, 100.0 * miss_fraction)),
    ]
    p0 = [
        ("P0 peer retention", retention >= P0_MIN_PEER_RETENTION, "%.1f%%" % (100.0 * retention)),
        ("P0 zero drops", bool(after) and drops == 0, "%d" % drops),
        ("P0 bpm spread", bool(peered) and bpm_spread <= P0_MAX_BPM_SPREAD, "%.3f" % bpm_spread),
        ("P0 max phase error", bool(peered) and phase_max <= P0_MAX_PHASE_ERR_BEATS, "%.4f beats" % phase_max),
        ("P0 eff_speed spread", bool(peered) and eff_spread <= P0_MAX_EFF_SPEED_SPREAD, "%.5f" % eff_spread),
        ("P0 sample gaps", miss_fraction <= P6_MAX_MISS_FRACTION, "%.1f%%" % (100.0 * miss_fraction)),
    ]
    lines = []
    if rtts:
        lines.append("rtt s: min %.3f median %.3f p95 %.3f max %.3f"
                     % (min(rtts), percentile(rtts, 0.5), percentile(rtts, 0.95), max(rtts)))
    for name, ok, detail in p6 + p0:
        lines.append("%s %s: %s" % ("PASS" if ok else "FAIL", name, detail))
    p6_ok = all(ok for _, ok, _ in p6)
    p0_ok = p6_ok and all(ok for _, ok, _ in p0)
    full = seconds >= P0_MIN_WINDOW_SECONDS
    lines.append("P0 window: %s (%.0f s of %.0f s); peerloss and panic lines are judged from the ESP console"
                 % ("full" if full else "short, P0 not decided", seconds, P0_MIN_WINDOW_SECONDS))
    lines.append("VERDICT P6: %s" % ("PASS" if p6_ok else "FAIL"))
    lines.append("VERDICT P0 telemetry: %s" % (("PASS" if p0_ok else "FAIL") if full else "NOT DECIDED"))
    return p6_ok, p0_ok, lines


class FakeTelemetry(threading.Thread):
    def __init__(self, delay=0.0, drop_every=0, peers_at=None):
        super().__init__(daemon=True)
        self.delay = delay
        self.drop_every = drop_every
        self.peers_at = peers_at or (lambda n: 1)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.05)
        self.address = self.sock.getsockname()
        self.stop = False
        self.count = 0

    def run(self):
        while not self.stop:
            try:
                _, peer = self.sock.recvfrom(64)
            except socket.timeout:
                continue
            n = self.count
            self.count += 1
            if self.drop_every and n % self.drop_every == self.drop_every - 1:
                continue
            reply = {"link": {"peers": self.peers_at(n), "synced": True, "bpm": 120.0,
                              "phase_err_beats": 0.001}, "eff_speed": 1.0}
            timer = threading.Timer(self.delay, self.sock.sendto, (json.dumps(reply).encode(), peer))
            timer.daemon = True
            timer.start()

    def close(self):
        self.stop = True
        self.join()
        time.sleep(self.delay + 0.05)
        self.sock.close()


def run_fake(seconds=1.0, rate=20.0, timeout=0.5, **kwargs):
    fake = FakeTelemetry(**kwargs)
    fake.start()
    try:
        started = time.monotonic()
        expected, results = sample(fake.address, rate, timeout, seconds)
        elapsed = time.monotonic() - started
    finally:
        fake.close()
    return expected, results, elapsed


def self_test():
    failures = []

    def check(name, ok, detail=""):
        print("%s %s %s" % ("ok  " if ok else "FAIL", name, detail))
        if not ok:
            failures.append(name)

    expected, results, elapsed = run_fake(delay=0.2)
    p6, p0, _ = judge(expected, results, P0_MIN_WINDOW_SECONDS)
    check("replies slower than the period do not slow the sends",
          expected == 20 and len(results) == 20 and elapsed < 2.0 and all(r["reply"] for r in results),
          "(%d results in %.2f s)" % (len(results), elapsed))
    check("a clean window passes P6 and P0", p6 and p0)

    expected, results, _ = run_fake(delay=0.8)
    p6, p0, _ = judge(expected, results, P0_MIN_WINDOW_SECONDS)
    check("replies past the timeout are misses", not p6 and not p0 and not any(r["reply"] for r in results))

    expected, results, _ = run_fake(drop_every=4)
    p6, p0, _ = judge(expected, results, P0_MIN_WINDOW_SECONDS)
    check("one reply in four lost fails P6", not p6 and not p0,
          "(%d replies)" % sum(1 for r in results if r["reply"]))

    expected, results, _ = run_fake(peers_at=lambda n: 0 if n == 10 else 1)
    p6, p0, lines = judge(expected, results, P0_MIN_WINDOW_SECONDS)
    check("one peer drop fails P0 and not P6", p6 and not p0 and "FAIL P0 zero drops: 1" in lines)

    expected, results, _ = run_fake(peers_at=lambda n: 0)
    p6, p0, _ = judge(expected, results, P0_MIN_WINDOW_SECONDS)
    check("a window with no peer fails P0", p6 and not p0)

    expected, results, _ = run_fake()
    _, _, lines = judge(expected, results, 60.0)
    check("a short window leaves P0 undecided", "VERDICT P0 telemetry: NOT DECIDED" in lines)

    print("MESH TELEMETRY SAMPLER SELF-TEST: %s" % ("FAIL" if failures else "PASS"))
    return 1 if failures else 0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="192.168.137.132")
    parser.add_argument("--port", type=int, default=4445)
    parser.add_argument("--rate", type=float, default=1.0)
    parser.add_argument("--timeout", type=float, default=2.0)
    parser.add_argument("--seconds", type=float, default=P0_MIN_WINDOW_SECONDS)
    parser.add_argument("--out")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        return self_test()
    log = open(args.out, "a", encoding="utf-8") if args.out else None

    def record(entry):
        if log:
            log.write(json.dumps(dict(entry, wall=time.time())) + "\n")
            log.flush()

    expected, results = sample((args.host, args.port), args.rate, args.timeout, args.seconds, on_sample=record)
    p6, p0, lines = judge(expected, results, args.seconds)
    print("\n".join(lines))
    if log:
        log.close()
    return 0 if p6 and p0 else 1


if __name__ == "__main__":
    sys.exit(main())
