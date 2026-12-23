#!/usr/bin/env python3
"""Two emulated ESP32s form a Link session over a virtual Ethernet segment.

Runs components/link-esp/examples/minimal (built with sdkconfig.qemu) on two
qemu-system-xtensa instances whose OpenCores NICs are joined by a point-to-point UDP
"cable" (-nic socket,udp=...), so Link's multicast discovery, unicast ping/pong measurement,
the event-driven Link task, the steady_timer timers and the task-notify dispatcher all
run exactly as on a device. Checks, in order:

  1. both nodes see one peer                 (discovery + session measurement)
  2. a tempo commit on A reaches B            (app -> dispatcher -> Link task -> wire)
  3. A disables Link: B drops to zero peers   (dispatcher stop, ByeBye)
  4. A re-enables Link: both see a peer again (dispatcher restart, rejoin)
  5. the MIDI clock keeps running on B: pulses per second match the tempo
  6. B sent MIDI Start exactly once, with a pulse on a Link bar line

With --mesh <link_host_peer>, the two nodes sit on taps of a bridge that also carries a
desktop build of official Link (tools/link_host_peer.cpp, set up by
tools/qemu-link-mesh-witness.sh), and the checks are: all three see two peers; each ESP32's
beat phase matches the desktop peer's at the same moment; a tempo committed on the desktop
reaches both ESP32s; a tempo committed on an ESP32 reaches the desktop.

With --link-c <link_c_peer> and --fm1 <fm1_link_peer> as well, this repository's portable C
library (components/link-c, tools/link_c_peer.c) and fm1-base's C port of Link (the code an
M-VAVE SMK-37 / FM-1 runs; tools/fm1_link_peer.c) join too: every peer sees all the others,
each one's phase matches the desktop peer's, and a tempo committed by any of them reaches all.

Usage: qemu_link_witness.py [--mesh <link_host_peer> [--link-c <bin>] [--fm1 <bin>]]
                            <flash.bin> <efuse.bin> <workdir>
"""
import os
import re
import shutil
import subprocess
import sys
import threading
import time

QEMU = shutil.which("qemu-system-xtensa") or "qemu-system-xtensa"
STATUS = re.compile(
    r"status peers=(\d+) bpm=([\d.]+) beat=(-?[\d.]+) pulses=(\d+) skipped=(\d+) "
    r"late_max_us=(\d+) late_mean_us=(\d+) link_stack_free=(\d+) heap_free=(\d+) "
    r"interval_us=(\d+) start_pulse=(-?\d+)")


class Node:
    def __init__(self, name, node_id, flash, efuse, nic, workdir):
        self.name = name
        self.node_id = node_id
        self.lines = []
        self.lock = threading.Lock()
        self.log = open(os.path.join(workdir, f"qemu-{name}.log"), "w", buffering=1)
        args = [
            QEMU, "-M", "esp32", "-m", "4M",
            "-drive", f"file={flash},if=mtd,format=raw",
            "-drive", f"file={efuse},if=none,format=raw,id=efuse",
            "-global", "driver=nvram.esp32.efuse,property=drive,value=efuse",
            "-global", "driver=timer.esp32.timg,property=wdt_disable,value=true",
            "-nic", nic,
            "-display", "none", "-monitor", "none", "-serial", "stdio",
        ]
        self.proc = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, bufsize=0)
        threading.Thread(target=self._read, daemon=True).start()
        self.t0 = time.monotonic()

    def _read(self):
        buf = b""
        while True:
            chunk = self.proc.stdout.read(1)
            if not chunk:
                return
            if chunk == b"\n":
                line = buf.decode("utf-8", "replace").rstrip("\r")
                buf = b""
                stamp = time.monotonic() - self.t0
                with self.lock:
                    self.lines.append((stamp, line))
                self.log.write(f"{stamp:8.3f} {line}\n")
            else:
                buf += chunk

    def send(self, text):
        self.proc.stdin.write(text.encode())
        self.proc.stdin.flush()

    def mark(self):
        with self.lock:
            return len(self.lines)

    def wait_for(self, pattern, since=0, timeout=60.0):
        rx = re.compile(pattern)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                for _, line in self.lines[since:]:
                    m = rx.search(line)
                    if m:
                        return m
            if self.proc.poll() is not None:
                return None
            time.sleep(0.05)
        return None

    def statuses(self, since=0):
        with self.lock:
            return [m for m in (STATUS.search(l) for _, l in self.lines[since:]) if m]

    def stop(self):
        if self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait()
        self.log.close()


class HostPeer:
    """A Link peer on the host, driven over stdin: the desktop one (tools/link_host_peer.cpp,
    official Link) or fm1-base's C port (tools/fm1_link_peer.c), both speaking b / t / q."""

    def __init__(self, argv, workdir, log_name="host-peer.log"):
        self.log = open(os.path.join(workdir, log_name), "w", buffering=1)
        self.proc = subprocess.Popen(argv, stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, text=True, bufsize=1)
        self.log.write(self.proc.stdout.readline())

    def ask(self, command):
        self.proc.stdin.write(command + "\n")
        self.proc.stdin.flush()
        reply = self.proc.stdout.readline().strip()
        self.log.write(f"{command} -> {reply}\n")
        return reply

    def beat(self):
        """(time, beat, peers, bpm): the time is the middle of the request and its reply."""
        t0 = time.monotonic()
        parts = self.ask("b").split()
        t = (t0 + time.monotonic()) / 2
        return t, float(parts[1]), int(parts[3]), float(parts[5])

    def stop(self):
        if self.proc.poll() is None:
            self.proc.stdin.write("q\n")
            self.proc.stdin.flush()
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        self.log.close()


BEATNOW = re.compile(r"beatnow beat=(-?[\d.]+) peers=(\d+) bpm=([\d.]+)")
QUANTUM = 4.0


def phase_error(esp_beat, host_beat):
    """Signed difference of the two beats modulo the quantum, in (-q/2, q/2]."""
    d = (esp_beat - host_beat) % QUANTUM
    return d - QUANTUM if d > QUANTUM / 2 else d


def wait_host_bpm(peer, bpm, timeout=20):
    deadline = time.monotonic() + timeout
    got = 0.0
    while time.monotonic() < deadline:
        got = peer.beat()[3]
        if abs(got - bpm) < 0.01:
            break
        time.sleep(0.25)
    return got


def mesh_checks(nodes, host, check, extras=()):
    """Two ESP32s, a desktop official-Link peer and the extra host peers (name, HostPeer):
    fm1-base's C port (SMK-37 / FM-1) and link-c, on one bridge: every peer agrees with every
    other."""
    others = 2 + len(extras)
    hosts = [host] + [p for _, p in extras]
    t_start = time.monotonic()
    joined = [n.wait_for(rf"status peers={others} ", timeout=120) for n in nodes]
    host_peers = []
    while time.monotonic() - t_start < 120:
        host_peers = [h.beat()[2] for h in hosts]
        if all(p == others for p in host_peers):
            break
        time.sleep(0.25)
    check(f"mesh: each of the {others + 1} peers sees {others}",
          all(joined) and all(p == others for p in host_peers),
          f"after {time.monotonic() - t_start:.1f} s (host peers {host_peers})")
    if not all(joined):
        return
    # Let the session measurements settle before comparing timelines.
    time.sleep(3.0)

    for n in nodes:
        errors = []
        for _ in range(15):
            mark = n.mark()
            t0, h0, _, bpm = host.beat()
            n.send("b")
            m = n.wait_for(r"beatnow ", since=mark, timeout=5)
            t1, h1, _, _ = host.beat()
            if not m:
                continue
            with n.lock:
                stamp = next(st for st, line in n.lines[mark:] if "beatnow" in line)
            esp_beat = float(BEATNOW.search(m.string).group(1))
            # The host beat at the moment the ESP line arrived, interpolated between the
            # two host readings around it (node stamps are relative to the node's t0).
            t_arrival = n.t0 + stamp
            frac = 0.0 if t1 == t0 else min(1.0, max(0.0, (t_arrival - t0) / (t1 - t0)))
            host_at_arrival = h0 + (h1 - h0) * frac
            errors.append(phase_error(esp_beat, host_at_arrival))
            time.sleep(0.2)
        if not errors:
            check(f"node {n.name} phase matches the desktop peer", False, "no beatnow lines")
            continue
        ms_per_beat = 60000.0 / bpm
        abs_err = sorted(abs(e) for e in errors)
        median = abs_err[len(abs_err) // 2]
        worst = abs_err[-1]
        # The ESP line arrives after the beat was read (emulated UART, host scheduling),
        # so the error is an upper bound; a timeline mismatch would be a whole offset.
        check(f"node {n.name} phase matches the desktop peer",
              median <= 0.02 and worst <= 0.05,
              f"{len(errors)} samples, |error| median {median:.4f} beat "
              f"({median * ms_per_beat:.1f} ms), max {worst:.4f} beat "
              f"({worst * ms_per_beat:.1f} ms) at {bpm:.2f} BPM")

    for name, peer in extras:
        # These peers report the session timeline's beat; its phase modulo the quantum is
        # what official Link's beatAtTime(t, quantum) gives, so the same comparison applies.
        errors = []
        for _ in range(15):
            t0, h0, _, bpm = host.beat()
            tf, f, _, _ = peer.beat()
            t1, h1, _, _ = host.beat()
            frac = 0.0 if t1 == t0 else min(1.0, max(0.0, (tf - t0) / (t1 - t0)))
            errors.append(phase_error(f, h0 + (h1 - h0) * frac))
            time.sleep(0.2)
        abs_err = sorted(abs(e) for e in errors)
        ms_per_beat = 60000.0 / bpm
        check(f"{name} phase matches the desktop peer",
              abs_err[len(abs_err) // 2] <= 0.02 and abs_err[-1] <= 0.05,
              f"{len(errors)} samples, |error| median {abs_err[len(abs_err) // 2]:.4f} beat "
              f"({abs_err[len(abs_err) // 2] * ms_per_beat:.1f} ms), max {abs_err[-1]:.4f} beat "
              f"({abs_err[-1] * ms_per_beat:.1f} ms) at {bpm:.2f} BPM")

    def extras_follow(bpm):
        got = [(name, wait_host_bpm(peer, bpm)) for name, peer in extras]
        return all(abs(b - bpm) < 0.01 for _, b in got), ", ".join(f"{n} {b:.3f}" for n, b in got)

    marks = [n.mark() for n in nodes]
    host.ask("t 140")
    got = [n.wait_for(r"tempo changed: 140\.00", since=k, timeout=20) for n, k in zip(nodes, marks)]
    ok, detail = extras_follow(140.0)
    check("desktop peer commits 140 BPM: both ESP32s" + ("".join(f", {n}" for n, _ in extras)) + " follow",
          all(got) and ok, detail)

    nodes[0].send("t")
    bpm = wait_host_bpm(host, 153.0)
    ok, detail = extras_follow(153.0)
    check("ESP32 a commits +13 BPM: every other peer follows", abs(bpm - 153.0) < 0.01 and ok,
          f"desktop {bpm:.3f}" + (f", {detail}" if detail else ""))

    # Each extra commits a tempo of its own (sent as whole microseconds a beat); every other
    # peer must follow.
    for i, (name, peer) in enumerate(extras):
        target = (97.0, 111.0, 89.0)[i % 3]
        marks = [n.mark() for n in nodes]
        peer.ask(f"t {target:g}")
        got = [n.wait_for(rf"tempo changed: {target:.2f}".replace(".", r"\."), since=k, timeout=20)
               for n, k in zip(nodes, marks)]
        bpm = wait_host_bpm(host, target)
        rest = [(n2, wait_host_bpm(p2, target)) for n2, p2 in extras if p2 is not peer]
        check(f"{name} commits {target:g} BPM: the desktop peer, both ESP32s and the rest follow",
              all(got) and abs(bpm - target) < 0.01 and all(abs(b - target) < 0.01 for _, b in rest),
              f"desktop bpm {bpm:.3f}" + "".join(f", {n2} {b:.3f}" for n2, b in rest))


def main():
    args = sys.argv[1:]
    host_binary = None
    fm1_binary = None
    lc_binary = None
    if "--mesh" in args:
        i = args.index("--mesh")
        host_binary = args[i + 1]
        del args[i:i + 2]
    if "--fm1" in args:
        i = args.index("--fm1")
        fm1_binary = args[i + 1]
        del args[i:i + 2]
    if "--link-c" in args:
        i = args.index("--link-c")
        lc_binary = args[i + 1]
        del args[i:i + 2]
    flash, efuse, workdir = args[0:3]
    os.makedirs(workdir, exist_ok=True)
    images = {}
    for name in ("a", "b"):
        images[name] = (os.path.join(workdir, f"flash-{name}.bin"),
                        os.path.join(workdir, f"efuse-{name}.bin"))
        shutil.copyfile(flash, images[name][0])
        shutil.copyfile(efuse, images[name][1])

    if host_binary:
        # Taps lktap11/lktap12 on a bridge at 10.0.0.1, made by tools/qemu-link-mesh-witness.sh.
        nics = [f"tap,ifname=lktap{i},script=no,downscript=no,model=open_eth" for i in (11, 12)]
    else:
        nics = ["socket,model=open_eth,udp=127.0.0.1:47012,localaddr=127.0.0.1:47011",
                "socket,model=open_eth,udp=127.0.0.1:47011,localaddr=127.0.0.1:47012"]
    a = Node("a", 11, *images["a"], nics[0], workdir)
    b = Node("b", 12, *images["b"], nics[1], workdir)
    nodes = (a, b)
    host = HostPeer([host_binary, str(QUANTUM)], workdir) if host_binary else None
    # The C peers bind the bridge address (made by tools/qemu-link-mesh-witness.sh).
    extras = []
    if host_binary and lc_binary:
        extras.append(("link-c", HostPeer([lc_binary, "10.0.0.1", str(QUANTUM)], workdir, "link-c-peer.log")))
    if host_binary and fm1_binary:
        extras.append(("fm1-base (SMK-37)",
                       HostPeer([fm1_binary, "10.0.0.1", str(QUANTUM)], workdir, "fm1-peer.log")))
    results = []

    def check(label, ok, detail=""):
        results.append(ok)
        print(f"{'PASS' if ok else 'FAIL'} {label}{(': ' + detail) if detail else ''}", flush=True)
        return ok

    try:
        for n in nodes:
            if not n.wait_for(r"waiting for 'node <n>'", timeout=60):
                check(f"{n.name} boots to the node prompt", False)
                return 1
            n.send(f"node {n.node_id}\n")

        if host:
            mesh_checks(nodes, host, check, extras)
            return finish(results, nodes, "QEMU LINK MESH WITNESS")

        t_start = time.monotonic()
        joined = [n.wait_for(r"status peers=1 ", timeout=120) for n in nodes]
        check("discovery: both nodes see one peer", all(joined),
              f"after {time.monotonic() - t_start:.1f} s")
        if not all(joined):
            return 1

        mark_b = b.mark()
        a.send("t")
        m = b.wait_for(r"tempo changed: 133\.00", since=mark_b, timeout=20)
        check("tempo commit on A reaches B", m is not None)

        mark_b = b.mark()
        a.send("d")
        m = b.wait_for(r"peers changed: 0", since=mark_b, timeout=20)
        check("A disables Link: B drops to zero peers", m is not None)

        mark_a, mark_b = a.mark(), b.mark()
        a.send("e")
        rejoined = [a.wait_for(r"status peers=1 ", since=mark_a, timeout=120),
                    b.wait_for(r"status peers=1 ", since=mark_b, timeout=120)]
        check("A re-enables Link: both see a peer again", all(rejoined))

        mark_b = b.mark()
        b.wait_for(r"status ", since=mark_b, timeout=5)
        time.sleep(5.5)
        st = b.statuses(since=mark_b)[1:]
        if st:
            bpm = float(st[-1].group(2))
            # Pulses over the measured interval of each status line, not per line: a
            # line's interval stretches when the status task is late.
            pulses = sum(int(s.group(4)) for s in st)
            seconds = sum(int(s.group(10)) for s in st) / 1e6
            expected = bpm / 60.0 * 24.0
            mean = pulses / seconds if seconds > 0 else 0.0
            late_max = max(int(s.group(6)) for s in st)
            stack_free = min(int(s.group(8)) for s in st)
            check("B keeps the 24 ppqn clock at the session tempo",
                  abs(mean - expected) <= 0.05 * expected,
                  f"{mean:.1f} pulses/s at {bpm:.2f} BPM (expected {expected:.1f}), "
                  f"late_max_us={late_max} (emulated, not a device figure), "
                  f"link_stack_free={stack_free} B")
            # Start once, on a bar line: pulse index a multiple of 24 * quantum (4).
            starts = sorted({int(s.group(11)) for s in st})
            check("B sent MIDI Start once, on a Link bar line",
                  len(starts) == 1 and starts[0] >= 0 and starts[0] % 96 == 0,
                  f"start_pulse={starts}")
        else:
            check("B keeps the 24 ppqn clock at the session tempo", False, "no status lines")
    finally:
        for n in nodes:
            n.stop()
        if host:
            host.stop()
        for _, peer in extras:
            peer.stop()

    return finish(results, nodes, "QEMU LINK WITNESS")


def finish(results, nodes, title):
    ok = all(results)
    print(f"{title}: {'PASS' if ok else 'FAIL'} ({sum(results)}/{len(results)})")
    if not ok:
        for n in nodes:
            print(f"--- tail of node {n.name}")
            for stamp, line in n.lines[-40:]:
                print(f"{stamp:8.3f} {line}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
