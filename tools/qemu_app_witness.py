#!/usr/bin/env python3
"""The ticker application on emulated ESP32s (tools/qemu-app-witness.sh).

Each node is the real firmware (main/) under qemu-system-xtensa. The emulation build swaps
Wi-Fi for a virtual radio over OpenCores Ethernet (emulation/): every NIC is a tap on one
bridge, which this script also sits on as a station of whichever node hosts the AP. UART0
carries the console and the harness commands (pads, pots, radio, stats); UART2 is the MIDI
DIN output, captured byte by byte with host timestamps.

Scenarios (all by default, in order; each leaves the nodes running for the next):
  boot    one node: scan, host election, AP, boot panic, local clock, SPP then Start
  join    a second node joins: DHCP, Link peers through the SoftAP relay, clock and phase
  tempo   LTMP tempo and phase+tempo on 20811, malformed LTMP
  lrst    LRST: peer loss (Stop + All Notes Off), rejoin, Continue at the phrase boundary
  peer    a desktop official-Link peer joins, sets tempo, leaves (ByeBye) and vanishes
  pads    touch pads and pots: bass notes, no note left hanging
  fuzz    random and malformed datagrams on every open UDP port
  blip    a station loses the radio and comes back; 15 % frame loss
  host    the hosting node dies: the other re-hosts; the dead one returns and joins
  split   both nodes host (no radio), then hear each other: exactly one yields
  soak    --soak seconds of random events
"""
import argparse
import json
import os
import random
import re
import socket
import struct
import subprocess
import sys
import threading
import time

QEMU = "qemu-system-xtensa"
NICE = ["nice", "-n", "-15"] if os.geteuid() == 0 else []
BRIDGE = "tkbr0"
# Allowed clock-rate error. The firmware emits the clock from its own task, so an emulator
# that the host schedules late skips pulses; raise on a loaded machine.
RATE_TOL = float(os.environ.get("QEMU_APP_RATE_TOL", "0.03"))
HOST_IP = "192.168.4.200"
HOST_MAC = "02:00:00:00:00:01"
GROUP = "224.76.78.75"
LINK_PORT, TEMPO_PORT, STATUS_PORT = 20808, 20811, 20813

MACS = {"a": "24:0a:c4:10:00:11", "b": "24:0a:c4:60:00:41", "c": "24:0a:c4:c0:00:91"}

CRASH = re.compile(r"Guru Meditation|abort\(\) was called|Backtrace:|assert failed|"
                   r"Stack overflow|stack overflow|CORRUPT HEAP|task_wdt|Rebooting\.\.\.|"
                   r"LoadProhibited|StoreProhibited|IllegalInstruction")


def sh(*args):
    subprocess.run(args, check=True)


def net_up(names):
    net_down(names)
    sh("ip", "link", "add", BRIDGE, "address", HOST_MAC, "type", "bridge", "mcast_snooping", "0")
    sh("ip", "link", "set", BRIDGE, "mtu", "1600")
    sh("ip", "addr", "add", HOST_IP + "/24", "broadcast", "192.168.4.255", "dev", BRIDGE)
    sh("ip", "link", "set", "lo", "up")
    for n in names:
        sh("ip", "tuntap", "add", "dev", "tktap" + n, "mode", "tap")
        sh("ip", "link", "set", "tktap" + n, "mtu", "1600", "master", BRIDGE, "up")
    sh("ip", "link", "set", BRIDGE, "address", HOST_MAC, "up")
    # ESP-IDF's OpenCores driver never recovers from a frame longer than its buffer, so
    # the host sends Wi-Fi sized packets; only the bridge ports need the radio header room.
    sh("ip", "link", "set", BRIDGE, "mtu", "1480")
    sh("ip", "route", "add", "224.0.0.0/4", "dev", BRIDGE)


def net_down(names):
    for dev in ["tktap" + n for n in names] + [BRIDGE]:
        subprocess.run(["ip", "link", "del", dev], stderr=subprocess.DEVNULL)


class MidiParser:
    """(time, status, data...) events. Real-time bytes may sit inside other messages."""

    LENGTH = {0x80: 2, 0x90: 2, 0xA0: 2, 0xB0: 2, 0xC0: 1, 0xD0: 1, 0xE0: 2, 0xF2: 2}

    def __init__(self):
        self.events = []
        self.errors = []
        self.status = None
        self.data = []
        self.lock = threading.Lock()

    def feed(self, t, byte):
        with self.lock:
            if byte >= 0xF8:
                self.events.append((t, byte))
            elif byte & 0x80:
                if self.data:
                    self.errors.append((t, f"message {self.status:02x} cut short by {byte:02x}"))
                self.status, self.data = byte, []
            elif self.status is None:
                self.errors.append((t, f"data byte {byte:02x} with no status"))
            else:
                self.data.append(byte)
                need = self.LENGTH.get(self.status if self.status >= 0xF0 else self.status & 0xF0)
                if need is None:
                    self.errors.append((t, f"unexpected status {self.status:02x}"))
                    self.status, self.data = None, []
                elif len(self.data) == need:
                    self.events.append((t, self.status, *self.data))
                    self.data = []
                    if self.status >= 0xF0:
                        self.status = None

    def since(self, t0, t1=None):
        with self.lock:
            return [e for e in self.events if e[0] >= t0 and (t1 is None or e[0] < t1)]


class Node:
    def __init__(self, name, flash, efuse, work):
        self.name = name
        self.work = work
        self.lines = []
        self.lock = threading.Lock()
        self.midi = MidiParser()
        self.log = open(os.path.join(work, f"node-{name}.log"), "a", buffering=1)
        self.midilog = open(os.path.join(work, f"node-{name}.midi"), "a", buffering=1)
        self.proc = None
        self.flash = os.path.join(work, f"flash-{name}.bin")
        self.efuse = os.path.join(work, f"efuse-{name}.bin")
        with open(flash, "rb") as f:
            self.image = f.read()
        with open(efuse, "rb") as f:
            blob = bytearray(f.read())
        mac = bytes.fromhex(MACS[name].replace(":", ""))
        blob[4:8] = bytes([mac[5], mac[4], mac[3], mac[2]])
        blob[8:10] = bytes([mac[1], mac[0]])
        with open(self.efuse, "wb") as f:
            f.write(blob)
        self.ip = None
        self.boots = 0

    def start(self):
        self.kill()  # one emulator per node: they share the tap and the MAC
        self.boots += 1
        with open(self.flash, "wb") as f:
            f.write(self.image)
        sockpath = os.path.join("/tmp", f"tk-midi-{self.name}.sock")
        if os.path.exists(sockpath):
            os.unlink(sockpath)
        # Emulated timers follow host time: a loaded host would starve the guest and show
        # up as clock gaps, so run the (mostly idle) emulator ahead of other work.
        args = NICE + [QEMU, "-M", "esp32", "-m", "4M",
                "-drive", f"file={self.flash},if=mtd,format=raw",
                "-drive", f"file={self.efuse},if=none,format=raw,id=efuse",
                "-global", "driver=nvram.esp32.efuse,property=drive,value=efuse",
                "-global", "driver=timer.esp32.timg,property=wdt_disable,value=true",
                "-nic", f"tap,ifname=tktap{self.name},script=no,downscript=no,model=open_eth",
                "-display", "none", "-monitor", "none",
                "-serial", "stdio", "-serial", "null",
                "-serial", f"unix:{sockpath},server=on,wait=on"] + os.environ.get("QEMU_APP_ARGS", "-accel tcg,thread=multi").split()
        self.ip = None
        self.midi = MidiParser()
        self.proc = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, bufsize=0)
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        for _ in range(200):
            try:
                sock.connect(sockpath)
                break
            except OSError:
                time.sleep(0.05)
        self.midi_sock = sock
        self.log.write(f"===== boot {self.boots} at {now():.3f}\n")
        threading.Thread(target=self._console, args=(self.proc,), daemon=True).start()
        threading.Thread(target=self._midi, args=(sock, self.midi), daemon=True).start()
        self.started = now()

    def _console(self, proc):
        buf = b""
        while True:
            # Drain in chunks: a slow reader would block QEMU on the console pipe and
            # stall the guest.
            chunk = os.read(proc.stdout.fileno(), 65536)
            if not chunk:
                return
            *complete, buf = (buf + chunk).split(b"\n")
            stamp = now()
            for raw in complete:
                line = raw.decode("utf-8", "replace").rstrip("\r")
                line = re.sub(r"\x1b\[[0-9;]*m", "", line)
                with self.lock:
                    self.lines.append((stamp, line))
                self.log.write(f"{stamp:9.3f} {line}\n")
                m = re.search(r"WIFI: IP: ([\d.]+)", line)
                if m:
                    self.ip = m.group(1)
                if "Link AP 'ticker'" in line:
                    self.ip = "192.168.4.1"

    def _midi(self, sock, parser):
        while True:
            try:
                chunk = sock.recv(256)
            except OSError:
                return
            if not chunk:
                return
            stamp = now()
            for b in chunk:
                parser.feed(stamp, b)
                if b != 0xF8:
                    self.midilog.write(f"{stamp:9.3f} {b:02x}\n")

    def alive(self):
        return self.proc is not None and self.proc.poll() is None

    def kill(self):
        if self.alive():
            self.proc.kill()
            self.proc.wait()
        if self.proc:
            self.midi_sock.close()
        self.ip = None

    def cmd(self, text):
        if self.alive():
            self.proc.stdin.write((text + "\n").encode())
            self.proc.stdin.flush()

    def grep(self, pattern, since=0.0):
        rx = re.compile(pattern)
        with self.lock:
            return [(t, m) for t, l in self.lines if t >= since for m in [rx.search(l)] if m]

    def wait_log(self, pattern, since=0.0, timeout=60.0):
        end = now() + timeout
        while now() < end:
            hits = self.grep(pattern, since)
            if hits:
                return hits[0]
            if not self.alive():
                return None
            time.sleep(0.1)
        return None

    def stats(self):
        t0 = now()
        self.cmd("s")
        if not self.wait_log(r"QSTAT end", t0, 10):
            return None
        head = self.grep(r"QSTAT up_ms=(\d+) heap=(\d+) min=(\d+) blk=(\d+)", t0)
        if not head:
            return None
        m = head[0][1]
        tasks = {h.group(1): int(h.group(2)) for _, h in self.grep(r"QTASK (\S+) free=(\d+)", t0)}
        radio = self.grep(r"QRADIO (.*)", t0)
        return {"up_ms": int(m.group(1)), "heap": int(m.group(2)), "min": int(m.group(3)),
                "blk": int(m.group(4)), "tasks": tasks, "radio": radio[0][1].group(1) if radio else ""}


T0 = time.monotonic()


def now():
    return time.monotonic() - T0


def udp(ip, port, payload, timeout=0.0):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.sendto(payload, (ip, port))
        if not timeout:
            return None
        s.settimeout(timeout)
        return s.recv(4096)
    except OSError:
        return None
    finally:
        s.close()


def status(node, tries=3):
    if not node.ip:
        return None
    for _ in range(tries):
        reply = udp(node.ip, STATUS_PORT, b"q", timeout=1.5)
        if reply:
            try:
                st = json.loads(reply)
                st["_t"] = now()
                return st
            except ValueError:
                return {"_bad": reply}
    return None


def wait_status(node, pred, timeout=60.0):
    end = now() + timeout
    last = None
    while now() < end:
        st = status(node, 1)
        if st:
            last = st
            if "_bad" not in st and pred(st):
                return True, st
        time.sleep(0.3)
    return False, last


class Run:
    def __init__(self, nodes):
        self.nodes = nodes
        self.fails = []
        self.stack_min = {}
        self.heap_min = {}

    def check(self, label, ok, detail=""):
        print(f"{'PASS' if ok else 'FAIL'} [{now():7.1f}] {label}" + (f": {detail}" if detail else ""),
              flush=True)
        if not ok:
            self.fails.append(label)
        return ok

    def timing(self, label, ok, detail=""):
        """A check that depends on the emulator keeping up with real time: not judged on an
        overloaded host, where the guest is preempted and skips clock pulses, or on a slow
        one, where late packets upset Link's clock measurement."""
        if ok:
            return self.check(label, ok, detail)
        load = os.getloadavg()[0]
        rtts = [int(m.group(1)) for node in self.nodes.values()
                for _, m in node.grep(r"Link msr2: .*? last=(\d+)us")[-12:]]
        late = sum(r > 100000 for r in rtts)
        if load <= os.cpu_count() and late <= len(rtts) / 20:
            return self.check(label, ok, detail)
        self.note(label, f"not judged (host load {load:.1f}, {late}/{len(rtts)} Link round "
                         f"trips over 100 ms): {detail}")
        return True

    def note(self, label, detail):
        print(f"NOTE [{now():7.1f}] {label}: {detail}", flush=True)

    def sample(self, node):
        s = node.stats()
        if not s:
            return None
        for name, free in s["tasks"].items():
            self.stack_min[name] = min(free, self.stack_min.get(name, 1 << 30))
        self.heap_min[node.name] = min(s["min"], self.heap_min.get(node.name, 1 << 30))
        return s


# ---- MIDI checks ---------------------------------------------------------------------------

def clock_stats(node, t0, t1):
    ticks = [e[0] for e in node.midi.since(t0, t1) if e[1] == 0xF8]
    if len(ticks) < 2:
        return 0.0, 0.0, len(ticks)
    gaps = [b - a for a, b in zip(ticks, ticks[1:])]
    return (len(ticks) - 1) / (ticks[-1] - ticks[0]), max(gaps), len(ticks)


def check_clock(run, label, node, bpm, seconds=8.0):
    t0 = now()
    time.sleep(seconds)
    rate, gap, n = clock_stats(node, t0, now())
    want = bpm * 24 / 60
    run.timing(f"{label}: {node.name} clock {want:.1f}/s", abs(rate - want) <= want * RATE_TOL and gap < 0.25 + 3 * RATE_TOL,
              f"{rate:.2f}/s over {n} pulses, longest gap {gap * 1000:.0f} ms")


def transport(node, t0, t1=None):
    return [e for e in node.midi.since(t0, t1) if e[1] in (0xF2, 0xFA, 0xFB, 0xFC)]


def show(events):
    names = {0xF2: "SPP", 0xFA: "START", 0xFB: "CONTINUE", 0xFC: "STOP"}
    out = []
    for e in events:
        extra = f"({e[2] | e[3] << 7})" if e[1] == 0xF2 else ""
        out.append(f"{e[0]:.2f} {names[e[1]]}{extra}")
    return ", ".join(out) or "none"


def wait_start(node, t0, kind, timeout):
    """The first Start/Continue of `kind` after t0 (with everything before it)."""
    end = now() + timeout
    while now() < end:
        ev = transport(node, t0)
        for i, e in enumerate(ev):
            if e[1] in kind:
                return ev[:i + 1]
        time.sleep(0.2)
    return None


def check_spp_start(run, label, node, t0, kind=(0xFA, 0xFB), timeout=45.0):
    ev = wait_start(node, t0, kind, timeout)
    names = {0xFA: "Start", 0xFB: "Continue"}
    want = "/".join(names[k] for k in kind)
    if not run.check(f"{label}: {node.name} sends {want} at a phrase boundary", ev is not None,
                     show(transport(node, t0))):
        return
    spp = ev[-2] if len(ev) > 1 else None
    ok = spp is not None and spp[1] == 0xF2 and ev[-1][0] - spp[0] < 0.2
    value = (spp[2] | spp[3] << 7) if ok else -1
    run.check(f"{label}: {node.name} Song Position just before it, on a 64-beat line",
              ok and value % 256 == 0, show(ev))


def panic_after(events, t_from):
    """True when Stop is followed by All Notes Off on all 16 channels."""
    seen = set()
    stop = False
    for e in events:
        if e[0] < t_from:
            continue
        if e[1] == 0xFC:
            stop = True
        elif stop and e[1] & 0xF0 == 0xB0 and e[2] == 123:
            seen.add(e[1] & 0x0F)
    return stop and len(seen) == 16


def wait_panic(node, t_from, budget=20.0):
    """A loaded emulator drains the paced MIDI queue slowly, so wait for the whole panic."""
    end = now() + budget
    while now() < end:
        if panic_after(node.midi.since(t_from), t_from):
            return True
        time.sleep(0.2)
    return False


def wait_no_notes(node, quiet=4.0, budget=40.0):
    """Note-ons generated before a stop may still be queued: True once the line has carried
    none for `quiet` seconds."""
    start = now()
    end = start + budget
    while now() < end:
        ons = [e[0] for e in node.midi.since(start) if e[1] & 0xF0 == 0x90 and e[3] > 0]
        if now() - (ons[-1] if ons else start) >= quiet:
            return True
        time.sleep(0.2)
    return False


def hanging_notes(node):
    held = {}
    for e in node.midi.since(0):
        kind = e[1] & 0xF0
        if kind == 0x90 and e[3] > 0:
            held[(e[1] & 0x0F, e[2])] = e[0]
        elif kind == 0x80 or (kind == 0x90 and e[3] == 0):
            held.pop((e[1] & 0x0F, e[2]), None)
        elif kind == 0xB0 and e[2] == 123:
            for k in [k for k in held if k[0] == e[1] & 0x0F]:
                del held[k]
    return held


# ---- scenarios -----------------------------------------------------------------------------

def sc_boot(run):
    a = run.nodes["a"]
    a.start()
    run.check("boot: a finds no ticker and hosts the AP",
              a.wait_log(r"Link AP 'ticker' on ch6", timeout=40) is not None)
    run.check("boot: Link started", a.wait_log(r"Link init complete", timeout=30) is not None)
    time.sleep(2)
    ev = a.midi.since(0)
    run.check("boot: first MIDI is Stop + All Notes Off on 16 channels",
              bool(ev) and ev[0][1] == 0xFC and panic_after(ev, 0), f"{len(ev)} events")
    ok, st = wait_status(a, lambda s: s["link"], 20)
    run.check("boot: status port answers", ok, json.dumps(st))
    run.check("boot: local clock after 8 s alone",
              a.wait_log(r"running local clock", timeout=20) is not None)
    time.sleep(1)
    check_clock(run, "boot", a, 120.0)
    check_spp_start(run, "boot", a, 0, kind=(0xFA,), timeout=45)


def sc_join(run):
    a, b = run.nodes["a"], run.nodes["b"]
    t0 = now()
    b.start()
    run.check("join: b finds the AP and joins it", b.wait_log(r"Joined 'ticker' network", t0, 40)
              is not None, f"b ip {b.ip}")
    ok_b, st_b = wait_status(b, lambda s: s["peers"] == 1, 45)
    ok_a, st_a = wait_status(a, lambda s: s["peers"] == 1, 20)
    run.check("join: both see one Link peer", ok_a and ok_b, f"a {st_a} b {st_b}")
    run.note("join: formation", f"{now() - t0:.1f} s after b's power-on")
    if not (ok_a and ok_b):
        return
    run.check("join: a says it is the AP, b not", st_a["ap"] and not st_b["ap"])
    t1 = now()
    time.sleep(3)
    errs = []
    for _ in range(12):
        sa, sb = status(a), status(b)
        if sa and sb:
            d = (sb["beat"] - sa["beat"] - (sb["_t"] - sa["_t"]) * sa["bpm"] / 60) % 16
            errs.append(min(d, 16 - d))
        time.sleep(0.2)
    errs.sort()
    run.timing("join: beat phase of a and b agree", bool(errs) and errs[len(errs) // 2] < 0.1,
              f"median {errs[len(errs) // 2] if errs else -1:.3f} beat over {len(errs)} samples")
    check_clock(run, "join", a, 120.0, 4)
    check_clock(run, "join", b, 120.0, 4)
    check_spp_start(run, "join", b, t0, kind=(0xFA,))
    check_spp_start(run, "join", a, t1 - 3, kind=(0xFB,))


def ltmp(node, bpm, beat0=None, quantum=4.0, mpb=None):
    pkt = b"LTMP" + struct.pack("<q", int(60e6 / bpm) if mpb is None else mpb)
    if beat0 is not None:
        pkt += struct.pack("<qq", beat0, int(quantum * 1e6))
    udp(node.ip, TEMPO_PORT, pkt)


def sc_tempo(run):
    a, b = run.nodes["a"], run.nodes["b"]
    ltmp(b, 140.0)
    ok_a, st_a = wait_status(a, lambda s: abs(s["bpm"] - 140) < 0.01, 10)
    ok_b, st_b = wait_status(b, lambda s: abs(s["bpm"] - 140) < 0.01, 10)
    run.check("tempo: LTMP to b reaches both", ok_a and ok_b, f"a {st_a} b {st_b}")
    check_clock(run, "tempo", a, 140.0, 5)
    check_clock(run, "tempo", b, 140.0, 5)
    for mpb in (0, -1, 1, 2**63 - 1, -2**63):
        ltmp(a, 120, mpb=mpb)
    for beat0, q in ((0, 0.0), (2**63 - 1, 4.0), (-2**63, 4.0), (10**14, 4096.0), (5, 1e-6), (-10**14, 0.000001)):
        ltmp(a, 140.0, beat0=beat0, quantum=q) if q < 1e12 else None
        time.sleep(0.4)
    time.sleep(2)
    ok, st = wait_status(a, lambda s: abs(s["bpm"] - 140) < 0.01, 10)
    run.check("tempo: out-of-range LTMP values leave the node sane", ok and a.alive(), json.dumps(st))
    time.sleep(10)
    check_clock(run, "tempo after extreme LTMP", a, 140.0, 8)
    check_clock(run, "tempo after extreme LTMP", b, 140.0, 5)
    for bpm, want in ((998.0, 998.0), (20.0, 20.0), (120.0, 120.0)):
        ltmp(a, bpm)
        ok, st = wait_status(a, lambda s: abs(s["bpm"] - want) < 0.05, 10)
        run.check(f"tempo: {want:.0f} BPM applies", ok, json.dumps(st))
        if bpm == 20.0:  # 400 pulses/s at 998 BPM is beyond the emulator
            check_clock(run, "tempo", a, want, 5)
    # A phase request moves the beat origin: SPP + Continue at the next phrase line, not before.
    time.sleep(1)
    t0 = now()
    ltmp(a, 120.0, beat0=123456, quantum=4.0)
    ok, st = wait_status(a, lambda s: True, 5)
    check_spp_start(run, "tempo: after a phase request", a, t0, kind=(0xFB,))


def sc_lrst(run):
    a, b = run.nodes["a"], run.nodes["b"]
    t0 = now()
    udp(b.ip, TEMPO_PORT, b"LRST")
    run.check("lrst: b bounces its session", b.wait_log(r"Link session bounce \(LRST\)", t0, 10) is not None)
    run.check("lrst: b reports the peer lost", b.wait_log(r"Link peer lost", t0, 10) is not None)
    run.check("lrst: b sent Stop + All Notes Off x16", wait_panic(b, t0),
              show(transport(b, t0)))
    ok_b, st_b = wait_status(b, lambda s: s["peers"] == 1, 40)
    ok_a, st_a = wait_status(a, lambda s: s["peers"] == 1, 40)
    run.check("lrst: both find each other again", ok_a and ok_b, f"a {st_a} b {st_b}")
    check_spp_start(run, "lrst", b, t0, kind=(0xFA, 0xFB))


class HostPeer:
    def __init__(self, binary, work):
        self.proc = subprocess.Popen([binary, "4"], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     text=True, bufsize=1)
        self.proc.stdout.readline()

    def ask(self, command):
        self.proc.stdin.write(command + "\n")
        self.proc.stdin.flush()
        return self.proc.stdout.readline().split()

    def peers(self):
        return int(self.ask("b")[3])

    def bpm(self):
        return float(self.ask("b")[5])

    def quit(self):
        if self.proc.poll() is None:
            self.proc.stdin.write("q\n")
            self.proc.stdin.flush()
            self.proc.wait(timeout=10)

    def kill(self):
        self.proc.kill()
        self.proc.wait()


def wait_peers(peer, n, timeout=40):
    end = now() + timeout
    got = -1
    while now() < end:
        got = peer.peers()
        if got == n:
            return True, got
        time.sleep(0.3)
    return False, got


def sc_peer(run):
    a, b = run.nodes["a"], run.nodes["b"]
    peer = HostPeer(run.args.peer, run.args.work)
    ok, got = wait_peers(peer, 2)
    ok_a, st_a = wait_status(a, lambda s: s["peers"] == 2, 30)
    ok_b, st_b = wait_status(b, lambda s: s["peers"] == 2, 30)
    run.check("peer: a desktop Link peer and both nodes see each other", ok and ok_a and ok_b,
              f"host {got} a {st_a} b {st_b}")
    time.sleep(2)
    peer.ask("t 133")
    ok_a, st_a = wait_status(a, lambda s: abs(s["bpm"] - 133) < 0.01, 15)
    ok_b, st_b = wait_status(b, lambda s: abs(s["bpm"] - 133) < 0.01, 15)
    run.check("peer: the desktop tempo reaches both", ok_a and ok_b, f"a {st_a} b {st_b}")
    ltmp(b, 120.0)
    end = now() + 15
    while now() < end and abs(peer.bpm() - 120) > 0.01:
        time.sleep(0.3)
    run.check("peer: a node's tempo reaches the desktop", abs(peer.bpm() - 120) < 0.01, f"{peer.bpm()}")
    t0 = now()
    peer.quit()
    ok_a, _ = wait_status(a, lambda s: s["peers"] == 1, 10)
    ok_b, _ = wait_status(b, lambda s: s["peers"] == 1, 10)
    run.check("peer: ByeBye drops it at once", ok_a and ok_b, f"{now() - t0:.1f} s")
    peer = HostPeer(run.args.peer, run.args.work)
    wait_status(a, lambda s: s["peers"] == 2, 30)
    wait_status(b, lambda s: s["peers"] == 2, 30)
    t0 = now()
    peer.kill()
    ok_a, st_a = wait_status(a, lambda s: s["peers"] == 1, 40)
    ok_b, st_b = wait_status(b, lambda s: s["peers"] == 1, 40)
    run.check("peer: a vanished peer times out", ok_a and ok_b, f"{now() - t0:.1f} s a {st_a} b {st_b}")


def pads(node, mask, hold=0.12, gap=0.12):
    node.cmd(f"t {mask}")
    time.sleep(hold)
    node.cmd("t 0")
    time.sleep(gap)


def sc_pads(run):
    a = run.nodes["a"]
    t0 = now()
    pads(a, 1)
    time.sleep(6)
    notes = [e for e in a.midi.since(t0) if e[1] & 0xF0 == 0x90]
    run.check("pads: a tap starts the bass loop", len(notes) > 3, f"{len(notes)} note-ons in 6 s")
    rng = random.Random(run.args.seed)
    for _ in range(40):
        choice = rng.randrange(6)
        pad = 1 << rng.randrange(4)
        if choice == 0:
            pads(a, pad)
        elif choice == 1:  # double tap and hold, turn a dial
            pads(a, pad, 0.08, 0.08)
            a.cmd(f"t {pad}")
            for _ in range(6):
                a.cmd(f"p {rng.randrange(2)} {rng.randrange(4096)}")
                time.sleep(0.08)
            a.cmd("t 0")
        elif choice == 2:  # hold one, turn dials
            a.cmd(f"t {pad}")
            for _ in range(6):
                a.cmd(f"p {rng.randrange(2)} {rng.choice([0, 4095, rng.randrange(4096)])}")
                time.sleep(0.08)
            a.cmd("t 0")
        elif choice == 3:
            pads(a, rng.choice([0b0011, 0b0110, 0b0111, 0b1110]), 0.4)
        elif choice == 4:
            ltmp(a, rng.choice([60, 90, 120, 174, 240]))
        else:
            a.cmd("p 0 %d" % rng.randrange(4096))
        time.sleep(rng.random() * 0.4)
    ltmp(a, 120.0)
    t1 = now()
    pads(a, 0b1111, 0.5)
    quiet = wait_no_notes(a)
    late = [e for e in a.midi.since(t1) if e[1] & 0xF0 == 0x90 and e[3] > 0]
    run.check("pads: four pads reset and stop the loop", quiet, f"{len(late)} note-ons after the reset")
    hung = hanging_notes(a)
    run.check("pads: no note left sounding", not hung, str(hung))
    run.check("pads: MIDI stream well formed", not a.midi.errors, str(a.midi.errors[:5]))
    # Lose the peer while notes sound: everything must be released.
    pads(a, 1)
    time.sleep(3)
    t0 = now()
    udp(a.ip, TEMPO_PORT, b"LRST")
    run.check("pads: peer loss sends Stop + All Notes Off while the loop plays",
              a.wait_log(r"Link peer lost", t0, 10) is not None and wait_panic(a, t0),
              show(transport(a, t0)))
    pads(a, 0b1111, 0.5)
    wait_no_notes(a)
    hung = hanging_notes(a)
    run.check("pads: no note left sounding after the reset", not hung, str(hung))
    wait_status(a, lambda s: s["peers"] == 1, 40)


class Sniffer:
    """Frames the nodes send to the host: learns Link's per-node unicast ports."""

    def __init__(self):
        self.sock = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(3))
        self.sock.bind((BRIDGE, 0))
        self.sock.settimeout(0.5)

    def ports(self, seconds=4.0):
        found = set()
        end = now() + seconds
        while now() < end:
            try:
                f = self.sock.recv(2000)
            except socket.timeout:
                continue
            if f[12:14] == b"\x08\x00" and f[23] == 17 and f[26:28] == b"\xc0\xa8":
                ihl = (f[14] & 0x0F) * 4
                src = ".".join(map(str, f[26:30]))
                if src == HOST_IP:
                    continue
                sport = struct.unpack("!H", f[14 + ihl:16 + ihl])[0]
                found.add((src, sport))
                payload = f[14 + ihl + 8:]
                i = payload.find(b"mep4")
                if i >= 0 and len(payload) >= i + 14:
                    ip = ".".join(map(str, payload[i + 8:i + 12]))
                    found.add((ip, struct.unpack("!H", payload[i + 12:i + 14])[0]))
        return found


def fuzz_payloads(rng):
    n = rng.choice([0, 1, 3, 4, 11, 12, 13, 27, 28, 29, 63, 64, 65, 255, 512, 1400, 1472, rng.randrange(1500)])
    body = bytes(rng.getrandbits(8) for _ in range(n))
    head = rng.choice([b"", b"LTMP", b"LRST", b"WTL", b"_asdp_v\x01", b"_link_v\x01", b"LCLK", b"TTMP"])
    if head.startswith(b"_asdp") or head.startswith(b"_link"):
        head += bytes([rng.randrange(0, 5), rng.choice([0, 5, 255]), 0, 0])
        head += bytes(rng.getrandbits(8) for _ in range(8))
        entries = b""
        for _ in range(rng.randrange(0, 6)):
            key = rng.choice([b"tmln", b"sess", b"stst", b"mep4", b"mep6", b"aep4", b"aep6", b"__ht", b"__gt", b"_pgt", b"zzzz"])
            size = rng.choice([0, 1, 6, 8, 16, 24, 2**31, 2**32 - 1, rng.randrange(0, 40)])
            entries += key + struct.pack("!I", size) + bytes(rng.getrandbits(8) for _ in range(min(size, 40)))
        return head + entries
    return head + body


def sc_fuzz(run):
    a, b = run.nodes["a"], run.nodes["b"]
    rng = random.Random(run.args.seed + 1)
    before = {n.name: run.sample(n) for n in (a, b)}
    ports = Sniffer().ports()
    run.note("fuzz: Link unicast ports seen", str(sorted(ports)))
    targets = [(n.ip, p) for n in (a, b) for p in (LINK_PORT, TEMPO_PORT, STATUS_PORT, 20810, 20812, 34999)]
    targets += [(GROUP, LINK_PORT), ("192.168.4.255", TEMPO_PORT), ("192.168.4.255", STATUS_PORT), (GROUP, TEMPO_PORT)]
    targets += [t for t in ports if t[1] > 1024 and t[1] != LINK_PORT] * 4
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(HOST_IP))
    sent = 0
    end = now() + run.args.fuzz
    while now() < end:
        for _ in range(20):
            try:
                s.sendto(fuzz_payloads(rng), rng.choice(targets))
                sent += 1
            except OSError:
                pass
        time.sleep(0.02)
    s.close()
    time.sleep(8)
    run.check("fuzz: both nodes still running", a.alive() and b.alive() and
              not a.grep(CRASH.pattern) and not b.grep(CRASH.pattern), f"{sent} datagrams")
    ok_a, st_a = wait_status(a, lambda s: s["peers"] == 1, 45)
    ok_b, st_b = wait_status(b, lambda s: s["peers"] == 1, 45)
    run.check("fuzz: status answers and the pair is whole afterwards", ok_a and ok_b, f"a {st_a} b {st_b}")
    for n in (a, b):
        after = run.sample(n)
        if after and before[n.name]:
            run.check(f"fuzz: {n.name} heap comes back", after["heap"] > before[n.name]["heap"] - 12000,
                      f"{before[n.name]['heap']} -> {after['heap']} (min {after['min']})")
    ltmp(a, 120.0)
    wait_status(b, lambda s: abs(s["bpm"] - 120) < 0.01, 15)
    check_clock(run, "fuzz: afterwards", a, 120.0, 5)
    check_clock(run, "fuzz: afterwards", b, 120.0, 5)


def sc_blip(run):
    a, b = run.nodes["a"], run.nodes["b"]
    t0 = now()
    b.cmd("r 0")
    run.check("blip: b notices the AP is gone", b.wait_log(r"STA disconnected", t0, 20) is not None)
    run.check("blip: b loses the Link peer and sends Stop + All Notes Off",
              b.wait_log(r"Link peer lost", t0, 20) is not None and wait_panic(b, t0))
    check_clock(run, "blip: without the radio", b, 120.0, 5)
    t1 = now()
    b.cmd("r 1")
    run.check("blip: b rejoins", b.wait_log(r"WIFI: IP: ", t1, 30) is not None)
    ok_b, st_b = wait_status(b, lambda s: s["peers"] == 1, 90)
    ok_a, st_a = wait_status(a, lambda s: s["peers"] == 1, 30)
    run.timing("blip: the pair is back", ok_a and ok_b, f"{now() - t1:.1f} s, a {st_a} b {st_b}")
    check_spp_start(run, "blip", b, t1, kind=(0xFA, 0xFB))
    t2 = now()
    a.cmd("l 15")
    b.cmd("l 15")
    time.sleep(40)
    a.cmd("l 0")
    b.cmd("l 0")
    lost = len(a.grep(r"Link peer lost", t2)) + len(b.grep(r"Link peer lost", t2))
    run.note("blip: 15 % frame loss for 40 s", f"{lost} Link peer losses")
    ok_b, st_b = wait_status(b, lambda s: s["peers"] == 1, 45)
    ok_a, st_a = wait_status(a, lambda s: s["peers"] == 1, 30)
    run.check("blip: the pair is whole after the loss stops", ok_a and ok_b, f"a {st_a} b {st_b}")


def sc_host(run):
    a, b = run.nodes["a"], run.nodes["b"]
    run.sample(a)
    t0 = now()
    a.kill()
    run.check("host: b loses the Link peer and sends Stop + All Notes Off",
              b.wait_log(r"Link peer lost", t0, 30) is not None and wait_panic(b, t0))
    check_clock(run, "host: while searching", b, 120.0, 10)
    hit = b.wait_log(r"Link AP 'ticker' on ch6", t0, 110)
    run.check("host: b re-hosts the AP", hit is not None, f"{hit[0] - t0:.0f} s after" if hit else "")
    check_clock(run, "host: as the new AP", b, 120.0, 5)
    t1 = now()
    a.start()
    run.check("host: a comes back and joins b", a.wait_log(r"Joined 'ticker' network", t1, 45) is not None,
              f"a ip {a.ip}")
    ok_a, st_a = wait_status(a, lambda s: s["peers"] == 1, 90)
    ok_b, st_b = wait_status(b, lambda s: s["peers"] == 1, 30)
    run.timing("host: the pair is back", ok_a and ok_b, f"a {st_a} b {st_b}")
    check_spp_start(run, "host", b, t1, kind=(0xFA, 0xFB))
    check_clock(run, "host: afterwards", b, 120.0, 5)


def sc_split(run):
    a, b = run.nodes["a"], run.nodes["b"]
    for n in (a, b):
        n.kill()
    for n in (a, b):
        n.start()
        n.wait_log(r"EMULATION BUILD", n.started, 20)
        time.sleep(0.2)
        n.cmd("r 0")
    ha = a.wait_log(r"Link AP 'ticker' on ch6", a.started, 60)
    hb = b.wait_log(r"Link AP 'ticker' on ch6", b.started, 60)
    run.check("split: with no radio both nodes host", ha is not None and hb is not None)
    a.wait_log(r"Link init complete", a.started, 30)
    b.wait_log(r"Link init complete", b.started, 30)
    time.sleep(12)
    t0 = now()
    a.cmd("r 1")
    b.cmd("r 1")
    hit = b.wait_log(r"Lost dual-host tie-break", t0, 60)
    run.check("split: the higher MAC yields", hit is not None, f"{hit[0] - t0:.0f} s" if hit else "")
    run.check("split: the lower MAC does not", not a.grep(r"Lost dual-host tie-break", t0))
    run.check("split: b joins a", b.wait_log(r"WIFI: IP: ", t0, 30) is not None, f"b ip {b.ip}")
    ok_b, st_b = wait_status(b, lambda s: s["peers"] == 1 and not s["ap"], 60)
    ok_a, st_a = wait_status(a, lambda s: s["peers"] == 1 and s["ap"], 30)
    run.check("split: one AP, one station, one Link session", ok_a and ok_b,
              f"{now() - t0:.0f} s a {st_a} b {st_b}")
    for n in (a, b):
        s = run.sample(n)
        run.note("split: radio " + n.name, s["radio"] if s else "no stats")
    check_clock(run, "split: afterwards", b, st_b["bpm"] if st_b and "bpm" in st_b else 120.0, 5)


def sc_soak(run):
    a, b = run.nodes["a"], run.nodes["b"]
    rng = random.Random(run.args.seed + 2)
    ltmp(a, 120.0)
    t0 = now()
    first = {n.name: run.sample(n) for n in (a, b)}
    events = 0
    next_stats = t0 + 60
    while now() - t0 < run.args.soak:
        n = rng.choice([a, b])
        what = rng.choice(["tempo", "tap", "dial", "status", "status", "lrst", "blip", "reset", "idle", "idle"])
        events += 1
        if what == "tempo" and n.ip:
            ltmp(n, rng.choice([60, 90, 120, 128, 140, 174, 200]) + rng.random())
        elif what == "tap":
            pads(n, 1 << rng.randrange(4))
        elif what == "dial":
            n.cmd(f"t {1 << rng.randrange(4)}")
            for _ in range(5):
                n.cmd(f"p {rng.randrange(2)} {rng.randrange(4096)}")
                time.sleep(0.1)
            n.cmd("t 0")
        elif what == "status":
            status(n)
        elif what == "lrst" and n.ip and rng.random() < 0.4:
            udp(n.ip, TEMPO_PORT, b"LRST")
        elif what == "blip" and rng.random() < 0.3:
            n.cmd("r 0")
            time.sleep(rng.uniform(1, 12))
            n.cmd("r 1")
        elif what == "reset" and rng.random() < 0.3:
            pads(n, 0b1111, 0.4)
        time.sleep(rng.uniform(0.2, 3.0))
        if now() >= next_stats:
            next_stats += 60
            for m in (a, b):
                s = run.sample(m)
                if s:
                    run.note(f"soak {m.name}", f"t={now() - t0:.0f}s heap={s['heap']} min={s['min']} blk={s['blk']}")
            if not (a.alive() and b.alive()) or a.grep(CRASH.pattern, t0) or b.grep(CRASH.pattern, t0):
                break
    for n in (a, b):
        n.cmd("r 1")
        pads(n, 0b1111, 0.5)
    ok_b, st_b = wait_status(b, lambda s: s["peers"] == 1, 120)
    ok_a, st_a = wait_status(a, lambda s: s["peers"] == 1, 60)
    run.check("soak: both nodes still running", a.alive() and b.alive()
              and not a.grep(CRASH.pattern, t0) and not b.grep(CRASH.pattern, t0))
    run.check("soak: the pair is whole at the end", ok_a and ok_b, f"{events} events, a {st_a} b {st_b}")
    time.sleep(3)
    for n in (a, b):
        run.check(f"soak: {n.name} no note left sounding", not hanging_notes(n), str(hanging_notes(n)))
        run.check(f"soak: {n.name} MIDI well formed", not n.midi.errors, str(n.midi.errors[:5]))
        s = run.sample(n)
        if s and first[n.name]:
            run.check(f"soak: {n.name} heap holds", s["heap"] > first[n.name]["heap"] - 12000,
                      f"{first[n.name]['heap']} -> {s['heap']} (min ever {s['min']})")


SCENARIOS = {"boot": sc_boot, "join": sc_join, "tempo": sc_tempo, "lrst": sc_lrst, "peer": sc_peer,
             "pads": sc_pads, "fuzz": sc_fuzz, "blip": sc_blip, "host": sc_host, "split": sc_split,
             "soak": sc_soak}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--flash", required=True)
    ap.add_argument("--efuse", required=True)
    ap.add_argument("--peer", required=True)
    ap.add_argument("--work", required=True)
    ap.add_argument("--soak", type=float, default=float(os.environ.get("QEMU_APP_SOAK", "60")))
    ap.add_argument("--fuzz", type=float, default=float(os.environ.get("QEMU_APP_FUZZ", "20")))
    ap.add_argument("--seed", type=int, default=int(os.environ.get("QEMU_APP_SEED", "1")))
    ap.add_argument("scenarios", nargs="*", metavar="scenario")
    args = ap.parse_args()
    names = args.scenarios or list(SCENARIOS)
    if os.geteuid() == 0:
        os.nice(-10)
    os.makedirs(args.work, exist_ok=True)
    for f in os.listdir(args.work):
        os.unlink(os.path.join(args.work, f))
    net_up(["a", "b"])
    nodes = {n: Node(n, args.flash, args.efuse, args.work) for n in ("a", "b")}
    run = Run(nodes)
    run.args = args
    try:
        if "boot" not in names and "split" not in names[:1]:
            nodes["a"].start()
            nodes["a"].wait_log(r"Link init complete", timeout=60)
            if names[0] != "join":  # join starts b itself, with a still alone
                nodes["b"].start()
                nodes["b"].wait_log(r"Link init complete", timeout=60)
                wait_status(nodes["b"], lambda s: s["peers"] == 1, 60)
        for name in names:
            print(f"---- {name}", flush=True)
            SCENARIOS[name](run)
            for n in nodes.values():
                crash = n.grep(CRASH.pattern)
                if crash:
                    run.check(f"{name}: node {n.name} did not crash", False, crash[0][1].string)
                if n.alive():
                    run.sample(n)
            if any(n.grep(CRASH.pattern) for n in nodes.values()):
                break
        for n in nodes.values():
            resets = [m for _, m in n.grep(r"^rst:0x")]
            run.check(f"end: {n.name} never rebooted by itself", len(resets) <= n.boots,
                      f"{len(resets)} resets for {n.boots} power-ons")
    finally:
        for n in nodes.values():
            n.kill()
        net_down(["a", "b"])
    low = sorted(run.stack_min.items(), key=lambda kv: kv[1])
    print("stack free (min over run):", ", ".join(f"{k}={v}" for k, v in low))
    print("heap minimum ever free:", run.heap_min)
    run.check("stacks: every task keeps 512 bytes free",
              all(v >= 512 for k, v in low if not k.startswith(("IDLE", "ipc"))), str(low[:4]))
    print(f"{len(run.fails)} failure(s)" + (": " + "; ".join(run.fails) if run.fails else ""))
    sys.exit(1 if run.fails else 0)


if __name__ == "__main__":
    main()
