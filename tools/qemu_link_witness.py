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

Usage: qemu_link_witness.py <flash.bin> <efuse.bin> <workdir>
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
    def __init__(self, name, node_id, flash, efuse, local_port, remote_port, workdir):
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
            "-nic",
            f"socket,model=open_eth,udp=127.0.0.1:{remote_port},localaddr=127.0.0.1:{local_port}",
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


def main():
    flash, efuse, workdir = sys.argv[1:4]
    os.makedirs(workdir, exist_ok=True)
    images = {}
    for name in ("a", "b"):
        images[name] = (os.path.join(workdir, f"flash-{name}.bin"),
                        os.path.join(workdir, f"efuse-{name}.bin"))
        shutil.copyfile(flash, images[name][0])
        shutil.copyfile(efuse, images[name][1])

    a = Node("a", 11, *images["a"], 47011, 47012, workdir)
    b = Node("b", 12, *images["b"], 47012, 47011, workdir)
    nodes = (a, b)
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

    ok = all(results)
    print(f"QEMU LINK WITNESS: {'PASS' if ok else 'FAIL'} ({sum(results)}/{len(results)})")
    if not ok:
        for n in nodes:
            print(f"--- tail of node {n.name}")
            for stamp, line in n.lines[-40:]:
                print(f"{stamp:8.3f} {line}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
