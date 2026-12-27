# link-c: Ableton Link and a MIDI clock for small devices, in portable C

`link-c` lets a small device join an Ableton Link session: Ableton Live, the iOS apps, official
Link peers, the ESP32s in this repository, the ticker's Raspberry Pi, other `link-c` devices.
It shares their tempo and beat grid, and it turns that grid into a correctly timed 24 ppqn MIDI
clock with Start, Continue and Song Position on the bar.

It is one header (`include/link_c.h`) and two C files. It is written from the vendored official
Link 5.0b4 sources (`../link-esp/link`): the same wire format, timings and session rules. It
has:
- no sockets, threads or OS;
- no heap, floating point or 64-bit division;
- about 1.9 KB of RAM per node and 48 B per clock;
- 6.6 KB of code on ESP32 (Xtensa) and 8.0 KB on ESP32-C3 (RISC-V), with no static data.

The firmware hands it UDP datagrams and a microsecond clock. It runs from a bare-metal main loop
(the M-VAVE SMK-37 and FM-1's JieLi AC791N), an RTOS task (ESP32) or a desktop process.

Licence: GPL-2.0-or-later, as Link itself. A firmware that links it is distributed under the GPL.

## What the firmware provides

| Need | How |
|---|---|
| Multicast receive | a UDP socket on 0.0.0.0:20808, joined to 224.76.78.75 (`LC_MCAST_PORT`, `LC_MCAST_IP`) |
| Unicast send and receive | a UDP socket on the device's address and a port of its choosing. Every datagram is sent from it, through the `send` callback |
| Time | a monotonic microsecond clock (int64), passed into each call |
| Timers | call `lc_poll(now)` again by the time it returns (or every few ms) |

Every datagram from either socket goes to `lc_receive()`, with the sender's address and port in
host order. One node is not thread-safe: call it from one task or loop.

```c
static struct lc_node link;
static struct lc_clock clock;

static int send_udp(void *ctx, uint32_t ip, uint16_t port, const uint8_t *p, uint32_t n)
{
    return my_udp_send(MY_PORT, ip, port, p, n);       /* from the unicast socket */
}

void link_start(uint32_t my_ip, uint32_t seed, int64_t now)
{
    lc_init(&link, my_ip, MY_PORT, send_udp, 0 /* ctx */, seed /* e.g. the MAC */, 500000 /* 120 BPM */);
    lc_enable(&link, 1, now);
    lc_clock_init(&clock, 4 /* Start on a 4/4 bar */, LC_CLOCK_ALWAYS | LC_CLOCK_ALL_NOTES_OFF);
}

void on_datagram(uint32_t ip, uint16_t port, const uint8_t *p, uint32_t n, int64_t now)
{
    lc_receive(&link, now, ip, port, p, n);
}

void main_loop_tick(int64_t now)                         /* every 1-2 ms, or when lc_poll's time comes */
{
    lc_poll(&link, now);
    uint32_t changes = lc_changes(&link);
    if ((changes & LC_CHANGED_PEERS) && lc_peers(&link) == 0)
        lc_clock_stop(&clock);                           /* the session left: Stop + All Notes Off */
    if (changes & LC_CHANGED_TIMELINE)
        rearm_clock(now);                                /* the grid moved: re-arm the timer now */
}

void rearm_clock(int64_t now)                            /* also the hardware timer's handler */
{
    struct lc_timeline tl;
    uint8_t out[LC_CLOCK_OUT_MAX];
    int64_t due;
    lc_host_timeline(&link, &tl);
    uint32_t n = lc_clock_run(&clock, &tl, now, out, &due);
    midi_write(out, n);                                  /* F8, FA/FB/FC, F2, CC 123 */
    arm_one_shot_timer(due);
}
```

`lc_clock_start()` asks for Start. It goes out at the next boundary, after a Song Position
Pointer for that beat. Each pulse is scheduled at the session's time for it, never by adding
pulse lengths, so a follower can't drift in tempo. If the grid jumps (another peer forced a beat,
a session join) or the device stalls, the clock re-anchors without a burst. A follower that was
running then gets SPP + Continue at the next boundary. These are the ticker firmware's rules
(`main/link_sync.cpp`, AGENTS.md "Anti-drift invariants"), made portable.

Set the tempo with `lc_set_tempo(&link, lc_mpb_from_bpm_milli(128000), now)`. Read the phase
within a bar with `lc_phase(lc_beat_at(&link, now), 4 * LC_UBEAT)`. Beats count from session
beat 0, so this phase is what official Link's `beatAtTime(t, 4)` gives.

## On an M-VAVE SMK-37 or FM-1 (fm1-base)

fm1-base's platform layer gives an app what `link-c` needs, with `link = false` (fm1-base's own
GPL-3.0-only Link stays out):
- `plat_net_udp_open(20808, rx, ctx)` and `plat_net_udp_open(MY_PORT, rx, ctx)`: two of the
  four UDP ports;
- `plat_net_join(LC_MCAST_IP)`;
- `plat_net_udp_send(MY_PORT, ip, port, p, n)` as the send callback;
- `plat_wifi_addr()` for `lc_init` and `lc_set_address`, `plat_wifi_us()` as the clock;
- `lc_receive` from the `rx` callback (it passes the arrival time);
- `lc_poll` from the main loop.

The clock's deadlines are `plat_wifi_us()` microseconds; a one-shot timer on `plat_ticks24`
(`PLAT_TICKS_PER_US`, 24) can fire them.

Joining the ticker mesh's open `ticker` network needs fm1-base's own Wi-Fi stack to join an open
network. Today it joins WPA2-PSK only (`wc_request` in `device/wifi_own.c` refuses a join without
a password). That is a change to fm1-base, not to this library. A WPA2 network, or any network
with Live on it, works as is.

## On ESP-IDF, Linux and others

- **ESP-IDF:** this directory is an ESP-IDF component (`CMakeLists.txt`). Open the two sockets
  with lwIP and call the library from one task.
- **Linux:** `tools/link_c_peer.c` is a complete driver: sockets, `poll()`,
  `CLOCK_MONOTONIC`.
- **Any other CMake build:** use `add_subdirectory()`.

## How it differs from official Link

- One interface and IPv4 only. Link runs a gateway per interface and also speaks IPv6.
- Fixed tables: `LC_MAX_PEERS` (8) and `LC_MAX_SESSIONS` (4). Peers beyond them aren't seen.
  Both can be overridden at compile time.
- One measurement at a time. Link measures every session at once.
- A measurement fails after `LC_MEAS_RETRIES` (12) pings unanswered in a row, 250 ms apart.
  Link allows 5 in total at 50 ms, which a lossy radio exhausts before the 100 data points:
  the host witness joins at 20% loss. It also fails after `LC_MEAS_PONGS` (204) pongs without
  completing, so a peer whose pongs carry no usable time can't hold the measurement.
- A full session table drops a session whose peers have all gone. A due re-measurement of the
  own session goes before other sessions, since there is only one measurement.
- The node id mixes the seed with the time of `lc_enable`, and a founder that finds a peer
  already in its new session (from before a reboot) takes another id.
- A beat past 2^51 micro-beats isn't carried into a newly founded session: official Link
  rejects values past 2^52.
- Start/stop sync works when enabled. Link Audio and arrangement timelines are not
  implemented; peers that use them still join.
- The beat API is the session's (`lc_beat_at`), not a per-app client timeline. Its phase is the
  same.

## Tests

| Witness | What it shows |
|---|---|
| `tools/link-c-witness.sh` (CI host-witness) | `tools/link_c_test.c` under ASan + UBSan (38 checks): the alive message byte-identical to official Link 5.0b4's golden output; arithmetic against 128-bit references; three nodes with clocks seconds apart join one session (the oldest wins); tempo, re-measurement, partition and heal, ByeBye, 20% loss with 4 ms jitter, start/stop sync, 300,000 malformed datagrams, hostile values and floods, a rebooted founder; the clock: 2880 pulses a minute each within 29 µs of exact, Start on the bar after SPP, tempo change, jumps both ways, stall, Stop. Then clang `-Weverything` for rv32imc. Then the library beside official Link on the runner: phase median +0.001 ms (5-95% within ±0.02 ms), tempo both ways. |
| `tools/link-c-target-witness.sh` (CI qemu-link-witness) | Xtensa and RISC-V builds need no 64-bit division or floating-point helper; code size. |
| `tools/qemu-link-mesh-witness.sh` (CI) | Five peers from four implementations (two emulated ESP32s, official Link, `link-c`, fm1-base's port) see each other, agree on phase and follow a tempo from any of them. |
