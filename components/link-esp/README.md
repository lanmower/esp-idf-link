# link-esp

ESP-IDF component for [Ableton Link](https://github.com/Ableton/link), tuned for small,
timing-sensitive devices. Any ESP-IDF app can use it: add the component, `REQUIRES link-esp`,
and construct `ableton::Link`. You don't need to define any hooks.

## What `link/` is

`link/` is upstream **Link 5.0b4** (`Link-5.0b4` tag): its headers, CMake helpers and
licences, with a small ESP patch set. It is plain files, not a submodule. Do not re-clone it
or run `git submodule update` against it: that drops the patches and still compiles.

To bump Link, regenerate the tree with the script. Do not merge by hand:

```bash
git clone https://github.com/Ableton/link /tmp/link && mkdir /tmp/up
git -C /tmp/link archive <tag> | tar -x -C /tmp/up
python3 tools/link-transpose.py /tmp/up .
```

Each patch is an exact-text replacement that must match once, so a bump that moves
patched code fails in the script, not silently on the device. Three ESP32 platform files
are owned here and carried across bumps: `platforms/esp32/Hooks.hpp`, `Context.hpp` and
`LockFreeCallbackDispatcher.hpp`.

## ESP behaviour (vs upstream)

| Area | Upstream | Here |
|---|---|---|
| Link network task | `io_context::run()` | same, plus concurrency hint 1, a handler exception no longer kills the task, Kconfig stack, priority and core |
| Callback dispatcher (app thread to Link) | condvar under `try_lock()`; a contended signal waits out the fallback period | FreeRTOS task notification; never lost, safe from an ISR, clean stop |
| Timers | `asio::system_timer` (wall clock) | `asio::steady_timer` (immune to SNTP or `settimeofday` steps) |
| `send_to()` | one attempt | up to `LINK_ESP_SEND_ATTEMPTS` (lwIP ENOMEM is transient) |
| Session measurement | 5 retries x 50 ms | `LINK_ESP_MEASUREMENT_RETRIES` x `LINK_ESP_MEASUREMENT_RETRY_MS` (12 x 250 ms) |
| Interface scan | every up netif | skips netifs without an address |
| Gateway init failure | silent (null log) | `ESP_LOGE("LINK_GW", ...)` |
| Beat/tempo to int64 | `llround` | truncation (the ticker host witnesses mirror it) |
| Announcement payload | nested `Payload` built by value: 3200 B of Link task stack | a view that writes the same bytes one entry at a time (`tools/link-payload-wire-witness.sh` holds upstream's bytes) |
| Multicast address | `224.76.78.75` parsed from a string on every send | a constant |
| Link task stack | (platform default) | 8192 B; 6144 B overflowed under 5.0b4 in the QEMU witness |

## Kconfig (menu "Ableton Link")

- Task affinity, stacks and priorities for the network task and the dispatcher.
- `LINK_ESP_SEND_HOOK`: Link calls the app's `wifi_link_multicast_forward()` after every
  send, and `wifi_link_send_backoff()` between retries. The ticker SoftAP relay needs this.
- `LINK_ESP_DIAG_HOOKS`: per-packet `wifi_link_*` tallies and `g_link_*` counters, all
  defined by the app. When off, the calls are not compiled at all.

Both are off by default. Every seam is declared in `link/include/ableton/platforms/esp32/Hooks.hpp`.

## Using it from another firmware

`examples/minimal/` is the smallest app that joins a Link session and drives a MIDI
clock follower. An esp_timer one-shot is armed at `timeAtBeat()` of the next 24 ppqn
pulse, never derived from a periodic tick. MIDI Start goes out once, with the first pulse
on a Link bar line. `midi_out()` is the only device-specific function. It writes
31250-baud UART MIDI by default (`CONFIG_LINK_MINIMAL_MIDI_UART`, TX GPIO 17).

`tools/qemu-link-witness.sh` builds the example and runs two emulated ESP32 nodes. It
checks discovery, a tempo commit crossing nodes, peer loss and rejoin, the clock rate,
and Start on a bar line. CI runs it in the pinned IDF image.

Measured on ESP32 with IDF 6.2, Link 5.0b4:

| | |
|---|---|
| Example image (Ethernet, no Wi-Fi) | 519,808 B |
| Heap free, joined with one peer (QEMU) | about 231 KB |
| Link task stack used | about 5.8 KB of 8192 (2368 B never touched) |
| Ticker firmware image | 1,141,705 B (1,313,133 B on Link 3.0.3, mostly a `std::stringstream` no longer linked) |

`tools/qemu-link-mesh-witness.sh` (root, iproute2, docker; CI job
`qemu-link-mesh-witness`) puts five Link peers from four implementations on one bridge:
- two emulated ESP32s running this component;
- a desktop build of official Link (`tools/link_host_peer.cpp`);
- `components/link-c`, this repository's portable C Link library for small devices
  (`tools/link_c_peer.c`);
- fm1-base's C port of Link, the code an SMK-37 or FM-1 runs (`tools/fm1_link_peer.c`
  drives `link/link.c`, fetched at a pinned commit, never vendored).

Each must see the other four. Each one's beat phase must match the desktop peer's at the
same moment. A tempo committed by the desktop, by an ESP32, by link-c or by fm1-base must
reach every other peer. Measured: joined in 1.8-4.0 s; ESP32 phase within 2-3 ms median
(6 ms worst) at 120 BPM, an upper bound because it includes the emulated UART delay; link-c
and fm1-base within 0.1 ms. Without the emulators, link-c and official Link on one host
agree within ±0.02 ms (5-95%), and fm1-base within ±0.12 ms. `FM1_BASE_COMMIT=none` leaves
fm1-base out.

## Many devices in one session

Link has no master. Every device that joins the same network shares one tempo and one beat
grid: ESP32s running this component, other Link firmware, Ableton Live, phone apps, the
ticker's Raspberry Pi. To keep them in sync:

- **Same network, multicast delivered.** Discovery is UDP multicast to 224.76.78.75:20808.
  Measurement is unicast ping/pong. An access point or bridge that drops multicast, or
  filters frames between its ports, splits the session. Docker's iptables FORWARD DROP
  on a bridge did exactly that in the mesh witness.
- **Same quantum for bar alignment.** Link aligns phase modulo each peer's own quantum.
  Devices that should agree on bar lines use the same quantum: 16 in the ticker mesh, 4
  in the example.
- **Who sets the tempo.** Any peer may commit a tempo, and every peer follows. A device
  that commits only on an explicit user action, as the ticker does, never fights the others.
- **One clock per follower.** Each device emits its own MIDI clock from the shared
  timeline. Don't chain MIDI clock between Link devices, because each hop adds a
  follower's lag.

## The M-VAVE SMK-37: native Link over Wi-Fi, or a bridge

The SMK-37 (Pro, Elite, MKE-P37) uses the same JieLi AC791N (WL82) as the M-VAVE FM-1, with
1 MiB of flash. genkigenki's [fm1-to-smk37](https://github.com/genkigenki/fm1-to-smk37) kit
verified this on an SMK-37 Pro; for the Elite it is inferred. This component (ESP-IDF, Asio,
C++ exceptions) does not run on that chip. Two routes:

1. **Native, on the FM-1 open-firmware stack.**
   [fm1-base](https://github.com/charlesvestal/fm1-base) (MPL-2.0, on
   [felucca-bsp](https://github.com/hugelton/felucca-bsp)) brings Wi-Fi to the AC791N in two
   ways:
   - JieLi's AC79 SDK libraries, with lwIP 2.1.3.
   - Its own small stack, `wifi_stack = "own"`: a WPA2-PSK station plus an AP mode, with
     ARP, DHCP, IGMP and UDP, and no TCP.

   For Link it can use `components/link-c` (GPL-2.0-or-later, README there): no sockets,
   threads, heap, floating point or 64-bit division, about 7 KB of code and 1.9 KB of RAM,
   plus a 24 ppqn clock with Start/SPP on the bar. fm1-base's platform layer gives it what
   it needs (two UDP ports, the multicast join, its address and a microsecond clock). fm1-base
   also ships its own C port of Link (`link/`, GPL-3.0-only for the whole firmware), which
   joins this mesh too. What's missing for an SMK-37 Link firmware:
   - felucca-bsp lists the SMK-37 Elite as "Planned. Not started."
   - The SMK-37 board layer (key matrix, analog inputs, display, pad LEDs, flash map)
     comes from the fm1-to-smk37 kit, and the Felucca `smk37` branch is its reference.
   - No source says whether the SMK-37's Wi-Fi RF path works.
   - fm1-base's own stack joins only WPA2-PSK (CCMP) networks. It lists open networks
     (`wifi/wifi_nets.c`), but `wc_request` in `device/wifi_own.c` refuses a join without
     a password. The ticker SSID is open, so joining the ticker mesh needs open-network
     support there, or a WPA2 SSID on both the ticker and aloopprime sides.
   - fm1-base's Link counts the phase from session beat 0 (`lk_phase(lk_beat_at(t), q)`),
     as official Link's `beatAtTime(t, q)` does. It keeps 8 peers (`LK_PEERS`).
   - [fm1-emu](https://github.com/joakimeriksson/fm1-emu) (MIT) emulates the SMK-37
     panel, but not networking or MIDI out.

2. **Bridge (works today).** An ESP32 runs `examples/minimal` and the keyboard follows its
   MIDI clock. Set the keyboard to external clock. The SMK-37 Pro and Elite have no DIN
   MIDI input, so a bridge reaches them through one of these:
   - USB host MIDI from an ESP32-S2, S3 or P4. Not written yet.
   - A BLE MIDI central. Not written yet.

   Keep `midi_out()` non-blocking. It runs in the esp_timer task.

Porting this component's own platform layer to another chip with an IP stack: use
`link/include/ableton/platforms/esp32/` as the template:
- `Clock.hpp`: monotonic microseconds.
- `Random.hpp`
- `ScanIpIfAddrs.hpp`: the interface addresses.
- `Context.hpp`: the network task.
- `LockFreeCallbackDispatcher.hpp`
- `Hooks.hpp`

Link itself needs exceptions and an Asio-capable socket layer.
