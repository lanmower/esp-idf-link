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

## Devices that cannot run ESP-IDF (for example the M-VAVE SMK-37)

This component needs an ESP32 running ESP-IDF. Its UDP/IP and timing layers do not run
elsewhere. M-VAVE does not publish which controller the SMK-37 uses. Adafruit's FM-1
flasher guide says the related M-VAVE FM-1 uses a JieLi AC791N. There are two routes:

1. **Bridge (works today).** An ESP32 runs `examples/minimal` and the keyboard follows
   its clock. Set the keyboard to external clock. `midi_out()` carries the bytes:
   - UART MIDI to a DIN or TRS MIDI input, as the example does now.
   - USB host MIDI from an ESP32-S2, S3 or P4 (USB OTG) to a USB-only keyboard. Not
     written yet.
   - A BLE MIDI central. Not written yet.

   Keep `midi_out()` non-blocking. It runs in the esp_timer task, and a blocked write
   delays every later pulse.
2. **Native.** Port Link's platform layer to the device's own SDK. Link is header-only
   C++ that needs exceptions, plus an Asio-capable socket layer (UDP, IPv4 multicast
   join, non-blocking sockets with select). Use `link/include/ableton/platforms/esp32/`
   as the template:
   - `Clock.hpp`: monotonic microseconds.
   - `Random.hpp`
   - `ScanIpIfAddrs.hpp`: the interface addresses.
   - `Context.hpp`: the network task.
   - `LockFreeCallbackDispatcher.hpp`: app-thread commits.
   - `Hooks.hpp`: the tunables.

   Budget for the figures above. A device with no IP stack (BLE or USB only) cannot join
   Link natively, because Link is UDP/IP. It needs the bridge.
