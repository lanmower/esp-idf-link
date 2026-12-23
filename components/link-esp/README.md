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

## Kconfig (menu "Ableton Link")

- Task affinity, stacks and priorities for the network task and the dispatcher.
- `LINK_ESP_SEND_HOOK`: Link calls the app's `wifi_link_multicast_forward()` after every
  send, and `wifi_link_send_backoff()` between retries. The ticker SoftAP relay needs this.
- `LINK_ESP_DIAG_HOOKS`: per-packet `wifi_link_*` tallies and `g_link_*` counters, all
  defined by the app. When off, the calls are not compiled at all.

Both are off by default. Every seam is declared in `link/include/ableton/platforms/esp32/Hooks.hpp`.

## Using it from another firmware

See `examples/minimal/` for the smallest app that joins a Link session and emits
24 ppqn MIDI clock from a hardware-timed callback.
