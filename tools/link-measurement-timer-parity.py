#!/usr/bin/env python3
"""Source parity for the vendored Link's ESP timing layer (Link 5.0b4 fork).

Guards the invariants the ESP fork depends on, so an upstream bump or a stray edit that
drops one fails CI instead of the device:
  - every Link timer runs on a steady clock (asio::steady_timer), never system_clock;
  - session measurement pings retry every 250 ms, 12 times, by default;
  - the ESP Link task is event-driven (io_context::run()), not a timer-ISR poll loop;
  - the ESP callback dispatcher uses FreeRTOS task notifications.
"""
import os
import re
import sys

root = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
inc = os.path.join(root, "components/link-esp/link/include/ableton")


def read(rel):
    path = os.path.join(inc, rel)
    return open(path, encoding="utf-8").read() if os.path.exists(path) else ""


timer = read("platforms/asio/AsioTimer.hpp")
wrapper = read("platforms/asio/AsioWrapper.hpp")
peer = read("discovery/PeerGateway.hpp")
measurement = read("link/Measurement.hpp")
hooks = read("platforms/esp32/Hooks.hpp")
context = read("platforms/esp32/Context.hpp")
dispatcher = read("platforms/esp32/LockFreeCallbackDispatcher.hpp")
kconfig_path = os.path.join(root, "components/link-esp/Kconfig")
kconfig = open(kconfig_path, encoding="utf-8").read() if os.path.exists(kconfig_path) else ""

failures = []


def need(cond, msg):
    if not cond:
        failures.append(msg)


need("using TimePoint = std::chrono::steady_clock::time_point;" in timer,
     "AsioTimer TimePoint is not steady_clock")
need("std::chrono::steady_clock::now()" in timer, "AsioTimer now() is not steady_clock::now()")
need("::asio::steady_timer" in timer, "AsioTimer does not wrap asio::steady_timer")
need(re.search(r"(?<!boost)::asio::system_timer", timer) is None,
     "AsioTimer still uses asio::system_timer")
need("#include <asio/steady_timer.hpp>" in wrapper, "AsioWrapper does not include steady_timer")
need("typename Timer::TimePoint" in peer, "PeerGateway peer timeout does not use Timer::TimePoint")
need("std::chrono::system_clock::time_point" not in peer,
     "PeerGateway still uses system_clock::time_point")
need("mTimer.expires_from_now(std::chrono::milliseconds(LINK_ESP_MEASUREMENT_RETRY_MS));" in measurement,
     "Measurement ping timer is not LINK_ESP_MEASUREMENT_RETRY_MS")
need("kNumberMeasurements = LINK_ESP_MEASUREMENT_RETRIES;" in measurement,
     "Measurement retry count is not LINK_ESP_MEASUREMENT_RETRIES")
need(re.search(r"#define LINK_ESP_MEASUREMENT_RETRY_MS 250\b", hooks),
     "Hooks.hpp default retry interval is not 250 ms")
need(re.search(r"#define LINK_ESP_MEASUREMENT_RETRIES 12\b", hooks),
     "Hooks.hpp default retry count is not 12")
need(re.search(r"config LINK_ESP_MEASUREMENT_RETRY_MS\n(?:.*\n)*?\s+default 250\n", kconfig),
     "Kconfig default retry interval is not 250 ms")
need(re.search(r"config LINK_ESP_MEASUREMENT_RETRIES\n(?:.*\n)*?\s+default 12\n", kconfig),
     "Kconfig default retry count is not 12")
need("mpService->run();" in context, "ESP Link task does not block in io_context::run()")
need("poll_one" not in context and "gptimer" not in context,
     "ESP Link task still polls from a timer interrupt")
need("xTaskNotifyGive(" in dispatcher and "condition_variable" not in dispatcher,
     "ESP callback dispatcher does not use task notifications")

for line in failures:
    print("PARITY FAIL: " + line)
if failures:
    sys.exit(1)
print("LINK MEASUREMENT TIMER PARITY: PASS")
