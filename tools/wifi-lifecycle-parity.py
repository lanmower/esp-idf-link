#!/usr/bin/env python3
import os
import re
import sys

root = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
path = os.path.join(root, "main", "wifi_config.cpp")
wifi = open(path, encoding="utf-8", errors="replace").read()


def body(signature):
    start = wifi.find(signature)
    if start < 0:
        return ""
    end = wifi.find("\n}\n", start)
    return wifi[start:end]


failures = []
if "g_ap_stas.remember(ip)" not in wifi:
    failures.append("station addresses are not kept in ApStaTable")

relay = body("void wifi_start_link_relay() {")
if "const_cast<TaskHandle_t*>(&g_relay_task)" not in relay or re.search(r"g_relay_task = relay_task", relay):
    failures.append("relay handle is stored after the task can already have exited")

supervisor = body("static void wifi_supervisor_task(void* arg) {")
cleared = supervisor.find("g_ap_active = false;")
closed = supervisor.find("wifi_close_link_forward();")
if cleared < 0 or closed < 0 or cleared > closed:
    failures.append("forward socket is closed while the send hook can still reopen it")

for failure in failures:
    print("PARITY FAIL: " + failure)
if failures:
    sys.exit(1)
print("wifi lifecycle parity: PASS")
