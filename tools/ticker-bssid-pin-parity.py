#!/usr/bin/env python3
import os
import sys

root = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
PATHS = (
    "main/ticker_join.h",
    "main/wifi_config.cpp",
    "main/wifi_config.h",
    "main/main.cpp",
    ".github/workflows/build.yml",
    "docs/PENDING_VALIDATION.md",
)

LEGACY_WIFI_CPP = """#include "main.h"
esp_err_t wifi_connect_sta(const char* ssid, const char* password) {
    return esp_wifi_connect();
}
"""

LEGACY_MAIN_CPP = """wifi_connect_sta("ticker", "");
wifi_connect_sta("ticker", "");
"""

def read(path):
    full = os.path.join(root, path)
    return open(full, encoding="utf-8", errors="replace").read() if os.path.exists(full) else ""

def check(files):
    hdr = files.get("main/ticker_join.h", "")
    wcpp = files.get("main/wifi_config.cpp", "")
    wh = files.get("main/wifi_config.h", "")
    mainc = files.get("main/main.cpp", "")
    yml = files.get(".github/workflows/build.yml", "")
    pending = files.get("docs/PENDING_VALIDATION.md", "")
    failures = []
    if "inline int ticker_elect_lowest(" not in hdr:
        failures.append("ticker_join.h has no lowest-BSSID election")
    if "inline TickerStaPin ticker_sta_pin(" not in hdr:
        failures.append("ticker_join.h has no BSSID join pin")
    if '#include "ticker_join.h"' not in wcpp:
        failures.append("wifi_config.cpp does not include ticker_join.h")
    if "ticker_elect_lowest(seen" not in wcpp:
        failures.append("wifi_scan_best_bssid does not elect through ticker_elect_lowest")
    if "ticker_sta_pin(elected_bssid)" not in wcpp or "cfg.sta.bssid_set = pin.set;" not in wcpp:
        failures.append("wifi_connect_sta does not pin the elected BSSID")
    if 'wifi_connect_sta(ssid, "", best);' not in wcpp:
        failures.append("AP-yield join does not pass its elected BSSID")
    if "const uint8_t* elected_bssid);" not in wh:
        failures.append("wifi_config.h declares wifi_connect_sta without the elected BSSID")
    if 'wifi_connect_sta("ticker", "", bssid);' not in mainc:
        failures.append("hold join does not pass its elected BSSID")
    if 'wifi_connect_sta("ticker", "", best_bssid);' not in mainc:
        failures.append("boot join does not pass its elected BSSID")
    if 'wifi_connect_sta("ticker", "");' in mainc:
        failures.append("an unpinned ticker join remains in main.cpp")
    if 'wifi_connect_sta(ssid, "");' in wcpp:
        failures.append("an unpinned ticker join remains in wifi_config.cpp")
    if "ticker-bssid-pin-witness.sh" not in yml:
        failures.append("CI does not run the ticker BSSID pin witness")
    if "ticker-bssid-pin" not in pending:
        failures.append("docs/PENDING_VALIDATION.md has no ticker BSSID pin line")
    return failures

files = {p: read(p) for p in PATHS}
failures = check(files)
legacy = dict(files)
legacy["main/wifi_config.cpp"] = LEGACY_WIFI_CPP
legacy["main/main.cpp"] = LEGACY_MAIN_CPP
legacy_failures = check(legacy)
if not legacy_failures:
    failures.append("parity guard does not reject the legacy unpinned source")

for line in failures:
    print("PARITY FAIL: " + line)
if failures:
    sys.exit(1)
print("TICKER BSSID PIN PARITY: PASS (legacy source rejected: %d failures)" % len(legacy_failures))
