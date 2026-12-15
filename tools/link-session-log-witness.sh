#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/.." && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "${tmp}"' EXIT

python3 - "$root" <<'PY'
import sys
root = sys.argv[1]
wifi = open(root + "/main/wifi_config.cpp", encoding="utf-8").read()
for event in ("measure start", "measure complete", "measure fail"):
    needle = "LINK_SESS\", \"" + event
    if event == "measure complete":
        needle = "\"measure complete session=%s current=%s gdiff_us=%lld heap=%u\""
    elif event == "measure start":
        needle = "\"measure start session=%s current=%s heap=%u\""
    else:
        needle = "\"measure fail session=%s current=%s heap=%u\""
    if needle not in wifi:
        raise SystemExit("PARITY FAIL: main/wifi_config.cpp lacks " + needle)
print("PARITY OK: ESP hook formats match the witness events")
PY

g++ -std=c++17 -Wall -Wextra -Werror -Wno-multichar -O1 \
  -I"$here" \
  -I"$root/components/link-esp/link/include" \
  -I"$root/components/espressif__asio/asio/asio/include" \
  -o "$tmp/link_session_log_witness" \
  "$here/link-session-log-witness.cpp"
"$tmp/link_session_log_witness" > "$tmp/out.txt"
cat "$tmp/out.txt"
grep -q "LINK SESSION LOG WITNESS: PASS" "$tmp/out.txt"
