#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/.." && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

python3 "$here/ticker-bssid-pin-parity.py" "$root"

g++ -std=c++17 -Wall -Wextra -Werror -O1 -I"$root/main" -o "$tmp/witness" \
    "$here/ticker-bssid-pin-witness.cpp"
"$tmp/witness" > "$tmp/out.txt"
cat "$tmp/out.txt"
python3 - "$tmp/out.txt" <<'PY'
import sys
text = open(sys.argv[1], encoding="utf-8").read()
if "TICKER BSSID PIN WITNESS: PASS" not in text or "FAIL " in text:
    raise SystemExit("ticker BSSID pin witness: missing PASS line or a check failed")
PY
