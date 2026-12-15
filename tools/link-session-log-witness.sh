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
needles = [
    "measure start session=%s current=%s heap=%u",
    "measure complete session=%s current=%s gdiff_us=%lld heap=%u",
    "measure fail session=%s current=%s heap=%u",
    "measure fail lwip session=%s on_mem=%d",
    "measure fail pools seq=%u",
    "measure fail send seq=%u giveup_errno=%u",
    "measure fail dump seq=%u",
    "measure fail pingpong session=%s ping_tx=%u",
]
for needle in needles:
    if needle not in wifi:
        raise SystemExit("PARITY FAIL: main/wifi_config.cpp lacks " + needle)
print("PARITY OK: ESP hook formats match the witness events")
PY

for hook in 1 0; do
  g++ -std=c++17 -Wall -Wextra -Werror -Wno-multichar -O1 \
    -DLINK_SESS_HOOK="${hook}" \
    -I"$here" \
    -I"$root/components/link-esp/link/include" \
    -I"$root/components/espressif__asio/asio/asio/include" \
    -o "$tmp/witness-$hook" \
    "$here/link-session-log-witness.cpp"
  "$tmp/witness-$hook" > "$tmp/out-$hook.txt"
  cat "$tmp/out-$hook.txt"
  grep -q "LINK SESSION LOG WITNESS: PASS" "$tmp/out-$hook.txt"
done
echo "LINK SESSION LOG WITNESS: PASS (hook on and hook compiled out)"
