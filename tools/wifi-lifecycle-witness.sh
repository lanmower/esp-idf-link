#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/.." && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

python3 "$here/wifi-lifecycle-parity.py" "$root"

g++ -std=c++17 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all \
  -I"$root/main" -o "$tmp/wifi_lifecycle_witness" "$here/wifi-lifecycle-witness.cpp"
"$tmp/wifi_lifecycle_witness" > "$tmp/out.txt" || { cat "$tmp/out.txt"; exit 1; }
grep -v "the newest station is remembered" "$tmp/out.txt"
