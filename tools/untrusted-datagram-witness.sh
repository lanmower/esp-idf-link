#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/.." && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

python3 "$here/untrusted-datagram-parity.py" "$root"

g++ -std=c++17 -Wall -Wextra -Werror -Wno-multichar -O1 -g \
  -fsanitize=address,undefined,float-cast-overflow -fno-sanitize-recover=all \
  -I"$here" \
  -I"$root/main" \
  -I"$root/components/link-esp/link/include" \
  -I"$root/components/espressif__asio/asio/asio/include" \
  -o "$tmp/untrusted_datagram_witness" \
  "$here/untrusted-datagram-witness.cpp"
"$tmp/untrusted_datagram_witness"
