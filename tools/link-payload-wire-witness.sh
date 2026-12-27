#!/usr/bin/env bash
# The vendored toPayload(PeerState) must put the same bytes on the wire as upstream
# Link-5.0b4. GOLDEN is the output of tools/link-payload-wire-witness.cpp built against an
# unpatched Link-5.0b4 include tree; regenerate it the same way on a Link bump.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/.." && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "${tmp}"' EXIT

cat > "$tmp/golden.txt" <<'GOLDEN'
v4-noaudio n=119 used=87 746d6c6e00000018000000000007a1200000000000bebc20000000003ade68b17365737300000008414243444546474873747374000000110100000000003d090000000000000030396d657034000000060a000002d3820000000000000000000000000000000000000000000000000000000000000000
v4-audio n=125 used=101 746d6c6e00000018000000000007a1200000000000bebc20000000003ade68b17365737300000008414243444546474873747374000000110100000000003d090000000000000030396d65703400000006c0a8040104d26165703400000006c0a8040203e7000000000000000000000000000000000000000000000000
v6 n=149 used=125 746d6c6e00000018000000000007a1200000000000bebc20000000003ade68b17365737300000008414243444546474873747374000000110100000000003d090000000000000030396d657036000000120000000000000000000000000000000100076165703600000012000000000000000000000000000000010008000000000000000000000000000000000000000000000000
mcast 224.76.78.75:20808
GOLDEN

g++ -std=c++17 -Wall -Wextra -Werror -Wno-multichar -O1 -DLINK_PLATFORM_LINUX=1 \
  -I"$root/components/link-esp/link/include" \
  -I"$root/components/espressif__asio/asio/asio/include" \
  -o "$tmp/link_payload_wire_witness" \
  "$here/link-payload-wire-witness.cpp" -pthread
"$tmp/link_payload_wire_witness" > "$tmp/out.txt"
if diff -u "$tmp/golden.txt" "$tmp/out.txt"; then
  echo "LINK PAYLOAD WIRE WITNESS: PASS ($(wc -l < "$tmp/out.txt") lines identical to Link-5.0b4)"
else
  echo "LINK PAYLOAD WIRE WITNESS: FAIL"
  exit 1
fi
