#!/usr/bin/env bash
# link-c (components/link-c) on this host:
#   1. tools/link_c_test.c under ASan + UBSan: wire bytes against official Link's golden output, arithmetic
#      against 128-bit references, nodes on a simulated network, the MIDI clock under a simulated timer;
#   2. clang -Weverything, freestanding, for rv32imc: builds clean and needs only memcpy / memset / memcmp;
#   3. tools/link_c_pair.py: the library and a desktop build of official Link on this host's address agree on
#      peers, phase and tempo both ways.
# The embedded cross-compile check is tools/link-c-target-witness.sh (in the ESP-IDF image).
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/.." && pwd)"
lib="$root/components/link-c"
out="${LINK_C_WITNESS_OUT:-$(mktemp -d)}"
mkdir -p "$out"
fail=0

cc -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all \
  -I"$lib/include" -o "$out/link_c_test" "$here/link_c_test.c" "$lib/link_c.c" "$lib/link_c_clock.c"
"$out/link_c_test" || fail=1

if command -v clang >/dev/null 2>&1; then
  mkdir -p "$out/stub"
  printf '#include <stddef.h>\nvoid *memcpy(void *, const void *, size_t);\nvoid *memset(void *, int, size_t);\nint memcmp(const void *, const void *, size_t);\n' \
    > "$out/stub/string.h"
  objs=()
  for f in link_c link_c_clock; do
    clang --target=riscv32-unknown-elf -march=rv32imc -std=c99 -Os -ffreestanding -Weverything -Werror \
      -Wno-padded -Wno-declaration-after-statement -Wno-unsafe-buffer-usage -Wno-switch-default \
      -isystem "$out/stub" -I"$lib/include" -c "$lib/$f.c" -o "$out/clang-$f.o"
    objs+=("$out/clang-$f.o")
  done
  nm_tool="$(command -v llvm-nm || ls /usr/bin/llvm-nm-* 2>/dev/null | head -1 || true)"
  if [ -n "$nm_tool" ]; then
    defined="$("$nm_tool" --defined-only "${objs[@]}" | awk 'NF == 3 {print $3}' | sort -u)"
    undef="$("$nm_tool" -u "${objs[@]}" | awk 'NF == 2 {print $2}' | sort -u | grep -vxF "$defined" | tr '\n' ' ')"
    bad="$(printf '%s\n' $undef | grep -Ev '^(memcpy|memset|memcmp)$' || true)"
    if [ -z "$bad" ]; then
      echo "PASS clang -Weverything, rv32imc freestanding: needs only ${undef% }"
    else
      echo "FAIL clang rv32imc needs: $bad"; fail=1
    fi
  else
    echo "PASS clang -Weverything, rv32imc freestanding: builds clean (no llvm-nm to list its symbols)"
  fi
else
  echo "SKIP clang not installed"
fi

ip="${LINK_C_PAIR_IP:-$(ip -4 route get 1.1.1.1 2>/dev/null | sed -n 's/.* src \([0-9.]*\).*/\1/p' || true)}"
[ -n "$ip" ] || ip="$(hostname -I | awk '{print $1}')"
cc -std=c11 -O2 -Wall -Wextra -Werror -I"$lib/include" -o "$out/link_c_peer" \
  "$here/link_c_peer.c" "$lib/link_c.c" "$lib/link_c_clock.c"
c++ -std=c++17 -O2 -Wall -Wextra -Werror -Wno-multichar -DLINK_PLATFORM_LINUX=1 \
  -I"$root/components/link-esp/link/include" -I"$root/components/espressif__asio/asio/asio/include" \
  -o "$out/link_host_peer" "$here/link_host_peer.cpp" -pthread
python3 "$here/link_c_pair.py" "$out/link_c_peer" "$out/link_host_peer" "$ip" "$out/pair" || fail=1

if [ "$fail" = 0 ]; then echo "LINK-C WITNESS: ALL PASS"; else echo "LINK-C WITNESS: FAIL"; exit 1; fi
