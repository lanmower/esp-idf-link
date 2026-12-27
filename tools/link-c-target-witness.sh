#!/usr/bin/env bash
# link-c on 32-bit embedded targets: compiles components/link-c with the ESP-IDF image's cross compilers (Xtensa
# for ESP32, RISC-V rv32imc for ESP32-C3: no 64-bit divide instruction, like the JieLi AC791N's pi32v2) and
# fails if the objects need a 64-bit division or floating-point helper (__divdi3, __udivdi3, __moddi3,
# __umoddi3, __adddf3, __floatdisf, ...) or anything but memcpy / memset / memcmp. Prints the code and data size.
# Runs inside the pinned ESP-IDF image (tools/qemu-link-witness.sh's docker run, or any shell with the toolchains).
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
lib="$here/../components/link-c"
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
fail=0
for cc in xtensa-esp32-elf-gcc riscv32-esp-elf-gcc; do
  if ! command -v "$cc" >/dev/null 2>&1; then
    echo "FAIL $cc not found"; fail=1; continue
  fi
  arch=""
  [ "$cc" = riscv32-esp-elf-gcc ] && arch="-march=rv32imc_zicsr -mabi=ilp32"
  objs=()
  for src in link_c.c link_c_clock.c; do
    # shellcheck disable=SC2086
    "$cc" $arch -std=c99 -Os -ffunction-sections -fdata-sections -Wall -Wextra -Werror \
      -I"$lib/include" -c "$lib/$src" -o "$out/${cc}-${src%.c}.o"
    objs+=("$out/${cc}-${src%.c}.o")
  done
  nm="${cc%gcc}nm"
  size="${cc%gcc}size"
  # one relocatable object, so calls between the library's own files are resolved
  "${cc%gcc}ld" -r -o "$out/${cc}-all.o" "${objs[@]}"
  undef="$("$nm" -u "$out/${cc}-all.o" | awk 'NF {print $NF}' | sort -u | tr '\n' ' ')"
  # memcpy / memset / memcmp, and GCC's byte-swap helper on cores without a byte-swap instruction
  # shellcheck disable=SC2086
  bad="$(printf '%s\n' $undef | grep -Ev '^(memcpy|memset|memcmp|__bswapsi2|__bswapdi2)$' || true)"
  text=0; data=0
  while read -r t d b _; do text=$((text + t)); data=$((data + d + b)); done < <("$size" "${objs[@]}" | tail -n +2)
  if [ -z "$bad" ]; then
    echo "PASS $cc: no 64-bit division or floating-point helpers (needs only: ${undef% }), text ${text} B, static data ${data} B"
  else
    echo "FAIL $cc: needs $bad"
    fail=1
  fi
done
[ "$fail" = 0 ] && echo "LINK-C TARGET WITNESS: PASS" || { echo "LINK-C TARGET WITNESS: FAIL"; exit 1; }
