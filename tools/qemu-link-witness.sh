#!/usr/bin/env bash
# Two emulated ESP32s join one Link session (see tools/qemu_link_witness.py).
# Runs inside the ESP-IDF image (CI job qemu-link-witness, or locally:
#   docker run --rm -v "$PWD":/project -w /project <IDF image> bash tools/qemu-link-witness.sh).
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/.." && pwd)"
example="$root/components/link-esp/examples/minimal"
out="${QEMU_LINK_WITNESS_OUT:-$root/build-qemu-witness}"

if ! command -v idf.py >/dev/null 2>&1; then
  . /opt/esp/idf/export.sh >/dev/null
fi

build="$out/build"
mkdir -p "$out"
# Always configure from the checked-in defaults, never a stale sdkconfig.
rm -f "$out/sdkconfig"
idf.py -C "$example" -B "$build" \
  -D SDKCONFIG="$out/sdkconfig" \
  -D SDKCONFIG_DEFAULTS="$example/sdkconfig.defaults;$example/sdkconfig.qemu" \
  build > "$out/build.log" 2>&1 || { tail -40 "$out/build.log"; exit 1; }

(cd "$build" && python -m esptool --chip esp32 merge-bin --output "$out/flash.bin" \
  --pad-to-size 4MB @flash_args > /dev/null)
python - "$out/efuse.bin" <<'PY'
import os, sys
sys.path.insert(0, os.path.join(os.environ["IDF_PATH"], "tools"))
from idf_py_actions.qemu_ext import QEMU_TARGETS
open(sys.argv[1], "wb").write(QEMU_TARGETS["esp32"].default_efuse)
PY

mesh=()
if [ "${QEMU_LINK_WITNESS_MESH:-0}" = 1 ]; then
  # Desktop official-Link peer for the mesh run (tools/qemu-link-mesh-witness.sh).
  g++ -std=c++17 -O2 -Wall -Wextra -Werror -Wno-multichar -DLINK_PLATFORM_LINUX=1 \
    -I"$root/components/link-esp/link/include" \
    -I"$root/components/espressif__asio/asio/asio/include" \
    -o "$out/link_host_peer" "$here/link_host_peer.cpp" -pthread
  mesh=(--mesh "$out/link_host_peer")
  # This repository's portable C Link library (components/link-c) as a peer (tools/link_c_peer.c).
  gcc -std=c11 -O2 -Wall -Wextra -Werror -I"$root/components/link-c/include" -o "$out/link_c_peer" \
    "$here/link_c_peer.c" "$root/components/link-c/link_c.c" "$root/components/link-c/link_c_clock.c"
  mesh+=(--link-c "$out/link_c_peer")
  if [ -n "${QEMU_LINK_WITNESS_FM1:-}" ]; then
    # fm1-base's C port of Link (SMK-37 / FM-1) as a fourth peer (tools/fm1_link_peer.c).
    gcc -std=c11 -O2 -Wall -Wextra -Werror -I"$QEMU_LINK_WITNESS_FM1" \
      -o "$out/fm1_link_peer" "$here/fm1_link_peer.c" "$QEMU_LINK_WITNESS_FM1/link.c"
    mesh+=(--fm1 "$out/fm1_link_peer")
  fi
fi

python "$here/qemu_link_witness.py" "${mesh[@]}" "$out/flash.bin" "$out/efuse.bin" "$out/run"
