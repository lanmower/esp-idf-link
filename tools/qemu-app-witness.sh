#!/usr/bin/env bash
# The ticker application (main/, unchanged) on emulated ESP32s (tools/qemu_app_witness.py).
# The emulation build swaps Wi-Fi for a virtual radio over OpenCores Ethernet (emulation/);
# the shipped build is untouched. Runs inside the pinned ESP-IDF image with NET_ADMIN:
#   docker run --rm --cap-add NET_ADMIN --device /dev/net/tun -v "$PWD":/project -w /project \
#       <IDF image> bash tools/qemu-app-witness.sh [scenario ...]
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/.." && pwd)"
out="${QEMU_APP_WITNESS_OUT:-$root/build-qemu-witness/app}"

if ! command -v idf.py >/dev/null 2>&1; then
  . /opt/esp/idf/export.sh >/dev/null
fi
if ! command -v ip >/dev/null 2>&1; then
  (apt-get update -qq && apt-get install -y -qq iproute2) >/dev/null
fi

build="$out/build"
mkdir -p "$out"
if [ "${QEMU_APP_WITNESS_SKIP_BUILD:-0}" != 1 ]; then
  rm -f "$out/sdkconfig"
  TICKER_EMULATION=1 idf.py -C "$root" -B "$build" \
    -D SDKCONFIG="$out/sdkconfig" \
    -D SDKCONFIG_DEFAULTS="$root/sdkconfig.defaults;$root/emulation/sdkconfig.qemu" \
    build > "$out/build.log" 2>&1 || { grep -m20 -B3 -A3 'error' "$out/build.log"; tail -20 "$out/build.log"; exit 1; }
fi
(cd "$build" && python -m esptool --chip esp32 merge-bin --output "$out/flash.bin" \
  --pad-to-size 4MB @flash_args > /dev/null)
python - "$out/efuse.bin" <<'PY'
import os, sys
sys.path.insert(0, os.path.join(os.environ["IDF_PATH"], "tools"))
from idf_py_actions.qemu_ext import QEMU_TARGETS
open(sys.argv[1], "wb").write(QEMU_TARGETS["esp32"].default_efuse)
PY

g++ -std=c++17 -O2 -Wall -Wextra -Werror -Wno-multichar -DLINK_PLATFORM_LINUX=1 \
  -I"$root/components/link-esp/link/include" \
  -I"$root/components/espressif__asio/asio/asio/include" \
  -o "$out/link_host_peer" "$here/link_host_peer.cpp" -pthread

exec python "$here/qemu_app_witness.py" --flash "$out/flash.bin" --efuse "$out/efuse.bin" \
  --peer "$out/link_host_peer" --work "$out/run" "$@"
