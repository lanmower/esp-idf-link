#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/.." && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

mkdir -p "$tmp/stub"
cp -r "$here/devsim/." "$tmp/stub/"
for header in driver/gptimer.h driver/gpio.h driver/uart.h driver/ledc.h driver/touch_pad.h \
    esp_adc/adc_oneshot.h esp_adc/adc_cali.h esp_adc/adc_cali_scheme.h esp_event.h esp_err.h \
    freertos/FreeRTOS.h freertos/semphr.h freertos/task.h esp_log.h nvs_flash.h esp_netif.h \
    esp_netif_net_stack.h esp_wifi.h protocol_examples_common.h esp_timer.h esp_rom_sys.h \
    esp_heap_caps.h esp_system.h soc/rtc.h lwip/netif.h sdkconfig.h; do
    mkdir -p "$tmp/stub/$(dirname "$header")"
    echo '#include "sim_esp.h"' > "$tmp/stub/$header"
done
printf '#include <sys/socket.h>\n#include <netinet/in.h>\n#include <arpa/inet.h>\n#include <unistd.h>\n' > "$tmp/stub/lwip/sockets.h"
echo '#include <arpa/inet.h>' > "$tmp/stub/lwip/inet.h"
grep -E '^\s*extern (volatile uint32_t|char) g_link_' "$root/main/link_sync.cpp" \
    | sed -E 's/^\s*extern //' | sort -u > "$tmp/stub/diag_defs.inc"

flags=(-std=c++17 -g -O1 -fsanitize=address,undefined -fno-sanitize-recover=all -Wno-multichar
    -Wno-missing-field-initializers -Wno-format -include sim_esp.h -I"$tmp/stub" -I"$here" -I"$root/main"
    -I"$root/components/link-esp/link/include" -I"$root/components/espressif__asio/asio/asio/include")

objects=()
for source in "$root/main/bass_engine.cpp" "$root/main/control_model.cpp" "$root/main/state_machine.cpp" \
    "$root/main/io_helpers.cpp" "$root/main/input_handler.cpp" "$here/device_sim_witness.cpp"; do
    object="$tmp/$(basename "$source" .cpp).o"
    g++ "${flags[@]}" -c -o "$object" "$source" &
    objects+=("$object")
done
wait
g++ "${flags[@]}" -o "$tmp/device_sim" "${objects[@]}"
"$tmp/device_sim" "$@"
