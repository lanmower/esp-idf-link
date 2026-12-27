#!/bin/bash
# Sourced by flash.sh and flash_midi_data.sh.
user_site="$(python3 -m site --user-site 2>/dev/null || true)"

require_esptool5() {
    local major
    major="$(PYTHONPATH="$user_site" python3 -m esptool version 2>/dev/null | tail -n 1 | cut -d. -f1)" || major=""
    if ! [ "${major:-0}" -ge 5 ] 2>/dev/null; then
        echo "Error: esptool 5 or later is needed: python3 -m pip install --user 'esptool>=5'"
        echo "(on a PEP 668 system add --break-system-packages)"
        exit 1
    fi
}

esptool_on() {
    local port="$1"
    shift
    local elevate=()
    if [ ! -r "$port" ] || [ ! -w "$port" ]; then
        elevate=(sudo)
    fi
    ${elevate[@]+"${elevate[@]}"} env PYTHONPATH="$user_site" "$(command -v python3)" -m esptool \
        --chip esp32 --port "$port" --baud 460800 \
        --before default-reset --after hard-reset "$@"
}
