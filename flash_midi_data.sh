#!/bin/bash
set -e

DEVICE="${1:-/dev/ttyUSB0}"
if [ -e "$DEVICE" ]; then
    DEVICE="$(realpath "$DEVICE")"
fi
IMAGE="${IMAGE_NAME:-esp-idf-link}:${IMAGE_TAG:-latest}"

cd "$(dirname "${BASH_SOURCE[0]}")"
. tools/esptool-run.sh

if [ ! -d "data" ]; then
    echo "Error: data directory not found"
    exit 1
fi
if [ ! -e "$DEVICE" ]; then
    echo "Error: Device $DEVICE not found"
    echo "Usage: $0 [device]"
    exit 1
fi
require_esptool5

echo "Building SPIFFS image from ./data..."
rm -f midi_data.bin
if [ -n "$IDF_PATH" ]; then
    python3 "$IDF_PATH/components/spiffs/spiffsgen.py" 0x19000 data midi_data.bin
else
    if ! docker image inspect "$IMAGE" > /dev/null 2>&1; then
        echo "Error: Docker image $IMAGE not found"
        echo "Run 'bash setup.sh' once to build it, or source ESP-IDF's export.sh"
        exit 1
    fi
    docker run --rm -v "$(pwd)":/project -w /project "$IMAGE" \
        bash -c 'source /opt/esp/idf/export.sh > /dev/null && python "$IDF_PATH/components/spiffs/spiffsgen.py" 0x19000 data midi_data.bin'
fi

echo "Flashing SPIFFS image to ESP32..."
esptool_on "$DEVICE" write-flash --flash-size 4MB 0x317000 midi_data.bin

echo "Clip storage flashed. The board has been reset."
