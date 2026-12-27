#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

g++ -std=c++17 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all \
  -I"$here/netmidi-stub" -o "$tmp/network_midi_witness" "$here/network-midi-witness.cpp"
mkdir "$tmp/fs"
"$tmp/network_midi_witness" "$tmp/fs"
