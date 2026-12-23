#!/usr/bin/env bash
# Two emulated ESP32s and a desktop build of official Link (tools/link_host_peer.cpp) on one
# virtual Ethernet bridge: every peer must agree on peers, tempo and beat phase.
# (tools/qemu_link_witness.py --mesh). Runs on a Linux host as root, with iproute2 and docker:
# the bridge and taps live in the host's network namespace, the build and the emulators run in
# the pinned ESP-IDF image with --network host.
#   sudo bash tools/qemu-link-mesh-witness.sh
# Extra docker run arguments (a proxy, a CA bundle) go in QEMU_LINK_MESH_DOCKER_ARGS.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/.." && pwd)"
image="$(sed -n 's/^ARG IDF_IMAGE=//p' "$root/Dockerfile" | head -1)"
case "$image" in espressif/idf@sha256:*) ;; *) echo "no digest-pinned ARG IDF_IMAGE in Dockerfile"; exit 1 ;; esac

# Docker sets the FORWARD policy to DROP, and with br_netfilter loaded frames bridged between
# the two taps go through it: without this rule the ESP32s never hear each other (each sees
# only the desktop peer). Removed again on exit.
forward_rule=(FORWARD -i lkbr0 -o lkbr0 -j ACCEPT)
cleanup() {
  if command -v iptables >/dev/null 2>&1; then
    while iptables -D "${forward_rule[@]}" 2>/dev/null; do :; done
  fi
  for dev in lktap11 lktap12 lkbr0; do ip link del "$dev" 2>/dev/null || true; done
}
trap cleanup EXIT
cleanup
ip link add lkbr0 type bridge
# No IGMP querier on this segment: flood multicast instead of snooping it away.
echo 0 > /sys/class/net/lkbr0/bridge/multicast_snooping
ip addr add 10.0.0.1/24 dev lkbr0
ip link set lkbr0 up
if command -v iptables >/dev/null 2>&1; then
  iptables -I "${forward_rule[@]}"
fi
for tap in lktap11 lktap12; do
  ip tuntap add dev "$tap" mode tap
  ip link set "$tap" master lkbr0 up
done

# shellcheck disable=SC2086
docker run --rm --network host --cap-add NET_ADMIN --device /dev/net/tun \
  ${QEMU_LINK_MESH_DOCKER_ARGS:-} \
  -e QEMU_LINK_WITNESS_MESH=1 -e QEMU_LINK_WITNESS_OUT=/project/build-qemu-witness/mesh \
  -v "$root":/project -w /project "$image" bash tools/qemu-link-witness.sh
