#!/usr/bin/env bash

# ============================================================
# Framework: IoD-SF
# Case Study: Aqaba Maritime Logistics and Autonomous UAV Operations
# Version: 1.0
# Author: Yousef A. Yaseen
# Email: y.yaseen@ju.edu.jo
#
# Description:
# Configures Linux bridges and TAP interfaces required
# for integrating virtual machines with the ns-3 network.
# ============================================================

set -Eeuo pipefail

ACTION="${1:-setup}"

declare -A MAP=(
  [uav1]="${UAV1_NIC:-ens33}"
  [uav2]="${UAV2_NIC:-ens35}"
  [uav3]="${UAV3_NIC:-ens36}"
  [uav4]="${UAV4_NIC:-ens38}"
  [uav5]="${UAV5_NIC:-ens41}"
  [gcs]="${GCS_NIC:-ens37}"
  [attacker]="${ATTACKER_NIC:-ens39}"
  [measurement]="${MEASUREMENT_NIC:-ens40}"
)

ENDPOINTS=(measurement uav1 uav2 uav3 uav4 uav5 gcs attacker)

MANAGEMENT_NIC="${MANAGEMENT_NIC:-}"
TXQLEN="${TXQLEN:-2000}"
MTU="${MTU:-1500}"
DISABLE_IPV6="${DISABLE_IPV6:-1}"
MARK_NM_UNMANAGED="${MARK_NM_UNMANAGED:-1}"
TAP_OWNER="${SUDO_USER:-${USER:-root}}"

# NEW in v13: host socket buffer ceilings. These only raise the *ceiling* -
# actual per-socket usage is still whatever the app (ns-3 / bridge code)
# requests, but a low ceiling silently caps that under burst load.
RMEM_MAX="${RMEM_MAX:-8388608}"   # 8 MiB
WMEM_MAX="${WMEM_MAX:-8388608}"   # 8 MiB

die() {
  echo "ERROR: $*" >&2
  exit 1
}

warn() {
  echo "WARNING: $*" >&2
}

require_root() {
  [[ "${EUID}" -eq 0 ]] ||
    die "Run this script with sudo."
}

require_command() {
  command -v "$1" >/dev/null 2>&1 ||
    die "Required command not found: $1"
}

interface_exists() {
  ip link show "$1" >/dev/null 2>&1
}

master_of() {
  local dev="$1"
  basename "$(readlink -f "/sys/class/net/${dev}/master" 2>/dev/null || true)"
}

has_any_ipv4() {
  ip -4 -o addr show dev "$1" 2>/dev/null | grep -q .
}

has_link_local_ipv4() {
  ip -4 -o addr show dev "$1" 2>/dev/null |
    awk '{print $4}' |
    grep -q '^169\.254\.'
}

verify_member() {
  local dev="$1"
  local expected="$2"
  local actual

  actual="$(master_of "$dev")"
  [[ "$actual" == "$expected" ]] ||
    die "$dev master is '${actual:-none}', expected '$expected'"
}

set_nm_unmanaged() {
  local dev="$1"

  [[ "$MARK_NM_UNMANAGED" == "1" ]] || return 0

  if command -v nmcli >/dev/null 2>&1; then
    nmcli device set "$dev" managed no >/dev/null 2>&1 || true
  fi
}

disable_ipv6_on_device() {
  local dev="$1"

  [[ "$DISABLE_IPV6" == "1" ]] || return 0

  if [[ -e "/proc/sys/net/ipv6/conf/${dev}/disable_ipv6" ]]; then
    echo 1 > "/proc/sys/net/ipv6/conf/${dev}/disable_ipv6"
  fi
}

flush_addresses() {
  local dev="$1"
  ip addr flush dev "$dev" 2>/dev/null || true
}

disable_bridge_netfilter() {
  local sysctl_file

  for sysctl_file in \
    /proc/sys/net/bridge/bridge-nf-call-iptables \
    /proc/sys/net/bridge/bridge-nf-call-ip6tables \
    /proc/sys/net/bridge/bridge-nf-call-arptables
  do
    if [[ -f "$sysctl_file" ]]; then
      echo 0 > "$sysctl_file"
    fi
  done
}

tune_socket_buffers() {
  # NEW in v13
  sysctl -w net.core.rmem_max="$RMEM_MAX" >/dev/null
  sysctl -w net.core.wmem_max="$WMEM_MAX" >/dev/null
  sysctl -w net.core.rmem_default="$RMEM_MAX" >/dev/null
  sysctl -w net.core.wmem_default="$WMEM_MAX" >/dev/null
  # netdev_max_backlog: packets queued to the network stack before the
  # driver's own ring buffer/qdisc is reached. Default (1000) is easy to
  # exceed with 7 bridged burst-traffic endpoints on one host.
  sysctl -w net.core.netdev_max_backlog=5000 >/dev/null
}

cleanup() {
  local name nic tap br

  echo "=== Cleaning TAP devices and Linux bridges ==="

  for name in "${ENDPOINTS[@]}"; do
    nic="${MAP[$name]}"
    tap="tap-${name}"
    br="br-${name}"

    ip link set "$nic" nomaster 2>/dev/null || true
    ip link set "$tap" nomaster 2>/dev/null || true

    ip link set "$tap" down 2>/dev/null || true
    ip link set "$br" down 2>/dev/null || true

    ip link delete "$tap" 2>/dev/null || true
    ip link delete "$br" type bridge 2>/dev/null || true

    if interface_exists "$nic"; then
      ip link set "$nic" up 2>/dev/null || true
    fi
  done

  echo "Cleanup complete."
}

print_summary() {
  echo
  echo "=== Interface summary ==="
  ip -br link

  echo
  echo "=== IPv4 address summary ==="
  ip -4 -br addr

  echo
  echo "=== Route summary ==="
  ip route

  echo
  echo "=== Policy-rule summary ==="
  ip rule

  echo
  echo "=== Bridge-port summary ==="
  bridge link

  echo
  echo "=== Queueing-discipline + drop-counter summary ==="
  local name nic tap br
  for name in "${ENDPOINTS[@]}"; do
    nic="${MAP[$name]}"
    tap="tap-${name}"
    br="br-${name}"

    for dev in "$nic" "$tap" "$br"; do
      if interface_exists "$dev"; then
        tc -s qdisc show dev "$dev"
      fi
    done
  done
}

diag() {
  # NEW in v13: run this *during or after* a traffic test to see where,
  # if anywhere, packets are still being dropped.
  echo "=== Per-interface driver/qdisc drop counters ==="
  local name nic tap br dev
  for name in "${ENDPOINTS[@]}"; do
    nic="${MAP[$name]}"
    tap="tap-${name}"
    br="br-${name}"

    for dev in "$nic" "$tap" "$br"; do
      if interface_exists "$dev"; then
        echo "--- $dev ---"
        ip -s link show dev "$dev"
        tc -s qdisc show dev "$dev"
      fi
    done
  done

  echo
  echo "=== Socket-level drop/overflow counters (netstat -s) ==="
  if command -v netstat >/dev/null 2>&1; then
    netstat -s | grep -iE 'drop|overflow|prune' || true
  else
    warn "netstat not found; install net-tools for socket-level counters."
  fi

  echo
  echo "=== Current socket buffer ceilings ==="
  sysctl net.core.rmem_max net.core.wmem_max net.core.netdev_max_backlog
}

require_root

for cmd in ip bridge tc awk grep readlink basename sysctl; do
  require_command "$cmd"
done

if [[ "$ACTION" == "cleanup" ]]; then
  cleanup
  exit 0
fi

if [[ "$ACTION" == "diag" ]]; then
  diag
  exit 0
fi

[[ "$ACTION" == "setup" ]] ||
  die "Unknown action '$ACTION'. Use 'setup', 'diag', or 'cleanup'."

if command -v ethtool >/dev/null 2>&1; then
  HAVE_ETHTOOL=1
else
  HAVE_ETHTOOL=0
  warn "ethtool was not found; offload disabling will be skipped."
fi

modprobe bridge 2>/dev/null || true
modprobe tun 2>/dev/null || true

echo "=== Preflight validation ==="

declare -A SEEN_NICS=()

for name in "${ENDPOINTS[@]}"; do
  nic="${MAP[$name]}"

  interface_exists "$nic" ||
    die "Interface '$nic' configured for '$name' does not exist."

  [[ "$nic" != "$MANAGEMENT_NIC" ]] ||
    die "Endpoint '$name' cannot use management NIC '$MANAGEMENT_NIC'."

  [[ -z "${SEEN_NICS[$nic]:-}" ]] ||
    die "NIC '$nic' is assigned to both '${SEEN_NICS[$nic]}' and '$name'."

  SEEN_NICS[$nic]="$name"
done

if [[ -n "$MANAGEMENT_NIC" ]] && ! interface_exists "$MANAGEMENT_NIC"; then
  warn "Management NIC '$MANAGEMENT_NIC' does not exist; isolation validation will be skipped."
fi

# The host is a transparent Layer-2 intermediary, not a router.
sysctl -w net.ipv4.ip_forward=0 >/dev/null
disable_bridge_netfilter
tune_socket_buffers

for name in "${ENDPOINTS[@]}"; do
  nic="${MAP[$name]}"
  tap="tap-${name}"
  br="br-${name}"

  echo
  echo "=== Configuring $name: NIC=$nic TAP=$tap BRIDGE=$br ==="

  set_nm_unmanaged "$nic"

  ip link set "$nic" down 2>/dev/null || true
  ip link set "$tap" down 2>/dev/null || true
  ip link set "$br" down 2>/dev/null || true

  ip link set "$nic" nomaster 2>/dev/null || true
  ip link set "$tap" nomaster 2>/dev/null || true

  if ! interface_exists "$tap"; then
    ip tuntap add dev "$tap" mode tap user "$TAP_OWNER"
  fi

  if ! interface_exists "$br"; then
    ip link add name "$br" type bridge
  fi

  set_nm_unmanaged "$tap"
  set_nm_unmanaged "$br"

  disable_ipv6_on_device "$nic"
  disable_ipv6_on_device "$tap"
  disable_ipv6_on_device "$br"

  flush_addresses "$nic"
  flush_addresses "$tap"
  flush_addresses "$br"

  ip link set dev "$nic" mtu "$MTU"
  ip link set dev "$tap" mtu "$MTU"
  ip link set dev "$br" mtu "$MTU"

  ip link set "$nic" master "$br"
  ip link set "$tap" master "$br"

  ip link set "$br" type bridge \
    stp_state 0 \
    forward_delay 0 \
    ageing_time 300 \
    mcast_snooping 0

  ip link set "$nic" promisc on multicast on txqueuelen "$TXQLEN"
  ip link set "$tap" promisc on multicast on txqueuelen "$TXQLEN"
  ip link set "$br" promisc on multicast on txqueuelen "$TXQLEN"

  ip link set "$br" up
  ip link set "$nic" up
  ip link set "$tap" up

  if [[ "$HAVE_ETHTOOL" -eq 1 ]]; then
    ethtool -K "$nic" gro off gso off tso off lro off 2>/dev/null || true
    ethtool -K "$tap" gro off gso off tso off lro off 2>/dev/null || true
  fi

  # pfifo_fast instead of fq_codel: fq_codel actively drops under sustained
  # load by design (that's its latency-control mechanism), which is a poor
  # fit for bursty low-rate MAVLink/ROS2 traffic where loss matters more
  # than a few extra ms of queueing delay.
  tc qdisc replace dev "$nic" root pfifo_fast
  tc qdisc replace dev "$tap" root pfifo_fast
  tc qdisc replace dev "$br" root pfifo_fast

  verify_member "$nic" "$br"
  verify_member "$tap" "$br"

  snooping_file="/sys/class/net/${br}/bridge/multicast_snooping"
  if [[ -f "$snooping_file" ]]; then
    [[ "$(cat "$snooping_file")" == "0" ]] ||
      die "Could not disable multicast snooping on '$br'."
  fi

  has_any_ipv4 "$nic" && die "$nic still owns an IPv4 address."
  has_any_ipv4 "$tap" && die "$tap still owns an IPv4 address."
  has_any_ipv4 "$br" && die "$br still owns an IPv4 address."
done

sleep 2

echo
echo "=== Verifying that no host-side IPv4 addresses reappeared ==="

for name in "${ENDPOINTS[@]}"; do
  nic="${MAP[$name]}"
  tap="tap-${name}"
  br="br-${name}"

  for dev in "$nic" "$tap" "$br"; do
    has_link_local_ipv4 "$dev" &&
      die "$dev acquired an unwanted 169.254.x.x address."

    has_any_ipv4 "$dev" &&
      die "$dev acquired an unwanted IPv4 address."
  done
done

if [[ -n "$MANAGEMENT_NIC" ]] && interface_exists "$MANAGEMENT_NIC"; then
  [[ -z "$(master_of "$MANAGEMENT_NIC")" ]] ||
    die "Management NIC '$MANAGEMENT_NIC' was unexpectedly attached to a bridge."
fi

print_summary

echo
echo "=== v23_experimental TAP/bridge configuration complete ==="
echo "Expected external VM addresses:"
echo "  measurement = 10.0.0.1/24"
echo "  attacker = 10.0.0.10/24"
echo "  UAV1     = 10.0.0.11/24"
echo "  UAV2     = 10.0.0.12/24"
echo "  UAV3     = 10.0.0.13/24"
echo "  UAV4     = 10.0.0.14/24"
echo "  UAV5     = 10.0.0.15/24"
echo "  GCS      = 10.0.0.100/24"
echo
echo "Next:"
echo "  1. Start uav_aqaba_80211g_v23_experimental.cc in ns-3 real-time mode."
echo "  2. Confirm TAP ports become LOWER_UP and state forwarding."
echo "  3. Test bidirectional ping between each UAV and 10.0.0.100."
echo "  4. Test ROS 2 multicast and MAVLink/QGroundControl connectivity."
echo "  5. Run './setup_taps_bridges_aqaba_v23_experimental.sh diag' during/after"
echo "     a burst-traffic test to confirm where (if anywhere) drops persist."
