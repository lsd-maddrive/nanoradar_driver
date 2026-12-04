#!/usr/bin/env bash
set -euo pipefail

if (( $# < 2 || $# > 3 )) || [[ ! ${2-} =~ ^[1-9][0-9]*$ ]] ||
   { (( $# == 3 )) && [[ ! $3 =~ ^[1-9][0-9]*$ ]]; }; then
    echo "Usage: $0 INTERFACE BITRATE [DATA_BITRATE]" >&2
    exit 2
fi

interface=$1
ip link show dev "$interface" >/dev/null
ip link set dev "$interface" down
if (( $# == 3 )); then
    ip link set dev "$interface" type can bitrate "$2" dbitrate "$3" fd on
else
    ip link set dev "$interface" type can bitrate "$2" fd off
fi
ip link set dev "$interface" up
ip -details -statistics link show dev "$interface"
