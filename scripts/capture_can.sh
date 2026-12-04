#!/usr/bin/env bash
set -euo pipefail

if (( $# != 2 )); then
    echo "Usage: $0 INTERFACE OUTPUT.log" >&2
    exit 2
fi
ip link show dev "$1" >/dev/null
set -o noclobber
exec candump -L "$1" > "$2"
