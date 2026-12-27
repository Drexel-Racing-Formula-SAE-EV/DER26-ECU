#!/bin/sh
# Author: Mahad Faisal* (2026)
# Run the real AMS firmware into the real ECU firmware: the AMS simulation
# records every CAN message it sends, the ECU simulation receives them.
# usage: run_pair.sh <ams_rig> <ecu_rig> <AMS scenario numbers...>
ams=$1; ecu=$2; shift 2; f=$(mktemp); export RIG_END=60000; trap 'rm -f "$f"' EXIT
for i in "$@"; do
  a=$(RIG_FRAMES=$f "$ams" "$i" | tail -1 | cut -c1-34)
  printf '%s %s\n' "$a" "$(RIG_AMS_FRAMES=$f "$ecu" 0 | tail -1 | cut -c37-)"
done
