#!/usr/bin/env bash
# Copy shared/ and the flashing tools from a DER26-AMS checkout: ci/sync_shared.sh <DER26-AMS>
# The AMS repo is the master copy; `--check` only compares.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; AMS="$1"; check="${2:-}"
if [[ "$check" == --check ]]; then
  diff -r "$AMS/AMS/shared" "$ROOT/ECU/shared"
  for tool in dfu_pack.py derflash.py test_derflash.py; do cmp "$AMS/Tools/flash/$tool" "$ROOT/Tools/flash/$tool"; done
  echo "shared files match"
else
  rm -rf "$ROOT/ECU/shared"; cp -r "$AMS/AMS/shared" "$ROOT/ECU/shared"
  cp "$AMS"/Tools/flash/*.py "$ROOT/Tools/flash/"
fi
