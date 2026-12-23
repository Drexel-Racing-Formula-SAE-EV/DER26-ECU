#!/usr/bin/env bash
# Copy shared/ and the flashing tools from a DER26-AMS checkout: ci/sync_shared.sh <DER26-AMS>
# The AMS repo is the master copy; `--check` only compares.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; AMS="$1"; check="${2:-}"
if [[ "$check" == --check ]]; then
  diff -r "$AMS/AMS/shared" "$ROOT/shared"
  for tool in dfu_pack.py derflash.py; do cmp "$AMS/Tools/can_dfu/$tool" "$ROOT/Tools/$tool"; done
  echo "shared files match"
else
  rm -rf "$ROOT/shared"; cp -r "$AMS/AMS/shared" "$ROOT/shared"
  cp "$AMS/Tools/can_dfu/dfu_pack.py" "$AMS/Tools/can_dfu/derflash.py" "$ROOT/Tools/"
fi
