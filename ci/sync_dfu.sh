#!/usr/bin/env bash
# Copy the shared bootloader sources from a DER26-AMS checkout: ci/sync_dfu.sh <DER26-AMS>
# The AMS repo is the master copy; `--check` only compares.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; B="$1/AMS/Bootloader"; check="${2:-}"
mkdir -p "$ROOT/Bootloader"
while read -r from to; do
  if [[ "$check" == --check ]]; then cmp "$B/$from" "$ROOT/$to"; else cp "$B/$from" "$ROOT/$to"; fi
done <<LIST
boot_core.c Bootloader/boot_core.c
boot_core.h Bootloader/boot_core.h
boot_main.c Bootloader/boot_main.c
boot.ld Bootloader/boot.ld
dfu_shared.h Core/Inc/dfu/dfu_shared.h
dfu_shared.c Core/Src/dfu/dfu_shared.c
dfu_link.h Core/Inc/dfu/dfu_link.h
dfu_link.c Core/Src/dfu/dfu_link.c
LIST
if [[ "$check" == --check ]]; then
  cmp "$1/Tools/can_dfu/dfu_pack.py" "$ROOT/Tools/dfu_pack.py"; cmp "$1/Tools/can_dfu/derflash.py" "$ROOT/Tools/derflash.py"
  echo "shared bootloader sources match"
else
  cp "$1/Tools/can_dfu/dfu_pack.py" "$1/Tools/can_dfu/derflash.py" "$ROOT/Tools/"
fi
