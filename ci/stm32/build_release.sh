#!/usr/bin/env bash
# Build a flashable release with the settings saved in ci/stm32/presets.
#   ci/stm32/build_release.sh [preset] [output directory]
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
preset="${1:-wheels-up-60s}"; out="$(realpath -m "${2:-release/$preset}")"
set -a; . "ci/stm32/presets/$preset.env"; set +a
# The build time in the image is the commit's, so the same commit always gives the same image.
export SOURCE_DATE_EPOCH="${SOURCE_DATE_EPOCH:-$(git log -1 --format=%ct)}"
bash ci/stm32/build_ecu_headless_gcc.sh
build="$(ls -td "build-ecu-$ECU_BUILD_PROFILE"/*/ | head -1)"
mkdir -p "$out"
cp "$build"/DER26-ECU-image.bin "$build"/DER26-ECU-first-install.bin "$build"/DER26-ECU.elf "$build"/BUILD_FLAGS.txt "$out"/
echo "Ready in $out"; echo "Flash: python Tools/flash/derflash.py $out/DER26-ECU-image.bin"
