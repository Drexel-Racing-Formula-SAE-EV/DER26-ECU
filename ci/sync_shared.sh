#!/usr/bin/env bash
# Copy the files that must be the same in both repos from a DER26-AMS checkout.
#   ci/sync_shared.sh <DER26-AMS>           copy
#   ci/sync_shared.sh <DER26-AMS> --check   only compare, as CI does with DER26-AMS main
# The AMS repo is the master copy: change a file there first.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; AMS="$1"; check="${2:-}"

# In AMS/ there and in ECU/ here.
firmware=(
  shared
  host_tests/kernel/{include/main.h,kernel_test.h,mps2_an500.c,mps2_an500.ld,rtos_log_kernel_test.c,run.sh}
  host_tests/unit/{reg_check_test.c,rtos_log_test.c,values_test.c,rtos_log_include}
)
# The same path in both repos.
common=(
  can
  Tools/{can_messages.py,settings.py}
  Tools/flash/{derflash.py,dfu_pack.py,test_derflash.py}
  ci/scripts/{check_layers.py,check_switches.py}
  .gitattributes
)

different=0
one() {
  if [[ "$check" == --check ]]; then
    diff -r -x __pycache__ "$1" "$2" || different=1
  else
    rm -rf "$2"; mkdir -p "$(dirname "$2")"; cp -r "$1" "$2"
  fi
}
for f in "${firmware[@]}"; do one "$AMS/AMS/$f" "$ROOT/ECU/$f"; done
for f in "${common[@]}"; do one "$AMS/$f" "$ROOT/$f"; done
if [[ "$different" == 1 ]]; then
  echo "These files must be the same in both repos. Change them in DER26-AMS, merge, then run ci/sync_shared.sh here."
  exit 1
fi
[[ "$check" != --check ]] || echo "shared files match"
