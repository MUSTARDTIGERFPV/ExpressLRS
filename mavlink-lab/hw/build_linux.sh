#!/bin/bash
# Linux/Pi version of build.sh. usage: build_linux.sh tx|rx "EXTRA BUILD FLAGS" [TAG]   -> .pio-tx[-TAG] / .pio-rx[-TAG]
# Each flag set should get its own TAG: changing PLATFORMIO_BUILD_FLAGS forces a full rebuild (~20 min on a Pi).
set -e
cd "$(dirname "$0")/../../src"
ROLE=$1
if [ "$ROLE" = tx ]; then ENV=Unified_ESP32_2400_TX_via_UART; CFG=bench.tx_2400.superp-mav-tx; else ENV=Unified_ESP32_2400_RX_via_UART; CFG=bench.rx_2400.superp-mav-rx; fi
SUF=${3:+-$3}
export PLATFORMIO_BUILD_DIR="$PWD/../.pio-$ROLE$SUF" ELRS_UNIFIED_CONFIG=$CFG PLATFORMIO_BUILD_FLAGS="$2"
pio run -e $ENV > ../build_$ROLE$SUF.log 2>&1 && rc=0 || rc=$?
echo "$ROLE$SUF build rc=$rc"; grep -E "error:|Error " ../build_$ROLE$SUF.log | head -5 || true
