#!/bin/bash
# usage: flash.sh tx|rx COMx [erase]   full image write (bootloader, partitions, otadata, app) at 921600
cd "$(dirname "$0")/../.."
ROLE=$1; PORT=$2
if [ "$ROLE" = tx ]; then D=.pio-tx/Unified_ESP32_2400_TX_via_UART; else D=.pio-rx/Unified_ESP32_2400_RX_via_UART; fi
ES="python src/python/external/esptool/esptool.py --chip esp32 --port $PORT --baud 921600"
[ "$3" = erase ] && $ES --after no_reset erase_flash | tail -1
$ES --after hard_reset write_flash -z --flash_mode dio --flash_freq 40m --flash_size detect \
  0x1000 $D/bootloader.bin 0x8000 $D/partitions.bin 0xe000 $D/boot_app0.bin 0x10000 $D/firmware.bin 2>&1 | grep -E "Hash|rror|Wrote" | tail -2 | tee /dev/stderr | grep -q "Hash of data verified"
