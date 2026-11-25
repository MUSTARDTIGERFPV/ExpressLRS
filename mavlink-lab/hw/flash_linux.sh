#!/bin/bash
# Linux/Pi version of flash.sh. usage: flash_linux.sh tx|rx /dev/ttyUSBx [erase] [TAG]
cd "$(dirname "$0")/../.."
ROLE=$1; PORT=$2
SUF=${4:+-$4}
if [ "$ROLE" = tx ]; then D=.pio-tx$SUF/Unified_ESP32_2400_TX_via_UART; else D=.pio-rx$SUF/Unified_ESP32_2400_RX_via_UART; fi
ES="python3 src/python/external/esptool/esptool.py --chip esp32 --port $PORT --baud 921600"
[ "$3" = erase ] && $ES --after no_reset erase_flash | tail -1
$ES --after hard_reset write_flash -z --flash_mode dio --flash_freq 40m --flash_size detect \
  0x1000 $D/bootloader.bin 0x8000 $D/partitions.bin 0xe000 $D/boot_app0.bin 0x10000 $D/firmware.bin 2>&1 | grep -E "Hash|rror|Wrote" | tail -2
