#!/bin/bash
# A/B: switch stress + cold acquisition with the old CRs (4/8, 4/6) vs the new ones (4/7, LI 4/8)
cd "$(dirname "$0")"
EXTRA="-DMLINK_CR_FAST=SX1280_LORA_CR_4_8 -DMLINK_CR_SLOW=SX1280_LORA_CR_4_6" bash night_switch.sh swA COM9 COM50 30
EXTRA="" bash night_switch.sh swB COM9 COM50 30
