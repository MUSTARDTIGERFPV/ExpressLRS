#!/bin/bash
# usage: ota_run.sh LABEL PROFILE...
cd "$(dirname "$0")"
L=$1; shift
for p in "$@"; do timeout 420 python3 harness_v2.py --truth "${TRUTH:-tcp:127.0.0.1:5850}" --link tcp:127.0.0.1:5820 --loss 0 --tel-secs 30 --profile "$p" --label "$L" 2>&1 | grep "^{" | tee -a results_ota.jsonl; done
