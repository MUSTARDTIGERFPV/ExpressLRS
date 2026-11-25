#!/bin/bash
# usage: run_emu.sh LABEL "linkemu args" "harness args"
cd "$(dirname "$0")/emu" && make -s || exit 1
pkill -x linkemu; sleep 0.5
./linkemu $2 --stats ${TMPDIR:-/tmp}/linkemu_$1.jsonl 2> ${TMPDIR:-/tmp}/linkemu_$1.err &
sleep 1
cd .. && python3 harness.py --label "$1" $3 2>&1 | grep '^{' | tee -a results.jsonl
pkill -x linkemu
