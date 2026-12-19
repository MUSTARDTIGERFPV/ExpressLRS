#!/bin/bash
cd "$(dirname "$0")"
g++ -O2 -g -std=c++17 -o ${TMPDIR:-/tmp}/test_arq test_arq.cpp ../../src/lib/MLINK/mlink.cpp && g++ -O2 -g -std=c++17 -o ${TMPDIR:-/tmp}/test_ep test_ep.cpp ../../src/lib/MLINK/mlink.cpp && g++ -O2 -g -std=c++17 -o ${TMPDIR:-/tmp}/test_bugs test_bugs.cpp ../../src/lib/MLINK/mlink.cpp || exit 1
${TMPDIR:-/tmp}/test_bugs || exit 1
for l in 0 0.1 0.3 0.5; do ${TMPDIR:-/tmp}/test_arq $l 1; done
for l in 0 0.1 0.3 0.5; do for s in 1 2; do ${TMPDIR:-/tmp}/test_ep $l $s ../captures/params.bin ../captures/mp.bin; done; done
# per-boot sessions: the air end restarts mid param download with a new session, and with the same one again
for m in sess sessreboot sessrebootsame speedsessreboot speedsessrebootsame; do for l in 0 0.1 0.3; do for s in 1 2; do ${TMPDIR:-/tmp}/test_ep $l $s ../captures/params.bin ../captures/mp.bin $m || exit 1; done; done; done
