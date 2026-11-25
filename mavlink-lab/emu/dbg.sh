#!/bin/bash
cd "$(dirname "$0")"
g++ -O2 -g -std=c++17 -o /tmp/test_ep test_ep.cpp ../../src/lib/MLINK/mlink.cpp || exit 1
for l in 0 0.1 0.3 0.5; do /tmp/test_ep $l 1 ../captures/mp.bin ../captures/light.bin; done
