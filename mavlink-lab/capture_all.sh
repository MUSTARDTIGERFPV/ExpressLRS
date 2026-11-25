#!/bin/bash
cd "$(dirname "$0")"
rm -f captures/*.bin
python3 capture.py --profile light --seconds 5 --fly --out captures/warmup.bin
for p in mp light heavy; do python3 capture.py --profile "$p" --seconds 60 --out "captures/$p.bin"; done
python3 capture.py --profile light --seconds 60 --params --out captures/params.bin
ls -la captures
