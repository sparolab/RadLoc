#!/bin/bash
# RadLoc demo: C++ and Python unit tests, the phase-correlation self-test, then
# Recall@1 on a Boreas sequence mounted at $RADLOC_SEQ (default: the first
# /data/boreas-* folder; its name selects the paper's Table II values).
set -uo pipefail

BUILD=${RADLOC_CORE_BUILD:-/radloc/cpp/build}
SEQ=${RADLOC_SEQ:-$(find /data -maxdepth 1 -name "boreas-*" -type d 2>/dev/null | sort | head -1)}
fail=0

echo "[demo] ctest (C++ core)"
ctest --test-dir "$BUILD" --output-on-failure || fail=1

echo "[demo] pytest (Python package, C++/Python parity)"
python3 -m pytest -q -p no:cacheprovider /radloc/python/tests || fail=1

if [ -z "$SEQ" ] || [ ! -d "$SEQ/radar" ]; then
  echo "[demo] no sequence at $SEQ (mount one with -v <data>/<sequence>:/data/<sequence>:ro); unit tests only"
  if [ "$fail" -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
  exit "$fail"
fi

first=$(find "$SEQ/radar" -name '*.png' | sort | head -1)
echo "[demo] phase-correlation self-test on $first"
"$BUILD/test_phase_corr" "$first" || fail=1

python3 /radloc/docker/demo/eval_recall.py "$SEQ" || fail=1
if [ "$fail" -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit "$fail"
