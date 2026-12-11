#!/bin/sh
# Writes a short log with aero_rt, verifies it with tools/aero_log.py, and checks that the
# Python reader's recomputed final state hash equals the C++ one. Exit 77 = skipped.
set -eu
AERO_RT="$1"; READER="$2"; WORK="$3"
command -v python3 >/dev/null 2>&1 || { echo "python3 not found; skipping"; exit 77; }
LOG="$WORK/py_reader.alog"
OUT=$("$AERO_RT" --pace asap --duration-s 1 --warmup-s 0 --lossless --no-mlock --seed 21 --scenario-id 4 --log "$LOG")
CPP_HASH=$(echo "$OUT" | sed -n 's/.*final_hash=\([0-9a-f]*\).*/\1/p')
python3 "$READER" verify "$LOG"
PY_HASH=$(python3 "$READER" final-hash "$LOG")
echo "C++ final hash: $CPP_HASH  Python: $PY_HASH"
[ -n "$CPP_HASH" ] && [ "$CPP_HASH" = "$PY_HASH" ]
