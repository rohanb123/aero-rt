#!/usr/bin/env bash
# Wraps the ladder single-thread runs (L0, L3, L4, L5, L6), the ring benchmark and the
# real-time loop with `perf stat`. Writes perf.json into the results directory, or records
# exactly why perf could not be used (no counters are ever estimated).
# Usage: scripts/perf_stat.sh RESULTS_DIR [BUILD_DIR]
set -u
dir="${1:?results dir}"
build="${2:-build/bench}"
mkdir -p "$dir"
events="task-clock,cycles,instructions,branches,branch-misses,L1-dcache-loads,L1-dcache-load-misses,LLC-loads,LLC-load-misses,cache-misses,context-switches,cpu-migrations,page-faults"
reason=""
if [ "$(uname)" = Darwin ]; then reason="macOS: perf is Linux-only";
elif ! command -v perf >/dev/null 2>&1; then reason="perf binary not installed";
else
  par=$(cat /proc/sys/kernel/perf_event_paranoid 2>/dev/null || echo unknown)
  if ! perf stat -e cycles true >/dev/null 2>&1; then
    reason="perf stat -e cycles failed (perf_event_paranoid=$par; no PMU access, e.g. VM or container)"
  fi
fi
if [ -n "$reason" ]; then
  printf '{"available": false, "reason": "%s"}\n' "$reason" > "$dir/perf.json"
  echo "perf unavailable: $reason"
  exit 0
fi
runs=()
for L in 0 3 4 5 6; do
  runs+=("mc_L$L|$build/aero_mc --scenarios 200 --horizon-s 20 --threads 1 --level $L --out $dir/perf_tmp --quiet")
done
runs+=("ring|$build/aero_bench ring --reps 2 --ring-seconds 2 --out $dir/perf_tmp --quiet")
runs+=("rt_c|$build/aero_rt --duration-s 22 --no-log --pin-cpu $(( $(nproc) - 1 )) --quiet")
echo '{"available": true, "events": "'"$events"'", "runs": [' > "$dir/perf.json"
first=1
for r in "${runs[@]}"; do
  name="${r%%|*}"; cmd="${r#*|}"
  perf stat -r 3 -x, -e "$events" -o "$dir/perf_$name.csv" $cmd >/dev/null 2>&1
  [ $first = 1 ] || echo ',' >> "$dir/perf.json"; first=0
  printf '{"name": "%s", "csv": "perf_%s.csv"}' "$name" "$name" >> "$dir/perf.json"
done
echo ']}' >> "$dir/perf.json"
rm -rf "$dir/perf_tmp"
