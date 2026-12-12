#!/usr/bin/env bash
# Runs the acceptance checklist and prints PASS/FAIL per item. Exit code = number of failures.
# Usage: scripts/verify.sh [--quick]   (--quick skips sanitizer presets and the 60 s real-time run)
set -u
cd "$(dirname "$0")/.."
quick=0; [ "${1:-}" = "--quick" ] && quick=1
J=$(nproc 2>/dev/null || echo 4)
fails=0
tmp=$(mktemp -d)
step() { printf '\n== %s\n' "$1"; }
check() { local name="$1"; shift; if "$@" >"$tmp/out.txt" 2>&1; then echo "PASS  $name"; else echo "FAIL  $name"; tail -20 "$tmp/out.txt"; fails=$((fails+1)); fi; }
build() { cmake --preset "$1" >/dev/null && cmake --build --preset "$1" -j "$J"; }
has_preset() { grep -q "\"name\": \"$1\"" CMakePresets.json; }

step "1. build (-Werror) in every preset"
for p in release bench debug release-native; do check "build $p" build "$p"; done
if [ $quick = 0 ]; then for p in asan-ubsan tsan; do check "build $p" build "$p"; done; fi
if command -v clang++ >/dev/null && has_preset clang; then check "build clang" build clang; fi

step "2. tests"
check "ctest release (quick)" ctest --test-dir build/release -LE slow -j "$J"
check "ctest release-native lane equivalence" ctest --test-dir build/release-native -R "Lane|lane" -j "$J"
if [ $quick = 0 ]; then
  check "ctest asan-ubsan (quick)" ctest --test-dir build/asan-ubsan -LE slow -j "$J"
  check "ctest tsan (ring, alloc, log, replay, mc)" ctest --test-dir build/tsan -LE slow -R "[Rr]ing|[Aa]lloc|[Ll]og|[Rr]esim|[Tt]hread|[Ll]ane" -j "$J"
fi
n=$(./build/release/tests/aero_tests --list-tests 2>/dev/null | grep -cE '^  [^ ]')
check "at least 60 test cases ($n)" test "$n" -ge 60

step "3-5. hot path, real-time loop, log and replay"
dur=60; [ $quick = 1 ] && dur=5
check "aero_rt ${dur} s, zero hot-path allocations" ./build/release/aero_rt --duration-s $dur --log "$tmp/a.alog" --json "$tmp/a.json" --quiet
check "second run (pace asap) for byte identity" sh -c "./build/release/aero_rt --pace asap --duration-s $dur --log $tmp/b.alog --quiet && ./build/release/aero_rt --pace asap --duration-s $dur --log $tmp/c.alog --quiet && cmp $tmp/b.alog $tmp/c.alog"
check "aero_replay verify" ./build/release/aero_replay verify "$tmp/a.alog"
check "aero_replay resim" ./build/release/aero_replay resim "$tmp/a.alog"
check "aero_replay resim-full" ./build/release/aero_replay resim-full "$tmp/a.alog"
check "python reader verify" python3 tools/aero_log.py verify "$tmp/a.alog"
check "golden log resim-full" ./build/release/aero_replay resim-full tests/golden/golden_0p5s.alog
check "json has latency + counters" python3 -c "import json,sys; d=json.load(open('$tmp/a.json')); l=d['latency_ns']; c=d['counters']; assert all(k in l for k in ('wake_jitter_ns','tick_to_cmd_ns','tick_total_ns','sched_to_cmd_ns')); assert c['hot_path_allocs']==0; print(c)"

step "6-8. saved results"
latest=$(ls -d bench/results/*/ 2>/dev/null | tail -1)
check "benchmark results present ($latest)" test -n "$latest" -a -f "${latest}rt.json" -a -f "${latest}ring.json" -a -f "${latest}mc.json"
check "perf results or recorded reason" test -f "${latest}perf.json"
check "Monte Carlo summary (10k) present" python3 -c "import json; d=json.load(open('results/mc_out/mc_summary.json')); assert d['scenarios']>=10000"
check "gate ablation present" python3 -c "import json; d=json.load(open('results/mc_ablation/mc_summary.json')); assert len(d['ablation']['arms'])>=2"

step "9-12. docs and hygiene"
for i in 1 2 3 4 5 6 7 8 9; do check "figure $i" sh -c "ls docs/figures/fig${i}_*.png >/dev/null"; done
check "README embeds figures" sh -c "[ \$(grep -c 'docs/figures/fig' README.md) -ge 9 ]"
check "README has design-notes section" grep -q "My design notes" README.md
check "no committed file > 1 MB except golden" sh -c "! git ls-files -z | xargs -0 du -k 2>/dev/null | awk '\$1 > 1024' | grep -v golden"
check "golden log < 400 KB" sh -c "[ \$(du -k tests/golden/golden_0p5s.alog | cut -f1) -lt 400 ]"
rm -rf "$tmp"
echo
[ $fails = 0 ] && echo "verify: all checks passed" || echo "verify: $fails check(s) failed"
exit $fails
