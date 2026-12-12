# Thin wrapper around CMake presets and the result scripts.
PRESET ?= release
JOBS ?= $(shell nproc 2>/dev/null || sysctl -n hw.ncpu)
RESULTS ?= $(lastword $(sort $(wildcard bench/results/*)))
BENCH_DIR ?= bench/results/$(shell hostname | tr -c 'A-Za-z0-9\n-' '_')_$(shell date -u +%Y%m%d)_$(shell git rev-parse --short=7 HEAD)
BENCH_ARGS ?=

.PHONY: build test test-all asan tsan native clean mc bench figures summary verify
build:
	cmake --preset $(PRESET) >/dev/null && cmake --build --preset $(PRESET) -j $(JOBS)
test: build
	ctest --test-dir build/$(PRESET) -LE slow --output-on-failure -j $(JOBS)
test-all: build
	ctest --test-dir build/$(PRESET) --output-on-failure -j $(JOBS)
asan:
	$(MAKE) test PRESET=asan-ubsan
tsan:
	$(MAKE) test PRESET=tsan
native:
	$(MAKE) test PRESET=release-native
clean:
	rm -rf build

# 10,000 x 60 s statistics run and the three-arm gate ablation (summaries kept in results/).
mc:
	$(MAKE) build PRESET=release
	./build/release/aero_mc --scenarios 10000 --horizon-s 60 --per-scenario-csv --out results/mc_out
	./build/release/aero_mc --scenarios 10000 --horizon-s 60 --ablate-gate --out results/mc_ablation

# Benchmarks on the bench preset (-O3 -march=native). Override sizes with BENCH_ARGS.
bench:
	$(MAKE) build PRESET=bench
	mkdir -p $(BENCH_DIR)
	scripts/bench_env_check.sh $(BENCH_DIR)/env.txt
	./build/bench/aero_bench all --out $(BENCH_DIR) $(BENCH_ARGS)
	scripts/perf_stat.sh $(BENCH_DIR) build/bench
	python3 tools/make_summary.py $(BENCH_DIR)

figures:
	./build/release/aero_rt --config config/default.cfg --pace asap --duration-s 60 --warmup-s 0 --cohort turb_only \
	  --seed 20261211 --scenario-id 3 --log /tmp/aero_traj.alog --quiet
	./build/release/aero_replay refs /tmp/aero_traj.alog --config config/default.cfg \
	  --override scenario_cohort=turb_only --decimate 10 > /tmp/aero_traj_refs.csv
	python3 tools/plot.py --bench $(RESULTS) --mc results/mc_out --ablation results/mc_ablation \
	  --log /tmp/aero_traj.alog --refs /tmp/aero_traj_refs.csv --out docs/figures

summary:
	python3 tools/make_summary.py $(RESULTS) --mc-summary results/mc_out --ablation results/mc_ablation \
	  --readme README.md --resume-notes RESUME_NOTES.md

verify:
	scripts/verify.sh
