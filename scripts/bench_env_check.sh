#!/usr/bin/env bash
# Prints the benchmark environment (run before aero_bench; output is attached to results).
# Usage: scripts/bench_env_check.sh [OUT_FILE]
set -u
out="${1:-/dev/stdout}"
{
  echo "date_utc: $(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "host: $(hostname)"
  echo "kernel: $(uname -srm)"
  if [ -r /proc/cpuinfo ]; then
    echo "cpu_model: $(grep -m1 'model name' /proc/cpuinfo | cut -d: -f2- | sed 's/^ //')"
    echo "logical_cpus: $(nproc)"
    echo "cpu_flags_avx2: $(grep -qw avx2 /proc/cpuinfo && echo yes || echo no)"
    echo "cpu_flags_avx512f: $(grep -qw avx512f /proc/cpuinfo && echo yes || echo no)"
    echo "hypervisor_flag: $(grep -qw hypervisor /proc/cpuinfo && echo yes || echo no)"
  fi
  if command -v systemd-detect-virt >/dev/null 2>&1; then
    echo "virtualization: $(systemd-detect-virt 2>/dev/null || true)"
  elif [ -f /.dockerenv ] || grep -qa docker /proc/1/cgroup 2>/dev/null; then
    echo "virtualization: container"
  fi
  gov=/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor
  echo "governor: $( [ -r $gov ] && cat $gov || echo unavailable)"
  if [ -r /sys/devices/system/cpu/intel_pstate/no_turbo ]; then
    echo "turbo: $( [ "$(cat /sys/devices/system/cpu/intel_pstate/no_turbo)" = 0 ] && echo on || echo off)"
  elif [ -r /sys/devices/system/cpu/cpufreq/boost ]; then
    echo "turbo: $( [ "$(cat /sys/devices/system/cpu/cpufreq/boost)" = 1 ] && echo on || echo off)"
  else
    echo "turbo: unknown"
  fi
  echo "smt_active: $(cat /sys/devices/system/cpu/smt/active 2>/dev/null || echo unknown)"
  echo "isolcpus: $(cat /sys/devices/system/cpu/isolated 2>/dev/null || echo unknown)"
  echo "nohz_full: $(cat /sys/devices/system/cpu/nohz_full 2>/dev/null || echo unknown)"
  echo "loadavg: $(cut -d' ' -f1-3 /proc/loadavg 2>/dev/null)"
  echo "perf_event_paranoid: $(cat /proc/sys/kernel/perf_event_paranoid 2>/dev/null || echo unavailable)"
  echo "perf_binary: $(command -v perf || echo missing)"
  echo "rtprio_limit: $(ulimit -r 2>/dev/null)"
  echo "memlock_limit_kb: $(ulimit -l 2>/dev/null)"
  echo "clocksource: $(cat /sys/devices/system/clocksource/clocksource0/current_clocksource 2>/dev/null || echo unknown)"
  echo "compilers: $(g++ --version 2>/dev/null | head -1); $(clang++ --version 2>/dev/null | head -1)"
} > "$out"
