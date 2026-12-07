#!/usr/bin/env bash
# Headless STARK replication demo. Prints "[demo] RESULT: PASS|FAIL".
# Env: OMP_NUM_THREADS (default 3), STARK_THREADS (threads for the benchmark scenes, default = OMP_NUM_THREADS),
#      DEMO_FULL=1 also runs the full upstream C++ example suite (all_upstream; long).
set -u
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-3}
export STARK_THREADS=${STARK_THREADS:-$OMP_NUM_THREADS}
export STARK_OUTPUT=${STARK_OUTPUT:-/stark/build/output}
BIN=/stark/build/stark_replication
mkdir -p "$STARK_OUTPUT"
fail=0
step() { echo; echo "[demo] ===== $* ====="; }
timeit() { local t0=$(date +%s.%N); "$@"; local rc=$?; local t1=$(date +%s.%N); echo "[demo] '$*' rc=$rc wall=$(echo "$t1 - $t0" | bc -l | xargs printf '%.1f') s"; return $rc; }

echo "[demo] host load: $(cat /proc/loadavg)  nproc=$(nproc)  OMP_NUM_THREADS=$OMP_NUM_THREADS"
echo "[demo] compiler for SymX JIT: $(g++ --version | head -1)"

step "1. Catch2 tests (rigid body constraints, 13 cases)"
timeit ctest --test-dir /stark/build/stark_root --output-on-failure || fail=1

step "2. Gripper stick/slip sweep (soft FEM cube held by two capped-force fingers), dt = 5 ms"
STARK_TAG=_dt5ms STARK_MAX_DT=0.005 timeit $BIN grasp_sweep 5 1.0 0.8 0.9 0.95 1.05 1.2 > $STARK_OUTPUT/grasp_sweep_dt5ms.log 2>&1 || fail=1
grep -A8 "^=== gripper" $STARK_OUTPUT/grasp_sweep_dt5ms.log; grep "^\[demo\]" $STARK_OUTPUT/grasp_sweep_dt5ms.log

step "2b. Same sweep with STARK's default max dt = 1/30 s (informational, not part of PASS)"
STARK_TAG=_dt33ms timeit $BIN grasp_sweep 5 1.0 0.8 0.9 0.95 1.05 1.2 > $STARK_OUTPUT/grasp_sweep_dt33ms.log 2>&1
grep -A8 "^=== gripper" $STARK_OUTPUT/grasp_sweep_dt33ms.log; grep "^\[demo\]" $STARK_OUTPUT/grasp_sweep_dt33ms.log

step "3. Inclined plane sweep (rigid box on rigid 30 deg slope, rigid-rigid IPC friction), dt = 5 ms"
STARK_TAG=_dt5ms STARK_MAX_DT=0.005 timeit $BIN incline_sweep 30 1.0 0.2 0.4 0.55 0.6 0.8 > $STARK_OUTPUT/incline_sweep_dt5ms.log 2>&1 || fail=1
grep -A8 "^=== inclined" $STARK_OUTPUT/incline_sweep_dt5ms.log; grep "^\[demo\]" $STARK_OUTPUT/incline_sweep_dt5ms.log

step "3b. Same incline sweep with default max dt = 1/30 s (informational, not part of PASS)"
STARK_TAG=_dt33ms timeit $BIN incline_sweep 30 1.0 0.2 0.4 0.55 0.6 0.8 > $STARK_OUTPUT/incline_sweep_dt33ms.log 2>&1
grep -A8 "^=== inclined" $STARK_OUTPUT/incline_sweep_dt33ms.log; grep "^\[demo\]" $STARK_OUTPUT/incline_sweep_dt33ms.log

step "4. Upstream C++ example simple_grasp (full 7 s scene, default settings)"
timeit $BIN simple_grasp > $STARK_OUTPUT/simple_grasp.log 2>&1 || fail=1
sed -n '/= Summary =/,/Projected/p' $STARK_OUTPUT/simple_grasp.log; grep '^\[demo\]\|\[scene\]' $STARK_OUTPUT/simple_grasp.log

step "5. pystark examples (shortened copies; originals untouched)"
PYTMP=$(mktemp -d)
cp /stark/pystark/examples/*.py "$PYTMP"/
# Shorten: spinning_box_cloth 10 s -> 1.5 s, inflation stays 1 s.
sed -i 's/^duration = 10.0/duration = 1.5/' "$PYTMP/spinning_box_cloth.py"
sed -i "s#build_dir = .*#build_dir = '/stark/build'#; s#include_path = .*#include_path = '/stark/pystark'#" "$PYTMP"/*.py
grep -q 'output_directory = "output_folder"' "$PYTMP/spinning_box_cloth.py" && \
  sed -i 's#"output_folder"#"/stark/build/output/py_spinning_box_cloth"#; s#"codegen_folder"#"/stark/build/output/codegen_py"#' "$PYTMP/spinning_box_cloth.py"
(cd "$PYTMP" && timeit python3 -c "import pystark; pystark.run_test_sim(); print('[demo] pystark.run_test_sim OK')") || fail=1
for ex in inflation spinning_box_cloth; do
  (cd "$PYTMP" && timeit python3 -I "$PYTMP/$ex.py" 2>&1 | tail -n 12) ; [ ${PIPESTATUS[0]} -eq 0 ] || fail=1
done

step "5b. Solver statistics per scene (from STARK YAML logs)"
python3 /stark/docker/solver_stats.py "$STARK_OUTPUT"

step "6. Render frames to PNG (matplotlib Agg, offscreen)"
python3 /stark/docker/render_frames.py "$STARK_OUTPUT" "$STARK_OUTPUT/png" simple_grasp spinning_box_cloth inflation grasp_mu_0.95_dt5ms incline_mu_0.40_dt5ms || echo "[demo] (rendering failed, non-fatal)"

if [ "${DEMO_FULL:-0}" = "1" ]; then
  step "7. Full upstream C++ example suite"
  timeit $BIN all_upstream || fail=1
fi

if [ -d /out ]; then
  echo "[demo] copying outputs to /out"
  cp -r "$STARK_OUTPUT"/. /out/ 2>/dev/null
  rm -rf /out/codegen /out/codegen_py
fi
echo "[demo] host load at end: $(cat /proc/loadavg)"
if [ $fail -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $fail
