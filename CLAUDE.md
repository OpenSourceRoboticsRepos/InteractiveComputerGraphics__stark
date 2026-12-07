# CLAUDE.md

## What this is

STARK (ICRA 2024, Fernández-Fernández et al., "STARK: A Unified Framework for Strongly Coupled
Simulation of Rigid and Deformable Bodies with Frictional Contact"): a C++20 simulator (with Python
bindings `pystark`) for rods, cloth/shells, tetrahedral FEM solids and articulated rigid bodies,
coupled in one implicit Newton solve with IPC frictional contact. Physics models are SymX symbolic
energies; SymX differentiates them and **JIT-compiles generated C++ at runtime** (`g++ ... -shared -O3
-march=native`), so a working compiler is needed at run time. CPU-only (OpenMP), no GPU.

## Build

```bash
cmake -S . -B build -DSTARK_BUILD_TESTS=ON -DSTARK_BUILD_PYTHON_BINDINGS=ON -DSTARK_PYTHON_EXECUTABLE=$(which python3)
cmake --build build --parallel 3
ctest --test-dir build --output-on-failure        # Catch2 rigid-body-constraint tests (13 cases)
build/examples/examples                           # runs ALL C++ example scenes in sequence (long)
PYTHONPATH=pystark python3 pystark/examples/inflation.py
```

Dependencies are vendored in-tree (no git submodules, no separate commits): `stark/extern/{symx,
TriangleMeshCollisionDetection,TriangleMeshDistance,vtkio,tinyobjloader,par_shapes}`; SymX bundles
Eigen, fmt, BlockedSparseMatrix, picoSHA2; `tests/extern/Catch2`. Only nanobind v2.12.0 is fetched by
CMake FetchContent (GitHub) for pystark.

## Run / outputs

- Scenes are C++ functions (`examples/main.cpp`, durations hard-coded) or Python scripts
  (`pystark/examples`). Output per scene: legacy binary VTK per mesh and frame, a `.yaml` log
  (time steps, Newton/CG iterations, timers), a `.log`, and a console summary.
- Generated kernels are cached in `settings.output.codegen_directory`; the first run of a new energy
  compiles them (tens of seconds).
- Threads: `settings.execution.n_threads` defaults to `omp_get_max_threads()/2`.
- Time step: `settings.simulation.max_time_step_size` defaults to 1/30 s (adaptive below that).
  Friction is IPC-smoothed (`friction_stick_slide_threshold` = eps_v; default C0 smoothing): stuck
  objects creep at about eps_v * (needed/available friction).

## Architecture

- `stark/src/core`: `Stark` (time loop, adaptive dt, Newton via SymX), `Settings`, event scripts.
- `stark/src/models`: `Simulation` facade with `deformables` (point dynamics, line/surface/volume
  energies, prescribed positions), `rigidbodies` (inertia + constraint library: fix, hinge, slider,
  prismatic press, motors with force caps, springs, limits), `interactions` (IPC contact + friction,
  attachments), `presets` (grid/box/mesh helpers).
- `pystark/cpp`: nanobind bindings mirroring the C++ API.

## Docker (replication)

- `Dockerfile` (ubuntu:24.04, gcc 13.3, CMake 3.28, Python 3.12) builds the unmodified tree through
  `docker/replication/CMakeLists.txt`, a wrapper that adds the repo root as a subdirectory and also
  builds `stark_replication` (`docker/replication/stark_replication.cpp`). That driver `#include`s
  `examples/main.cpp` (its `main` renamed) to run any upstream scene by name, and adds two friction
  benchmarks with analytic references: `grasp_sweep` (gripper stick/slip, threshold mu = 1) and
  `incline_sweep` (rigid box on a 30 deg slope, threshold mu = tan 30). Env: `STARK_OUTPUT`,
  `STARK_THREADS`, `STARK_MAX_DT`, `STARK_TAG`.
- `docker/run_demo.sh` (default CMD): ctest, both sweeps (dt 5 ms = PASS criterion; default dt for
  information), upstream `simple_grasp`, pystark examples (shortened copies), solver statistics
  (`docker/solver_stats.py`), PNG rendering (`docker/render_frames.py`, matplotlib Agg); prints
  `[demo] RESULT: PASS|FAIL`. `DEMO_FULL=1` additionally runs all upstream C++ examples.

```bash
docker build --progress=plain -t osrr/interactivecomputergraphics__stark:demo .
docker run --rm --cpus=3 -e OMP_NUM_THREADS=3 -v $PWD/out:/out osrr/interactivecomputergraphics__stark:demo
docker run --rm --cpus=3 osrr/interactivecomputergraphics__stark:demo /stark/build/stark_replication list
```

The paper's own scenes (Kobuki robot vs towel, Franka hand grasping a cup) are not in this version of
the repository (they lived in `examples/_old/` with a pre-refactor API, never built by CMake, and were
deleted in July 2024, commit 7847f4a).
