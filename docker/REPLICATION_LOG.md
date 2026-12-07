---
venue: ICRA
year: 2024
repo: InteractiveComputerGraphics__stark
url: https://github.com/InteractiveComputerGraphics/stark
commit: 6c1da90
paper: "STARK: A Unified Framework for Strongly Coupled Simulation of Rigid and Deformable Bodies with Frictional Contact"
languages: C++, Python (pystark bindings)
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/replication/CMakeLists.txt, docker/replication/stark_replication.cpp, docker/run_demo.sh, docker/solver_stats.py, docker/render_frames.py
base_image: ubuntu:24.04
gpu_required: "no"
data: none (procedural scenes; upstream examples/res meshes bundled but unused by HEAD examples)
demo: ctest (13 Catch2 rigid-body-constraint cases), gripper stick/slip friction sweep and inclined-plane friction sweep against analytic Coulomb values, upstream simple_grasp C++ scene, pystark examples (shortened), solver statistics, offscreen PNG renders
run_command: docker build --progress=plain -t osrr/interactivecomputergraphics__stark:demo . && docker run --rm --cpus=3 -e OMP_NUM_THREADS=3 -v $PWD/out:/out osrr/interactivecomputergraphics__stark:demo
result: partial
result_detail: "ctest 1/1 (13 cases) passed; gripper sweep 5/5 within tolerance at dt=5 ms (a_sim 2.012/0.983/0.509 vs analytic 2/1/0.5 m/s^2 for mu 0.8/0.9/0.95; holds for mu 1.05/1.2 with 0.9/0.6 mm/s creep vs 0.95/0.83 predicted by the IPC eps_v=1 mm/s smoothing); incline sweep 5/5 (3.205/1.504/0.233 vs 3.206/1.507/0.232 m/s^2; sticks for mu >= tan30); at the default dt=1/30 s the gripper is too sticky (mu=0.95 holds, mu=0.8 gives 1.33 instead of 2 m/s^2); all 12 upstream C++ examples and 3 pystark scripts ran"
fixes: none needed in upstream code; wrapper CMake project adds a driver that #includes examples/main.cpp (main renamed) so scenes run by name with redirected output; benchmarks set n_threads explicitly (upstream default is omp_get_max_threads()/2); pystark example copies get absolute output paths and shorter durations (sed on temp copies)
image_size: 989 MB
build_minutes: 4
work_minutes: 50
date: "2026-12-07"
---

## Summary
STARK is a C++20 simulator with Python bindings (`pystark`). It couples rods, cloth/shells, tetrahedral FEM solids and articulated rigid bodies in one implicit Newton solve, with IPC frictional contact. Its energies are SymX symbolic expressions: SymX differentiates them and JIT-compiles the generated C++ with `g++ -O3 -march=native` at run time, so the image keeps the compiler. It runs on CPU only, with OpenMP.

The repository at HEAD (2026-05) builds cleanly in an Ubuntu 24.04 container, together with the Catch2 tests and the nanobind Python bindings. The demo checks the paper's main physical claim: frictional grasping follows static-friction analysis. It does this with two Coulomb benchmarks that have analytic answers.

- **Gripper.** This is upstream's `simple_grasp` scene, swept over mu. A soft FEM cube is held by two fingers. Each finger is a prismatic press capped at 5 N, and the cube weighs 10 N, so the threshold is mu = 1.
- **Inclined plane.** A rigid box sits on a rigid 30 degree slope.

With a 5 ms time step every case matches the analytic answer: sliding accelerations within 2% and sticking exactly above the threshold. Even the creep of a held object matches the IPC smoothing law. With STARK's default 33 ms maximum step, friction is visibly over-sticky. The paper's own robot scenes (Kobuki robot and towel, Franka hand and cup) are not in this version of the repository.

## Repository
- HEAD `6c1da90` (2026-05-23, "test tolerance update"). The local clone is shallow. The full history has 39 commits: the first public code is from 2024-07-01 (`4c8686d`), after the ICRA paper in May 2024.
- **Dependencies are vendored in the tree**, not submodules and not FetchContent: `stark/extern/symx` (with Eigen, fmt, BlockedSparseMatrix and picoSHA2 bundled), TriangleMeshCollisionDetection, TriangleMeshDistance, vtkio, tinyobjloader, par_shapes, and `tests/extern/Catch2`. SymX therefore has no separate commit; it is the copy in this tree. Only nanobind (tag v2.12.0) is fetched from GitHub by CMake FetchContent, for pystark.
- **Examples.**
  - `examples/main.cpp` holds 11 scenes plus `rb_constraints_all`, all run in sequence from `main()`. They include `simple_grasp`, `spinning_box_cloth`, `twisting_cloth`, `deformable_and_rigid_collisions`, `attachments` and `magnetic_deformables_implicit`.
  - `pystark/examples` has 5 scripts.
  - `tests/rb_constraints.cpp` has 13 Catch2 cases.
  - CI (GitHub Actions) builds and runs ctest on Ubuntu, macOS and Windows.
- **Paper scenes.**
  - **Kobuki and towel** (16 runs, Table I): its source was only in `examples/_old/kobuki.cpp`, which uses the pre-refactor `stark::models::Simulation` API and was never compiled by CMake. It was deleted in commit `7847f4a` ("Delete outdated examples", 2024-07-15). It also needs the Kobuki collision meshes.
  - **Franka hand grasping a PET cup with steel balls**: its source was in `examples/_old/gripper.cpp`, in the same situation.
  - **The available counterpart is `simple_grasp`.** It is a parallel gripper with a force-capped implicit press and a Coulomb stick/slip threshold. This is the same mechanism as the paper's cup analysis ("2.8 N pull vs theoretical 2.5 N static friction threshold given 5 N pressure and mu=0.5").
- **API differences from the 2024 code.**
  - `stark::models::Simulation` became `stark::Simulation`, with handler objects (`presets->rigidbodies->add_box` returns a vertices/triangles/handler struct).
  - There is a `GlobalParams` builder for contact.
  - Settings are grouped as `settings.output/simulation/newton/execution`.
  - The Python bindings moved from pybind11 to nanobind.

## Steps
1. **Read the code.** I read the README, the CMake files, `examples/main.cpp` and the tests, and fetched the paper PDF (from the README link) to find the experiments. I cloned the full history (blob-less) into the scratch dir to look for the paper's scenes: they are in `examples/_old` at `4c8686d` and were removed in `7847f4a`.
2. **Dockerfile.** Based on `ubuntu:24.04` with `build-essential`, cmake, git, python3-dev, numpy, matplotlib, pyyaml and bc. It configures `docker/replication/CMakeLists.txt`, a wrapper that does `add_subdirectory(<repo root>)` with examples, tests and Python bindings ON. It also builds `stark_replication`. Build runs with `--parallel 3`.
3. **First build** failed only in my own driver (`'fmt' has not been declared`): fixed by adding `#include <fmt/format.h>`. A `.dockerignore` trick to copy the demo scripts last does not work (BuildKit applies `.dockerignore` to every COPY). The fix was to COPY only the source dirs before the build and `docker/` after it. A clean build takes about 3.5 min (CMake build step 176 s); the image is 989 MB.
4. **Driver `docker/replication/stark_replication.cpp`.**
   - Includes upstream `examples/main.cpp` unchanged with `#define main stark_upstream_examples_main`, so any upstream scene runs by name. `OUTPUT_PATH` comes from `STARK_OUTPUT`.
   - Adds `grasp_sweep`: the `simple_grasp` parameters, n=5 grid, 1 s squeeze without gravity, 0.5 s gravity ramp to 10 m/s², then 1 s hold. Acceleration is the least-squares slope of the mean vertex velocity while the cube is still between the pads. Creep is the mean centroid velocity over the last 0.5 s.
   - Adds `incline_sweep`: a 0.1 m rigid box on a fixed 1 x 4 x 0.1 m rigid slope at 30 degrees. Acceleration comes from a quadratic fit of the along-slope displacement.
   - Contact thickness is 1 mm, eps_v is 1 mm/s and min contact stiffness is 1e7 (as upstream `simple_grasp`). Env vars: `STARK_MAX_DT`, `STARK_THREADS`, `STARK_TAG`.
5. **First sweep at the default dt (1/30 s).** mu=0.8 gave a = 1.33 instead of 2.0, and mu=0.95 stuck after a short slide, although analytically it should slide at 0.5 m/s². With `STARK_MAX_DT=0.005` all cases matched. The PASS criterion uses 5 ms; the default-dt sweep is kept as an informational section. It is a time-discretization effect of IPC friction with lagged normal forces.
6. **Stick criterion.** For mu=1.05 and 1.2 the instantaneous mean vertex velocity oscillates by ±mm/s, because the cube is undamped (`elasticity_only = true`), and that tripped my first criterion. I switched to the mean centroid velocity over the last 0.5 s. I checked STARK's friction potential (`EnergyFrictionalContact::_friction_potential`, default `IPCFrictionType::C0`): below eps_v the friction force is linear in slip speed. A held object should therefore creep at eps_v·(needed/available friction), and the driver now prints that analytic creep next to the simulated one.
7. **Rendering.** `render_frames.py` (legacy binary VTK reader plus matplotlib Agg `Poly3DCollection`, boundary faces of tets) first produced 0 PNGs because the parser stopped at the `DATASET` line; fixed.
8. **Final demo run and full upstream example run.** I ran the final demo (`[demo] RESULT: PASS`, 163 s wall), then separately all 11 remaining upstream C++ scenes at full length, one by one.

## Result
Final demo (`docker run --rm --cpus=3 -e OMP_NUM_THREADS=3 ...`). Host load before/after: 14.13 / 7.48 (1-min average). The host is shared, so timings are indicative.

```
1/1 Test #1: stark_tests ......................   Passed   23.29 sec
100% tests passed, 0 tests failed out of 1

=== gripper stick/slip (m=1 kg, g=10, press 5 N per finger; threshold mu=1) ===   [dt = 5 ms]
case                      mu  a_analytic     a_sim   disp[m]  v_end[m/s] v_creep_ana  regime  wall[s]  steps    ok
grasp_mu_0.80_dt5ms     0.80      2.0000    2.0116    2.6718     4.46630         nan   slide     25.6    501  PASS
grasp_mu_0.90_dt5ms     0.90      1.0000    0.9825    1.4489     2.47942         nan   slide      1.9    501  PASS
grasp_mu_0.95_dt5ms     0.95      0.5000    0.5094    0.5839     0.93648         nan   slide      1.9    501  PASS
grasp_mu_1.05_dt5ms     1.05      0.0000   -0.0451    0.0109     0.00090     0.00095   stick      1.5    501  PASS
grasp_mu_1.20_dt5ms     1.20      0.0000   -0.0098    0.0031     0.00059     0.00083   stick      1.4    501  PASS
[bench] ... 5/5 cases PASS

=== same, STARK default max dt = 1/30 s (informational) ===
grasp_mu_0.80_dt33ms    0.80      2.0000    1.3269    1.8106     2.84039         nan   slide      0.4     75  FAIL
grasp_mu_0.90_dt33ms    0.90      1.0000    0.3120    0.2920     0.38855         nan   slide      0.5     75  FAIL
grasp_mu_0.95_dt33ms    0.95      0.5000   -0.0686    0.0161     0.00089         nan   slide      0.3     75  FAIL
grasp_mu_1.05_dt33ms    1.05      0.0000   -0.0288    0.0054     0.00092     0.00095   stick      0.3     75  PASS
grasp_mu_1.20_dt33ms    1.20      0.0000   -0.0100    0.0020     0.00088     0.00083   stick      0.2     75  PASS

=== inclined plane theta=30 deg (tan=0.5774) ===   [dt = 5 ms]
incline_mu_0.20_dt5ms   0.20      3.2059    3.2048    1.6191     3.21319         nan   slide      0.1    201  PASS
incline_mu_0.40_dt5ms   0.40      1.5067    1.5041    0.7733     1.52106         nan   slide      0.1    201  PASS
incline_mu_0.55_dt5ms   0.55      0.2324    0.2332    0.1496     0.26044         nan   slide      0.1    201  PASS
incline_mu_0.60_dt5ms   0.60      0.0000   -0.0082    0.0070     0.00117     0.00096   stick      0.1    201  PASS
incline_mu_0.80_dt5ms   0.80      0.0000   -0.0000    0.0028     0.00036     0.00072   stick      0.1    201  PASS
[bench] inclined plane theta=30 deg (tan=0.5774): 5/5 cases PASS
(default dt: slide cases 3.195/1.500/0.230 m/s^2 still match; mu=0.6 shows a -0.15 m/s^2 fit artefact from the initial drop -> 4/5)

[demo] RESULT: PASS
```

The first case of each table includes the one-time SymX JIT compilation of the kernels: about 25 s for the gripper and about 23 s for the `inertia` test.

**Upstream `simple_grasp`** (full 7 s, default settings): 211 steps, 1041 DOFs, 438 Newton iterations (2.1 per step, max 16), 41.8 s wall including JIT. The cube's centroid z read from the VTK frames: 0 m at t=2 s, -0.0153 m at t=4 s and t=5 s (held at mu=1.05 after settling), -0.08 m at 5.5 s, -0.34 m at 6 s, -6.4 m at 7 s (slides and falls after mu drops to 0.95). This is the behaviour described in the scene's comment.

**pystark:**

| Script | Result |
|---|---|
| `pystark.run_test_sim()` (hanging cloth 32x32, 1 s) | OK, 5.2 Newton iterations per step |
| `inflation.py` (1 s) | 2.0 s wall |
| `spinning_box_cloth.py` (shortened from 10 s to 1.5 s) | 36 s wall, 26 Newton iterations per step, 702 ms per step |

**All upstream C++ examples at full length** (separate run, one container, `--cpus=3`; host load 6.87 at start and 8.01 at end). Wall times include the JIT compilation of each new energy:

| scene | sim t [s] | steps | Newton | Newton/step | CG/Newton | wall [s] | ms/step |
|---|---|---|---|---|---|---|---|
| rb_constraints_all (13 scenes) | 3.0 each | 1501 each | – | – | – | 23.2 | – |
| hanging_net | 5.0 | 151 | 161 | 1.07 | 19 | 0.1 | 0.95 |
| hanging_cloth | 5.0 | 151 | 635 | 4.21 | 94 | 3.9 | 26 |
| hanging_deformable_box | 5.0 | 151 | 302 | 2.00 | 49 | 6.7 | 44 |
| attachments | 5.0 | 151 | 755 | 5.00 | 134 | 4.7 | 31 |
| quasistatic_column_extrusion | 2.0 | 2 | 46 | 23 | 108 | 39.0 | 19114 |
| hanging_box_with_composite_material | 8.0 | 241 | 279 | 1.16 | 149 | 10.3 | 42 |
| deformable_and_rigid_collisions | 5.0 | 151 | 435 | 2.88 | 36 | 41.6 | 275 |
| spinning_box_cloth | 10.0 | 301 | 5613 | 18.65 | 116 | 96.1 | 319 |
| twisting_cloth | 5.0 | 151 | 1205 | 7.98 | 210 | 25.3 | 167 |
| magnetic_deformables_implicit | 7.0 | 211 | 2198 | 10.42 | 35 | 93.4 | 442 |
| simple_grasp (demo run) | 7.0 | 211 | 438 | 2.08 | 49 | 41.8 | 198 |

**Paper comparison.** The paper reports only qualitative outcomes (Table I: 16/16 robot-towel outcomes reproduced) and runtimes on a 32-core Threadripper PRO 5975WX:

| Paper scene | Paper runtime | Comparison here |
|---|---|---|
| 16 towel runs | about 6 h total | not runnable (scene not in HEAD) |
| Franka cup scene (16 s simulated) | 60 min | not runnable (scene not in HEAD) |
| Franka cup grasp phase (first 2 s) | 5 min | not runnable (scene not in HEAD) |
| Static-friction argument | – | reproduced by the gripper and incline sweeps: sliding/sticking switches exactly at the analytic threshold, and sliding accelerations are within 2% at dt = 5 ms |

PNG renders (matplotlib, offscreen) of simple_grasp, spinning_box_cloth, inflation, grasp_mu_0.95 and incline_mu_0.40 (3 frames each, 15 files) are written to `/out/png`. Trajectory CSVs, sweep CSVs, STARK YAML logs and VTK frames are written to `/out`.

## How to reproduce
```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/InteractiveComputerGraphics__stark.git
cd InteractiveComputerGraphics__stark
docker build --progress=plain -t osrr/interactivecomputergraphics__stark:demo .     # about 4 min with 3 jobs; needs GitHub access for nanobind
mkdir -p out
docker run --rm --cpus=3 -e OMP_NUM_THREADS=3 -v $PWD/out:/out osrr/interactivecomputergraphics__stark:demo
#   -> prints the tables above and "[demo] RESULT: PASS"; outputs in ./out (png/, *_traj.csv, *_sweep*.csv, VTK, YAML)
# Individual pieces:
docker run --rm --cpus=3 osrr/interactivecomputergraphics__stark:demo /stark/build/stark_replication list
docker run --rm --cpus=3 -e STARK_MAX_DT=0.005 -e STARK_THREADS=3 osrr/interactivecomputergraphics__stark:demo \
    /stark/build/stark_replication grasp_sweep 5 1.0 0.8 0.9 0.95 1.05 1.2
docker run --rm --cpus=3 -e STARK_MAX_DT=0.005 osrr/interactivecomputergraphics__stark:demo \
    /stark/build/stark_replication incline_sweep 30 1.0 0.2 0.4 0.55 0.6 0.8
docker run --rm --cpus=3 osrr/interactivecomputergraphics__stark:demo /stark/build/stark_replication spinning_box_cloth
docker run --rm --cpus=3 -e DEMO_FULL=1 osrr/interactivecomputergraphics__stark:demo   # plus all upstream C++ examples (about 6 more min)
```

## Limitations / notes
- **Paper scenes not available.** The Kobuki/towel validation (Table I) and the Franka cup grasp cannot be rerun: their code was only in `examples/_old` (pre-refactor API, never built, deleted in July 2024), and the robot/towel/cup assets and real-world data are not in the repository. The replication instead tests the same physics (force-capped gripper + Coulomb threshold) with analytic references.
- **Time-step sensitivity.** At STARK's default `max_time_step_size` = 1/30 s, friction in the gripper scene is over-sticky. mu=0.95 holds although it should slide at 0.5 m/s², and sliding accelerations are 35-70% too low. With 5 ms, results match analytics within 2%. Upstream `simple_grasp` at the default dt still slides at mu=0.95 when the friction is switched while already holding, so the outcome near the threshold depends on history at large dt.
- **Creep.** Holding is not perfect sticking: with eps_v = 1 mm/s the held cube creeps at 0.6–0.9 mm/s (analytic 0.83–0.95 mm/s), as the paper notes ("perfect sticking cannot be captured").
- **Contact counts** are not written to STARK's YAML log or console at HEAD, so they are not reported. Newton/CG iterations, steps and timers are.
- **Threads.** STARK's default `n_threads` is `omp_get_max_threads()/2`, so with `OMP_NUM_THREADS=3` the upstream examples use 1 thread. The benchmarks set `STARK_THREADS=3`. All containers ran with `--cpus=3`.
- **Portability.** STARK and SymX JIT compile with `-march=native`, so the image is tuned to the build host's CPU. Rebuild on another machine rather than moving the image.
- **pystark examples not run:** `boxes_on_cloth.py` (64x64 cloth + 24 boxes, 10 s), `twisting_cloth.py` and `viscoelasticity.py`, for time. Their C++ counterparts (twisting_cloth) ran.
- **Upstream files were not modified.** The pystark scripts are copied to a temp dir and edited there (output paths, duration).

## Reviewer note (result changed from success to partial)

The current STARK builds, its tests and all upstream examples run, and the friction sweeps written for this
replication (gripper and inclined plane) match analytic accelerations at dt = 5 ms. However, the paper's own
robotics scenes (the Kobuki robot dragging a towel and the Franka hand grasping a cup) were not run: they were
removed from the repository in July 2024, and the paper-era commit was not checked out. At STARK's default time
step (1/30 s) the gripper friction results are wrong (mu = 0.95 sticks when it should slide; 1.33 vs 2 m/s² at
mu = 0.8). With the paper's scenes replaced by the replication's own tests, the result is partial.
