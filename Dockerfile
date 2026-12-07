# STARK (ICRA 2024) -- strongly coupled rigid/deformable simulation with IPC frictional contact.
# CPU-only (OpenMP). SymX JIT-compiles generated C++ at runtime, so g++ stays in the image.
#
# Build:   docker build --progress=plain -t osrr/interactivecomputergraphics__stark:demo .
#
# Demo (headless, self-terminating; prints "[demo] RESULT: PASS|FAIL"):
#          docker run --rm --cpus=3 -e OMP_NUM_THREADS=3 osrr/interactivecomputergraphics__stark:demo
#   - ctest (Catch2 rigid-body-constraint tests)
#   - gripper friction stick/slip sweep vs analytic a = g - 2*mu*F/m   (paper's gripper scene)
#   - inclined-plane friction sweep vs analytic a = g(sin t - mu cos t)
#   - upstream C++ example simple_grasp (full 7 s) + pystark examples (shortened)
#   - renders a few frames to PNG (matplotlib, offscreen) into /stark/build/output/png
#   Copy outputs out with:  -v $PWD/out:/out  (demo copies VTK/PNG/YAML logs to /out if mounted)
#
# Other entry points:
#          docker run --rm --cpus=3 osrr/...:demo /stark/build/stark_replication list
#          docker run --rm --cpus=3 osrr/...:demo /stark/build/stark_replication spinning_box_cloth
#          docker run --rm --cpus=3 osrr/...:demo ctest --test-dir /stark/build/stark_root --output-on-failure
#          docker run --rm --cpus=3 osrr/...:demo python3 /stark/pystark/examples/inflation.py
#
# Note: STARK compiles with -march=native (and SymX JIT too); the image is tuned to the build host CPU.
FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    PIP_NO_CACHE_DIR=1 \
    OMP_NUM_THREADS=3 \
    PYTHONPATH=/stark/pystark \
    MPLBACKEND=Agg

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates \
        python3 python3-dev python3-numpy python3-matplotlib python3-yaml bc \
    && rm -rf /var/lib/apt/lists/*

# Sources needed for the build only (demo scripts are copied after the build so editing them is cheap).
COPY CMakeLists.txt LICENSE README.md /stark/
COPY stark /stark/stark
COPY examples /stark/examples
COPY tests /stark/tests
COPY pystark /stark/pystark
COPY docker/replication /stark/docker/replication
WORKDIR /stark

ARG JOBS=3
RUN cmake -S docker/replication -B build \
        -DCMAKE_BUILD_TYPE=Release \
        -DSTARK_BUILD_EXAMPLES=ON -DSTARK_BUILD_TESTS=ON \
        -DSTARK_BUILD_PYTHON_BINDINGS=ON -DSTARK_PYTHON_EXECUTABLE=/usr/bin/python3 \
    && cmake --build build --parallel ${JOBS} \
    && ls -la build/stark_replication build/stark_root/examples/examples build/stark_root/tests/stark_tests pystark/pystark/

COPY docker /stark/docker
COPY CLAUDE.md /stark/
CMD ["bash", "/stark/docker/run_demo.sh"]
