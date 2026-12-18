# Lightweight experiment protocol

The reproducible smoke benchmark is `tests/robust_mapping_tests.cpp`. It uses fixed literals and no downloaded dataset. Build and run:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_WITH_CUDA=OFF -DBUILD_WITH_VIEWER=OFF -DBUILD_WITH_OPENCV=OFF -DGLIM_BUILD_ROBUST_TESTS=ON
cmake --build build -j2
ctest --test-dir build --output-on-failure
```

When the full GLIM dependency stack is unavailable, the same tests can be configured from the repository root without weakening the production configuration:

```bash
cmake -S . -B build-robust-standalone -DCMAKE_BUILD_TYPE=Release -DGLIM_ROBUST_STANDALONE_ONLY=ON
cmake --build build-robust-standalone --config Release -j2
ctest --test-dir build-robust-standalone -C Release --output-on-failure
```

The test covers degeneracy classification, budget decrease/recovery, byte-budget eviction with reference protection, constraint rejection, temporal duplicate/coverage handling, queue backpressure and bounded diagnostics. It writes `robust_mapping_events.csv` and `.json` in the test working directory.

The reported values are test observations, not claims about a vehicle dataset: event capacity 3, scheduler limit 2, a 100-byte budget, 100-to-10,000 point bounds, and deterministic decision thresholds. End-to-end GLIM performance numbers require the local GTSAM/gtsam_points installation and a sensor sequence; no synthetic result is presented as real sensor performance.

The standalone benchmark run produced: fixed budget mean 10,000 points and 11.60 ms model latency; adaptive mean 7,862 points and 9.15779 ms model latency; model-estimated P50 latency 10 vs 7 ms; model-estimated P95 latency 20 vs 18 ms; controller overhead 2.662 microseconds for 20 updates; deterministic replay injected 100 faults and detected 100 by calling the guard modules. The geometry matrix classified normal/plane/corridor/sparse as `0/1/1/1` (expected labels), i.e. 4/4 correct on this deterministic smoke matrix. These are controller-level reproducible measurements, not claims of end-to-end SLAM accuracy. `robust_mapping_fault_replay 7 100` writes the corresponding CSV and JSON event streams.

The GLIM integration smoke now measures the real `CloudPreprocessor::preprocess` path twice on the same generated 1,600-point cloud, once with `enable_adaptive_budget=false` and once with it enabled. It writes `real_preprocess_timing.csv` with elapsed milliseconds and resulting point counts. This is a small generated-input timing check, not a vehicle or public-dataset benchmark.

Full GLIM CPU Release is the required CI path, with CUDA, Viewer and OpenCV disabled. The standalone component test is separate from the GLIM integration smoke; neither is presented as a large-dataset or GPU benchmark. On the current host, incremental full configuration was blocked because the temporary local Boost serialization prefix used by v1.0.0 had been cleaned; the dependency-free standalone test and benchmark were rerun successfully. CI remains the authoritative full-dependency validation.
