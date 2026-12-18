# GLIM Robust Mapping Framework

This lightweight extension adds degeneracy awareness, adaptive point budgets, memory-aware keyframe accounting, factor-constraint guarding, temporal consistency checks, mapping backpressure, and bounded runtime diagnostics/fault-test primitives.

It reuses GLIM's existing Eigen/GTSAM pipeline and adds no runtime dependency. Enable with `GLIM_ENABLE_ROBUST_MAPPING=ON` (default). The adaptive preprocessing controller is separately configurable with `preprocess.enable_adaptive_budget`; set it to `false` to retain the original sampling behavior.

See [ARCHITECTURE.md](ARCHITECTURE.md) and [EXPERIMENT_REPORT.md](EXPERIMENT_REPORT.md). The upstream license and copyright remain in [LICENSE](LICENSE).
