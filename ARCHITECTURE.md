# Robust Mapping Framework

The framework is a small control plane around GLIM's existing CPU/GPU odometry, preprocessing, IMU integration, sub-mapping and global-mapping threads. It does not replace GTSAM factors or invent measurements.

`glim/robust_mapping/robust_mapping.hpp` contains seven independent, dependency-light components:

1. `analyze_hessian`: finite/scale-safe diagonal information screening with condition and weak-direction reporting.
2. `PointCloudBudgetController`: bounded EWMA budget adaptation, with minimum/maximum limits and hysteresis.
3. `KeyframeBudget`: byte accounting and eviction scoring; referenced frames are protected.
4. `guard_constraint`: accept/downweight/reject decisions for overlap, residual, prediction agreement and duplicates.
5. `check_temporal`: scan/IMU interval coverage and ordering validation.
6. `BackpressureScheduler`: bounded FIFO with real-time task admission priority.
7. `Diagnostics`: bounded event buffer and CSV/JSON export.

The adaptive budget is connected to `CloudPreprocessor::preprocess_impl`; disabling `enable_adaptive_budget` preserves the prior sampling path. Temporal validation is connected to `IMUIntegration::integrate_imu` and is controlled by `sensors.enable_temporal_guard`. Degeneracy analysis is connected to the actual GICP Hessian linearization in `SubMapping`; degenerate information matrices receive only a bounded positive diagonal floor, preserving PSD semantics. Loop-constraint guarding is connected to `GlobalMappingPoseGraph::loop_detection_task`: rejected candidates never enter the persistent graph, while accepted odometry/IMU priors remain untouched. The byte budget is connected to `SubMappingPassthrough` keyframe insertion; accounting follows the retained `clone_wo_points()` object and uses the source `shared_ptr` live-count when protecting references. The scheduler is connected to `AsyncGlobalMapping`; submaps enter a FIFO pending queue and are admitted/drained in order when the bounded scheduler is full. Runtime diagnostics are populated by preprocessing and mapping events and can be exported through the bounded diagnostics API.

This is engineering telemetry and guarding, not a substitute for a full 6x6 optimizer Hessian or a proof of observability. The production integration should pass the actual registration Hessian and constraint metrics at their respective call sites.
