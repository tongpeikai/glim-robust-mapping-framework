# Changelog

## Robust Mapping Framework

- Added seven bounded robustness components under `include/glim/robust_mapping`.
- Connected adaptive point budgeting to the real cloud preprocessing path.
- Added deterministic CTest coverage and CSV/JSON diagnostic output.
- Added architecture and experiment reproducibility notes.
## v1.0.1

- Replaced Release-unsafe `assert` checks with explicit test failures.
- Made adaptive-budget recovery work with the documented latency-only feedback mode.
- Added finite/symmetric/negative-information protection to Hessian screening.
- Connected temporal coverage validation to IMU integration and made fault replay call the real guard modules.
- Added real GLIM preprocessing timing output and clarified model-estimated latency limitations.

## v1.0.2

- Preserved FIFO ordering for pending asynchronous submaps when the bounded scheduler is full.
- Accounted keyframe bytes using the retained clone object and used live shared-pointer counts for reference protection.
- Corrected the experiment report to identify CI as standalone component validation; full GLIM CPU validation remains environment-dependent.

