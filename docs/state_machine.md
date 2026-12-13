# Navigation supervisor
A hardware-independent C++17 supervisory policy, not a replacement for MSCKF.
Call step() periodically from a single owner using monotonic seconds and fresh
health observations. Its returned transition includes source, destination,
reason and time; Reason::None means no transition. Gate pose publication on
pose_valid(), not merely Tracking. Bad observations invalidate pose immediately,
even during the degradation debounce. Recovery attempts are bounded over the
lifetime of the instance; Fault and Shutdown are latched.

Config is a typed constructor argument. Defaults are provisional D455 targets,
not calibrated flight requirements. The caller must supply actual sensor rates,
timestamp/calibration checks, estimator initialization/quality and pose age.
The caller must also execute recovery actions and clear stale estimator state.
No camera-only mode is treated as valid VIO. No live producer, estimator or
MAVLink adapter is wired yet; this is the policy and deterministic test layer.

Run locally:
```sh
cmake -S supervisor -B build-supervisor
cmake --build build-supervisor
ctest --test-dir build-supervisor --output-on-failure
```
