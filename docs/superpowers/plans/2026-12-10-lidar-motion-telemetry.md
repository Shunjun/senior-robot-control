# Lidar Motion and Attitude Telemetry Implementation Plan

**Goal:** Show measured longitudinal speed, turning rate, pitch, and roll on the control page.

**Architecture:** One native ROS node consumes scan and raw IMU data. Compile the existing C++ matcher from its original sources. The node publishes both lidar rates in one sample, with pitch and roll carrying the time of the IMU measurement. The Agent transports the measurements and Web displays them.

Implementation and evidence: [2026-12-10 telemetry record](../../testing/2026-12-10-lidar-motion-telemetry.md).
Native target/node, display contract, Agent bridge, UI preview/rendering and isolated supervisor paths are implemented.
Portable formula/contract/Agent/UI/lifecycle tests are available; full Humble build, original-matcher A/B and real-data/full-chain C10 remain pending on the Ubuntu host and frozen physical recording.

## Native node and benchmark

- [ ] Add a small Humble build target sharing the existing matcher. Keep the original matcher parameters and behavior. Consume full scans and reuse the existing search and point-index caches.
- [ ] Use the scan stamp interval and the sensor-to-body transform for signed longitudinal velocity and yaw rate. Use the raw IMU orientation and installed transform for pitch and roll in C++. Preserve units in SI, distinct source times, and absent measurements.
- [ ] Publish the two lidar rates together in one ROS message. Keep this node and its output independent of vehicle control, mapping and IMU calibration.
- [ ] Keep the code path bounded and avoid extra validity thresholds, timeouts, or confidence checks. Compare the same build and frozen input for the original matcher and native telemetry. Record per-frame p50/p95, process CPU, peak RSS, and frame counts. Distinguish Gazebo replays from live N10Plus and full-chain measurements.

## Data path and control page

- [ ] Freeze a small stamped telemetry payload before parallel edits. Python subscribes and transports it, and the browser displays it and converts display units. Keep old vehicle payloads readable and show missing values as unavailable.
- [ ] Display signed lidar speed, turning rate, pitch and roll in the existing control panel. Count each source sample once in the speed chart. Reuse the existing layout with a positional preview before changing its rendering.
- [ ] Integrate the native asset into the existing production supervisor and deployment without adding an operator setting. Document cloud/Web/vehicle compatibility.

## Integration

- [ ] Confirm native compile and known motion and attitude replay, real shared contract validation, UI numeric and missing values, and runtime launch/shutdown. Benchmark the complete topic-to-Agent path at the input cadence. If an already-recorded physical dataset is unavailable, a passive stationary capture can measure real scan cadence and resource use, with no motion commands.
