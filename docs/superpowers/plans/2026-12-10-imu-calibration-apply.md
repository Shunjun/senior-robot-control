# Apply IMU Calibration in the Chassis Driver

**Goal:** Apply the latest saved IMU Z-axis bias at startup and after each successful calibration, without a separate correction process or a calibration mode.

**Architecture:** Build the required WHEELTEC chassis source in `driver/chassis/`. The original C++ chassis node preserves the raw IMU and publishes the EKF's corrected input. The existing Agent sends the calibration record over ROS and handles a single matching confirmation.

## Chassis and deployment

- [ ] Import the required vendor source, headers, configuration and launch files. Document the original source and retain its licensing declaration. Leave the serial protocol, wheel odometry, raw IMU, robot description and other drivers intact.
- [ ] Build the chassis package in the installed driver overlay and use it in the existing vehicle service. Verify package and message origins. Keep a single serial owner and a single EKF. Delete the Python correction mode and bridge.
- [ ] Without a matching record, forward the full raw input to the existing EKF. With a record, subtract its Z-axis bias and skip the vendor orientation on the EKF input, since it integrates the uncorrected gyro. Leave the raw topic unchanged for calibration and other consumers. Keep the current EKF state across updates.

## Immediate application and confirmation

- [ ] Keep the existing temporary Python collection job and database transaction. The Agent publishes the latest committed record at startup and once after each successful save on a retained ROS topic. The driver holds the selected bias in memory and applies it at the next sample boundary. Keep the old bias on failed collection or save.
- [ ] After publishing the first corrected sample using a request, report its exact calibration ID and request token once on ROS. A request token belongs to the current Agent run. Do not check ROS topology, read SQLite, send repeated confirmation or write files in the sample callback.
- [ ] Keep application confirmation in Agent memory. Return applied only when a saved job's record and active request match the received confirmation. Preserve protocol compatibility for false responses and roll out cloud and Web readers before the vehicle writer.

## Verification and delivery

- [ ] Check the real C++ node against a bounded PTY sensor fixture and real Humble EKF. Verify default readings, the first corrected sample and exact once confirmation, correction changes on a later commit, and unchanged raw IMU and wheel readings.
- [ ] Reuse existing job, Web and deployment coverage for saving, confirmation identity, startup and process ownership. Run CI, merge as authorized, and deploy through the existing vehicle service after the reader rollout. Observe the single driver and EKF, current saved bias and raw/corrected samples without issuing a nonzero command.
