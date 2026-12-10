# WHEELTEC STM32 chassis overlay

Derived from the supplied WHEELTEC Humble源码/src/turn_on_wheeltec_robot
in 1.WHEELTEC ROS机器人通用资料/7.ROS源码/ROS2源码. Original maintainer: wheeltec.
The supplied manifest declares `TODO: License declaration`; no LICENSE or NOTICE
was supplied. That declaration is retained; no open source license is inferred.

The eleven vendor files retain serial protocol, wheel odometry, raw IMU,
vehicle description and EKF configuration. Only the STM32 launch path is included.
The existing chassis CLI composes the two launches and one EKF, so the vendor
wrapper launches are unnecessary. ImuProcessor and unrelated drivers are excluded.
Serial, wheeltec_robot_msg, turtlesim and wheeltec_robot_urdf remain vendor underlay dependencies.

Build into the existing selected driver overlay with ROS Humble and the vendor
underlay sourced: `colcon build --base-paths driver/chassis --packages-select
turn_on_wheeltec_robot --allow-overriding turn_on_wheeltec_robot`.
The same wheeltec_robot_node publishes raw and corrected IMU. Without a record
it forwards every field; with a record it subtracts Z bias and sets corrected
orientation_covariance[0] to -1 because the vendor orientation integrates raw gyro.
Only the Agent reads calibration configuration and SQLite. Neither this driver
nor the chassis launcher reads calibration files or accepts calibration startup parameters.
Calibration requests and first-publication acknowledgements use reliable,
transient_local, keep_last(1). Acknowledgement proves one corrected publication,
not ongoing process health or EKF consumption. No commands are added.
