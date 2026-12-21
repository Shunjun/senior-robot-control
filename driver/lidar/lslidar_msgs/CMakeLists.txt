cmake_minimum_required(VERSION 3.5)
project(lslidar_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LslidarInformation.msg"
  "msg/LslidarPacket.msg"
  "msg/TimedBeam.msg"
  "msg/TimedSweep.msg"
  "msg/CompensatedBeam.msg"
  "msg/CompensatedSweep.msg"
  "msg/BeamDecision.msg"
  "msg/TerrainFrame.msg"
  "msg/TerrainRisk.msg"
  "msg/TerrainCommand.msg"
  "msg/TerrainSweep.msg"
  "srv/AngleDistortionCorrection.srv"
  "srv/FrameRate.srv"
  "srv/InvalidData.srv"
  "srv/IpAndPort.srv"
  "srv/MotorControl.srv"
  "srv/MotorSpeed.srv"
  "srv/PowerControl.srv"
  "srv/RfdRemoval.srv"
  "srv/StandbyMode.srv"
  "srv/TailRemoval.srv"
  "srv/TimeMode.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs sensor_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime builtin_interfaces geometry_msgs sensor_msgs std_msgs)
ament_package()
