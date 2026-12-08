# N10Plus UART 独立雷达驱动

本目录包含两个 ROS 2 Humble ament 包：`lslidar_driver`（只输出 N10Plus
UART 的 `/scan`）和原版 `lslidar_msgs`（两个消息、十一个服务定义）。
顶层 `driver/` 供不同硬件驱动使用，其他硬件应在 `lidar/` 的平级目录接入。

## 构建与独立启动

在 Linux / ROS 2 Humble 环境，从仓库根目录执行。需要 colcon、ament_cmake、
rosidl_default_generators、rclcpp、sensor_msgs、launch_ros；测试另需
ament_cmake_pytest、rclpy 和 pytest。没有 PCL、libpcap、Boost 或厂商全型号驱动依赖。

```sh
source /opt/ros/humble/setup.bash
# 如果使用随车 underlay，先 source 它的 install/setup.bash，再构建本 overlay。
colcon --log-base /tmp/n10plus/log build --base-paths driver/lidar \
  --packages-up-to lslidar_driver --build-base /tmp/n10plus/build \
  --install-base /tmp/n10plus/install
source /tmp/n10plus/install/local_setup.bash
ros2 launch lslidar_driver n10plus.launch.py
```

可覆盖 `serial_port:=/dev/other_alias` 和 `params_file:=/absolute/n10plus.yaml`。
默认 `/x10/lslidar_driver_node`、`/dev/wheeltec_lidar`、`laser` frame、
`sensor_msgs/msg/LaserScan` `/scan`。参数文件保留原路径
`config/lslidar_x10.yaml` 和 `x10/lslidar_driver_node/ros__parameters` 层级，
但默认型号明确为 N10Plus。节点没有 Lifecycle 状态机。

这条命令只启动雷达，底盘、EKF、TF 和车端 Agent 保持各自启动方式。
确认同一设备只有一个驱动持有；不要同时启动厂商 wheeltec_sensors/
wheeltec_lidar 树或另一个现有雷达实例。本目录不修改服务、udev 或 USB 电源设置。

`--base-paths ros2/src` 不会发现本目录。保留原包名意味着这是有意的 overlay：
不要在一次 colcon discovery 中同时包含本目录与厂商的同名源码包；若 underlay
已有这两个包，按 colcon 的 override 检查处理并一起覆盖。启动 shell 最后 source
本目录构建的 overlay，核对 `ros2 pkg prefix lslidar_driver` 与
`ros2 pkg prefix lslidar_msgs` 都指向预期安装目录。其他依赖原版完整驱动能力的程序
需另用原版环境；本包不承诺整个多型号 SDK 的 ABI。

## 输出与掉线语义

保留 N10Plus 的 A5 5A/108 字节/8 位累加和协议、460800 8N1、16 组双回波、
0.001 m 距离单位。两个回波均进入投影，同格取最近有效距离及其强度。扫描格数
由 `ceil(5400.0f/N10Plus_hz)` 决定（频率 [6,12]，该参数不向雷达发送调速命令），
默认 10 Hz 对应 540 格；高精度模式角度增量再乘 0.1。

保留原浮点三角表、`atan2(-y,x)` 方向、[-pi,+pi]、量程过滤、0.01°角度屏蔽
（左闭右开、跨零、等值对关闭屏蔽）、首个不完整圈丢弃、少于 50 个有效点不发布。
无返回距离为 +inf，强度为 NaN；保留 sweep_end 时间插值及零 time_increment/
scan_time。`use_first_point_time` 保留原插值偏移；原 scan 路径仍使用 sweep_end。
Publisher 为 reliable/volatile、depth 10，可被现有 sensor-data QoS 订阅。

检测到 poll HUP/ERR/NVAL 或明确 read I/O 错误时，读取循环关闭旧 fd，清掉
部分包、当前半圈及上一连接时间；固定间隔 1 s 按原别名重新 open，配置失败也关闭 fd。
重连后重新等待切圈，再形成完整扫描。没有无数据自动重启或额外监控进程；
EAGAIN/静默只返回 poll 等待。停止在每个最多 100 ms 的 poll 或 20 ms 的重试等待片段
之间生效。fd 和同步发布仅由同一循环使用，没有回调线程 close/read 的竞争。

## 精简范围与接口

支持参数见随包 YAML。只支持 `lidar_type=X10`、`lidar_model=N10Plus` 和非空串口。
不再包含 UDP/PCAP、多播、其他型号、点云、time_topic、MultiEchoLaserScan、
motor_control 话题、网络/电机配置服务、PCL 变换及噪点滤波。双回波解码保留在
单个 LaserScan 的最近值选择中，不代表发布多回波消息。旧全量 YAML 中超出本包的
功能字段不作为支持接口，迁移时应使用本包 YAML；需要的角度屏蔽必须显式带入。

`lslidar_msgs` 的原始 2 msg、11 srv、package.xml、CMakeLists.txt 共 15 文件
逐字节保留，含 `LslidarPacket.data` 的 1212 长度。原 N10Plus X10 分支未创建这些
ROS 服务，本节点也不创建。携带类型定义不会使对应硬件服务可用。

## 来源、归属与修改

来源为 WHEELTEC 随车 Humble 源码
`src/wheeltec_lidar_ros2/lslidar_ros2/{lslidar_driver,lslidar_msgs}`，版本 5.1.1，
Copyright 2022 LeiShen Intelligent Authors，Apache-2.0。适用许可证正文见 [LICENSE](LICENSE)。
节点包 manifest 保留原上游维护人；本地抽取和重连改动由 senior-robot-control 项目维护。
原随车包及本地对应父目录未发现单独 NOTICE，未虚构上游 NOTICE。

| 原文件 | 本地载体 | 本地改动 |
|---|---|---|
| lsiosr.hpp/.cpp | serial_port.hpp/.cpp、n10plus_parser.hpp/.cpp | 单 fd 所有权、有界读、事件分类、部分帧重同步 |
| lslidar_x10_driver.hpp/.cpp | scan_builder.hpp/.cpp、n10plus_parser.cpp | 仅 N10Plus，去 PCL 中转，同步投影，掉线重置 |
| lslidar_driver_node.cpp | lslidar_driver_node.cpp | 删除多型号工厂/线程池，串口重连循环 |
| lslidar_x10.yaml、lslidar_x10_launch.py | config/lslidar_x10.yaml、launch/n10plus.launch.py | 最小参数与普通 Humble Node 独立启动 |
| lslidar_msgs 全包 | 同名包 | 无修改 |

派生源码保留上游 Apache 头并标明本地修改。共有扫描语义用 `//Compatible` 标注。
新实现修复原 fd 不重开、部分读取忙等和关闭卡住路径；切圈状态按逐点处理，避免
原首圈分支的可变备用扫描/异步任务竞争。没有复制全型号基类和通用线程池。

## Linux PTY 验证

仅在没有其他节点的隔离 ROS domain 执行，不使用 `/dev/wheeltec_lidar`，测试以
临时软链和真实 Linux PTY 发送校验正确的字节，再从真实 `/scan` 订阅断言。

```sh
ROS_DOMAIN_ID=186 ROS_LOCALHOST_ONLY=1 bash \
  driver/lidar/lslidar_driver/test/run_humble_validation.sh build
ROS_DOMAIN_ID=186 ROS_LOCALHOST_ONLY=1 bash \
  driver/lidar/lslidar_driver/test/run_humble_validation.sh test
ROS_DOMAIN_ID=186 ROS_LOCALHOST_ONLY=1 bash \
  driver/lidar/lslidar_driver/test/run_humble_validation.sh launch
ROS_DOMAIN_ID=186 ROS_LOCALHOST_ONLY=1 bash \
  driver/lidar/lslidar_driver/test/run_humble_validation.sh verify
```

可用 `N10PLUS_BUILD_ROOT` 指定独立输出目录，默认 `/tmp/n10plus-humble-validation`。
测试覆盖正常双回波 /scan、半包半圈断线后同进程沿改向软链恢复且不混圈、部分包
停顿时 1 s 内 SIGTERM 退出。PTY 验证不代表 USB 电气过流、实车 CH343 驱动或实际
安装角度/屏蔽区已经验收。测试进程停止后会回收自身节点和 PTY，不停止其他服务。
`launch` 模式复用正常扫描场景验证安装的独立 launch；`verify` 检查真实包 prefix、
13 个接口的生成 typesupport 和已安装定义，另设 `N10PLUS_VENDOR_MSGS` 可比对厂商原包
全部 15 文件。验证只读取依赖和链接结果，不启动实车节点。
