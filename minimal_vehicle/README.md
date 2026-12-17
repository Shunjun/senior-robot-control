# 独立车端

连接现有云端的 `/ws/agent`，支持网页遥控、前后距离限速和显式软件急停与复位。通过配置的 ROS 2 话题读 `sensor_msgs/msg/LaserScan`，写 `geometry_msgs/msg/Twist` 的 `linear.x` 与 `angular.z`。手动与 Nav2 私有速度统一经过唯一底盘出口，发布周期为 20 Hz。有效新命令按车端单调时钟计时，满 250 ms 无新命令即归零；输出周期、配置修改、测距、心跳、重复序号和已撤销来源不会续期。同一有效来源的新命令可在超时后恢复运动。零输入、停止和急停立即生效；手动释放或连接关闭立即停车并撤销该手动权限。已接受的导航任务独立于网页和云端连接运行，断线后继续执行，重连只查询原任务。

## 运行

WHEELTEC 现有车端的通过原 senior-robot deploy/start 正式启动、停机与已安装 systemd 单元迁移见
[部署入口说明](../deploy/vehicle-deploy.md)。该入口复用现有配置、配对与雷达 overlay。

在 ROS 2 Humble 的 Python 3.10 环境里操作。环境需能导入 `rclpy`、`sensor_msgs`、`nav_msgs` 和 `geometry_msgs`。启用建图还需安装 Humble 的 `ros-humble-slam-toolbox`（验证版本为 2.6.10）及 ROS 的 `ament_index_python` 和 `tf2_ros`。从仓库根目录将以下四个同版本本地包一起安装到已有 Python 环境。`senior-control` 提供 `vehicle_core` 与 `sensor_defaults.json`，`vehicle-manager` 提供任务生命周期模块。

```sh
source /opt/ros/humble/setup.bash
python3 -m pip install . ./contracts ./senior_control ./minimal_vehicle
```

独立 wheel 部署也须一并提供这四个包及各自运行依赖；离线安装时使用事先准备好的同版本 wheel 和完整依赖目录，例如 `python3 -m pip install --no-index --find-links /absolute/wheelhouse senior-vehicle==0.1.0`。仅有 `senior-vehicle` wheel 无法提供 `vehicle_core` 或任务模块。Python wheel 不包含 ROS 包索引、launch/share 资源或 Nav2 C++ 插件。

导航需要目标 Humble 中的同版本 `senior_navigation` colcon 安装，包括 Python 模块、ament 包索引、launch、config、BT 和 lattice 资源；Python wheel 不能代替该安装。正式运行按 ROS → 厂商 underlay → `lidar_overlay/local_setup.bash` 加载环境，导航包和 Python 模块必须来自当前选定 overlay，避免命中旧包。以下是安装阶段的构建步骤，须由负责人在目标 Linux/Humble、已停止的独立发布目录执行；本机离线文档核查没有执行这些命令。

```sh
source /opt/ros/humble/setup.bash
source /absolute/vendor/install/setup.bash
vehicle_build=/absolute/versioned-build
selected_overlay=/absolute/versioned-driver-nav-overlay
rosdep install --from-paths driver/lidar driver/chassis \
  ros2/src/senior_interfaces ros2/src/senior_sensor_ingress ros2/src/senior_navigation \
  --ignore-src --rosdistro humble -r -y
colcon --log-base "$vehicle_build/log" build \
  --base-paths driver/lidar driver/chassis ros2/src/senior_interfaces \
    ros2/src/senior_sensor_ingress ros2/src/senior_navigation \
  --packages-up-to lslidar_driver turn_on_wheeltec_robot senior_navigation \
  --allow-overriding lslidar_driver lslidar_msgs turn_on_wheeltec_robot \
  --build-base "$vehicle_build/build" --install-base "$selected_overlay" \
  --merge-install --cmake-args -DBUILD_TESTING=OFF
install -m 0644 /absolute/verified-live-n10plus.yaml "$selected_overlay/live-n10plus.yaml"
source "$selected_overlay/local_setup.bash"
ros2 pkg prefix senior_navigation
```

将正式配置 `lidar_overlay` 指向此选定安装前缀，并按雷达说明保留该前缀的 `live-n10plus.yaml`。`senior_navigation/package.xml` 声明 Smac、MPPI、Nav2 planner/controller/BT/lifecycle 等依赖，CMake 还需 `senior_interfaces`、`senior_sensor_ingress` 和 nlohmann_json；rosdep 需要目标环境能够取得这些依赖。`senior-robot deploy` 不下载或构建资产。部署检查与 Agent 运行时会核对所选导航包与 Python 来源、launch/config/BT/lattice 文件、可执行文件、插件导出和共享库加载；缺少尺寸、融合帧不匹配或预检失败会令 `navigation_ready=false`，快照 `navigation_block_reason` 说明原因，任务不被接收，手动和建图仍可用。运行时预检在后台执行，不阻塞速度周期。此预检不代表真实 action 和车辆运动验收。

N10Plus UART 雷达可按 [独立雷达驱动说明](../driver/lidar/README.md) 构建并单独启动。
先加载 Humble/随车 underlay，最后加载本仓雷达 overlay，确认只有一个驱动使用
`/dev/wheeltec_lidar`；默认保持 `/scan` 和 `laser` frame。`senior-vehicle-chassis`
不会自动拉起该雷达入口，底盘、TF 与 Agent 仍沿用各自启动方式。

沿用原 senior-control/device.json 的配对身份；supervisor 读取令牌并仅注入 Agent。正式 senior-control/config.json 内联车辆字段，完整配置见 config/vehicle-real.example.json；下例仅展示车辆部分，话题、角度和速度必须使用实际硬件值。

```json
{
  "cloud_url": "wss://robot.example/ws/agent",
  "robot_id": "paired-robot-id",
  "scan_topic": "/scan",
  "odom_topic": "/odom",
  "twist_topic": "/cmd_vel",
  "database": "vehicle.db",
  "scan_sectors": {
    "yaw_offset_rad": 0.0,
    "front_half_angle_rad": 0.35,
    "rear_half_angle_rad": 0.35
  },
  "driving": {
    "low_linear_mps": 0.2,
    "high_linear_mps": 0.5,
    "low_angular_rps": 0.5,
    "high_angular_rps": 1.0,
    "reverse_linear_mps": 0.2
  }
}
```

```sh
senior-robot start --control-dir /path/to/senior-control
```

雷达的每束角度加上 `yaw_offset_rad` 后进入车身坐标，车头为 0，车尾为 π。前后扇区半宽以弧度配置。每次扫描按 `range_min` 与 `range_max` 取有效的扇区最短距离，并更新两个方向。测距使用传感器自身时效和有效性保护，断流后不能无限沿用旧测距；不再设置独立的雷达 250 ms 截止。250 ms 是手动与导航共用的命令期限。五档曲线使用 `high_linear_mps` 作为 V。手柄转向直接乘所选档位角速度上限。手柄倒车按所选档位换算后再受 `reverse_linear_mps` 约束。

连接携带 Bearer 令牌，使用响应头的 epoch。心跳每秒发一次。状态快照通常每秒发一次，有有效扫描预览时约每 100 ms 推送，软件急停状态变化时立即发送。5 秒内无配对的心跳回复时关闭连接，并按 1、2、4、8、16 秒退避重连，首次配对成功后恢复初始退避。认证失败或令牌被撤销会结束进程。手动重连后需要取得当次连线的 authority 和新输入。已接受的导航跨连接保留，重连使用 `operation.query` 与状态快照，不重新派发。手动授权立即撤销导航输出并暂停任务；释放手动权限不会自动续走，须显式继续，以新运行身份重新规划。进程重启不自动恢复旧目标。急停锁存在进程内保留，使用当前 revision 可立即复位，复位后须重新获取 authority 并开始新手势。

## 独立遥测与驾驶设置

控制页的「Yaw 相对转角」从本次 `vehicle_telemetry_node` 接纳的首个陀螺仪样本起算。它累加车体 IMU 经现有零偏校正和死区处理后的角速度，保留正负方向和完整圈数。切图、重新定位和网页重连不会归零。超过 1 秒的间断不补算，期间发生的转动会缺失，长期积分也可能漂移。该值仅供查看，地图图标和导航仍使用定位结果。

读数随补偿圈发布。雷达断流时即使 IMU 继续积分，页面也收不到新的转角。Agent 对同一来源的同一陀螺仪时间戳只计一次 1 秒展示期限，到期后在后续快照中清空转角。旧版消息缺少读数时显示「不可用」。

配置 `odom_topic` 后，车端上报原始里程计的父子坐标系、采样时间和 x/y/yaw。雷达预览最多 180 个点，每 2° 选择一个真实回波。部署时先更新云端和网页读方，再更新车端。有车身到雷达的 TF 时，局部点转换到车身坐标；否则保留雷达坐标。没有可用地图时，网页在原地图画布上以车辆为原点绘制局部点。里程计的展示期限是 2 秒，雷达点是 500 ms，均从车端首次收到样本时计，重复上报不会延长时限。雷达点有效期间约每 100 ms 推送一次车辆状态。展示期限不参与底盘限速。

实车可在 `senior-control/config.json` 配置 `vehicle_dimensions`，其中 `length_m` 和 `width_m` 分别为含车轮及附件的车长和车宽，可按实测值预留余量，单位均为米。车端把尺寸放在车辆状态快照中，地图存在与否均可上报。网页按地图比例绘制车身范围，缺少尺寸时显示示意图。旧云端会拒绝含新字段的消息，车端启用尺寸上报前需先发布支持该字段的云端版本。

导航和网页统一使用 `vehicle_dimensions.length_m/width_m` 作为车身尺寸来源，导航在长宽各加 10% 余量生成 footprint。尺寸缺失时仅禁用导航。本车实测长 58.5 cm、宽 52.5 cm，预留余量后配置为 60 cm × 55 cm，导航外框为 66 cm × 60.5 cm。本入口不再读取额外硬件尺寸文件。

`odom_topic` 保留原始轮速 `/odom`，供遥测和定位使用。导航独立固定订阅 EKF 的 `/odom_combined`，`mapping.odom_frame` 必须为 `odom_combined`，与项目 EKF 的 TF 父帧一致。SLAM 使用该同源 odom→base 变换，导航使用同一 SLAM 会话发布的 map→odom 变换；不增加第二个 EKF 或 TF 发布者。预检核对配置帧，实际运行还须在现场核查消息 frame、TF 唯一来源及真实定位。

`driving` 是初值和恢复默认值，首次启动版本为 0。可选 `driving_maximum` 使用同一组速度字段提供网页可选上限，缺省以初始配置的速度为上限。成功保存会递增版本并按最近仍有效的归一化手柄输入重算输出，但不会延长原命令期限。版本不符或保存失败会保留当前值。兼容字段 `degraded_linear_mps` 只存储和回传。保存值以类型化版本写入控制目录的 database（默认 vehicle.db），重启继续读取。旧驾驶 JSON 只在停止实例的部署迁移中只读导入，正式配置不再包含 driving_settings_path。

状态快照包含车端软件急停与手动控制状态。网页轮速显示使用配置里程计消息的实测有符号线速度，单位为 m/s。尚未收到实测值时显示不可用。俯仰、横滚和独立车身速度估计仍需要各自确定数据接口。

CPU 和内存每秒读取一次 Linux `/proc/stat` 和 `/proc/meminfo`。CPU 使用率取可见 CPU 的两次采样差值，内存使用量取 `MemTotal - MemAvailable`。读取失败或缺字段时，相关值保持未知。采样只读取这两个文件。

## 定位和雷达输入

监督进程将 `vehicle_telemetry_node` 作为必需的定位进程。它负责唯一的融合里程计和车身 TF，使用同一圈补偿结果供匹配、建图、网页地图和导航消费。底盘仍输出原始轮速和 IMU。Agent 不再下发或应用历史零偏，也不再声明 `imu.calibration.v1`。旧的校准开始和状态请求均返回 `unavailable`，保留历史数据。

`/scan` 独立提供底盘方向限速、局部遥测及旧记录的恢复见证。原生 SLAM 会话私有转交完整的 `CompensatedSweep`，保留各束原点、命中和误差。Nav2 两张代价地图通过 `senior_navigation::BodyScanLayer` 使用同源 `/lidar/body_scan`，只标记命中。每轮用最近收到的投影重建实时层，同时重绘前一轮区域。新投影到达后，旧动态标记可以消失。断流时最近一帧仍可留在缓存中，驾驶端独立检查方向测距新鲜度。虚拟单原点不参与射线清空。底图无 TTL，U、M、I、C、S 分别映射为 -1、0、0、100、100，规划器允许图内未知区域。

保留独立测量工具 `senior-vehicle-imu-calibrate`，保存记录不会改变运行中的定位。正式配置、失败回滚和程序资产路径详见[实车部署](../docs/operations/vehicle-deploy.md)。

## 独立建图

启用时在车端 JSON 中添加 `mapping`。以下帧名和话题名是隔离验证样本。上车时把 `base_frame`、`odom_frame`、`map_frame` 按实际 TF 填写，并确认配置的 `scan_topic` 与扫描消息的 frame 一致接入 TF 树。建图需要每帧扫描时刻可用的 odom → base 和 base → 雷达变换。Odometry 消息用于独立遥测，车端依赖现有 TF 发布者提供变换。

```json
{
  "mapping": {
    "map_frame": "fixture_map",
    "odom_frame": "fixture_odom",
    "base_frame": "fixture_base",
    "resolution": 0.05,
    "map_update_interval": 2.0,
    "service_timeout": 30.0,
    "tf_topic": "/tf",
    "tf_static_topic": "/tf_static"
  }
}
```

三项 frame 为必填。地图、栅格、位姿图、固定数据、选择和操作回执保存到同一个 database；不再配置 storage_path。地图暂存和 SLAM 临时文件留在 control 目录内。其余字段的默认值见示例。分辨率单位为米，更新周期与 SDK 调用超时单位为秒。超时须大于两倍的更新周期。省略整个 `mapping` 即按遥控和独立遥测模式运行。

加载 ROS 环境后使用上面的 `senior-robot start --control-dir ...` 入口。车端按地图选择启动并管理 `async_slam_toolbox_node`，给每次选择分配私有栅格、位姿和服务地址。恢复时先由该会话从持久位姿图生成栅格，然后接入扫描。续建采用 SDK 的首节点匹配方式，恢复后开始移动前应把车放在原建图起点附近。

在已安装 Humble `slam_toolbox 2.6.10` 的构建环境中，可以构建单进程原生入口。

```sh
source /opt/ros/humble/setup.bash
cmake -S minimal_vehicle/native/humble -B "$build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build" --target minimal_vehicle_humble --parallel 2
```

在车端原配置的 `mapping.native_executable` 填写构建后可执行文件的绝对路径，`senior-robot start --control-dir ...` 会在原有 `SlamSession` 中启动该入口。省略此字段继续启动 stock SDK。原生入口直接订阅 `/lidar/compensated_sweep`，只有被选中且已完成恢复的会话才通过私有 `live_input` 开启实时写图。重定位时由原生节点取样，Agent 只交换匹配通知、命令和结果。Agent 从 `/lidar/body_scan` 获取控制页预览，stock SDK 继续使用私有 LaserScan 输入。升级时请配套更新 Agent 和原生程序。

没有固定扩展的已保存图使用 SDK 栅格读写。原生入口下，新会话在产生可显示的稳定栅格后改用该栅格。原生入口使用 C++ 内置的 N10 Plus 墙面跟踪初值，无需新增配置字段；参数仍待目标车录制回放校准。固定 checkpoint 载入成功后直接显示重建的固定栅格。雷达及里程计显示继续独立更新。

固定地图的保存回调在同一原生 owner gate 内写 SDK 图、固定 checkpoint、栅格和摘要收据。车端校验收据后用现有 SQLite 事务提交，固定证据变化会推进 checkpoint，即使 grid ID 相同。恢复先载入 SDK 图，再核对准确锚表并重建固定栅格。若匹配的扩展损坏，激活失败并保留上一提交。stock 会话可读 SDK 图，已有固定扩展受存储保护。

连续三帧无回波可在 5 米内生成推定空闲。新回波出现后，后方仅靠该束推定的空闲格恢复为未知。真实扫描确认的空闲和其他仍有效的来源继续保留。

3 cm 五态图按局部表面位置记录 0 到 5 分。相邻格回波通过同面判断后共用分数。每个独立扫描只计一次，命中优先加 1 分，有效穿越减 1 分，其余情况下候选减 0.5 分，稳定墙面保持原分。达到 3 分并有几何佐证后确认，降到 1 分或以下撤销，余分可用于原位重建。无回波推断不能撤销稳定墙面。普通空闲格仍按自己的规则确认。

固定存档使用 MVFIXED v3，新运行态 MVCEL3RT 保存分数。恢复 MVCEL2RT 时先按旧规则回放旧记录。首次按新规则写入时，旧稳定位置从 3 分起算，旧候选重新积累。仅有固定图无法还原精确分数。旧图不自动导入，恢复失败时可以切图或清图。

原生五态地图使用私有会话内的图序号、证据版本和显示版本配对锚点与栅格。同一观测时间允许更高版本更正 map→odom，保留真实时间戳。网页箭头随最新里程计更新，地图命中点使用圈末车身投影与该时刻的精确 TF，缺变换时隐藏，最多 180 点。500 ms 的预览期限从接收时起算，图修订不续期。切图后旧会话不能向新地图发布。仍需在目标 Humble 验证 tf2 对相同时间戳的覆盖行为，以及新插件的标记、移除和实际规划。

保存时短暂停止该 SLAM 会话接收扫描，用同一份冻结的位姿图生成栅格并写出 SDK 的 `.posegraph` 和 `.data`。三项数据在同一事务提交，成功后更新目录版本和快照栅格。遥控、心跳和两路本地遥测在此期间继续运行。SDK 或存储失败时可用 `map.catalog` 检查 phase，已有提交可用新的操作 ID 再次激活。新建但还没收到有效栅格的地图出现在目录，快照在首个提交后发布地图引用和栅格版本。

支持 `map.catalog`、`map.create`、`map.activate`、`map.delete`、地图操作的 `operation.query`，以及 `map.manifest` 二进制批量读图。车端只为变化的 32×32 图块重新切片和计算摘要。网页传回已接收的完整图 ID，基准可用时仅传输差异块。独立 odom 保留原始坐标系。同时支持当前地图 Home 的快照与编辑、`map.clear`、`navigation.goal`、`navigation.return_home` 和 `task.execution.command` 的暂停、取消、显式继续；沿用 operation ID 去重和 `operation.query`。返航在接纳时读取当前地图最新 Home。普通栅格增量不取消任务，地图无有效期（无 TTL）；切图或清空会撤销旧地图任务。任务能力与状态以车端快照为准，ROS action 或资源不可用会回报失败，不能据离线测试认定实车可导航。地图包导入导出、定时任务、视频、日志设置和故障恢复不在此入口本轮接线范围。

## 本地验证

在仓库根目录使用同版本四包及已有测试依赖运行。源码测试需同时提供仓库根、contracts、manager 和导航 Python 包的导入路径；以下命令不要求安装 ROS。部分测试使用同进程回环 WebSocket，需要允许本地端口，不能在禁止启动测试对端的环境中执行整套。

```sh
PYTHONPATH=".:contracts/src:senior_control/src:ros2/src/senior_navigation${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -B -m unittest discover -s minimal_vehicle/tests -v
```

测试覆盖五档限速、250 ms 命令超时及新输入恢复、心跳和重连、遥控与急停、传感器快照、驾驶设置、地图操作、存储失败、栅格增量和导航任务生命周期。离线 action double 只证明协议与状态隔离，不能代替真实 Nav2 接受、规划、取消和车辆运动验收。可在已隔离、只允许本机通信的 Humble 环境启用真实 SDK 测试。它通过独立的合成传感器话题和本地回环 WebSocket 驱动车端入口。

```sh
source /opt/ros/humble/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=190 MINIMAL_VEHICLE_ROS_TEST=1 \
  PYTHONPATH=".:contracts/src:senior_control/src:ros2/src/senior_navigation${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -B -m unittest discover -s minimal_vehicle/tests -v
```
