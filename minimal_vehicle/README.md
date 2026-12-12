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

配置 `odom_topic` 后，车端上报原始里程计的父子坐标系、采样时间和 x/y/yaw。雷达预览最多 180 个点，每 2° 选择一个真实回波。部署时先更新云端和网页读方，再更新车端。有车身到雷达的 TF 时，局部点转换到车身坐标；否则保留雷达坐标。没有可用地图时，网页在原地图画布上以车辆为原点绘制局部点。里程计的展示期限是 2 秒，雷达点是 500 ms，均从车端首次收到样本时计，重复上报不会延长时限。雷达点有效期间约每 100 ms 推送一次车辆状态。展示期限不参与底盘限速。

实车可在 `senior-control/config.json` 配置 `vehicle_dimensions`，其中 `length_m` 和 `width_m` 分别为含车轮的实测车长和车宽，单位均为米。车端把尺寸放在车辆状态快照中，地图存在与否均可上报。网页按地图比例绘制车身范围，缺少尺寸时显示示意图。旧云端会拒绝含新字段的消息，车端启用尺寸上报前需先发布支持该字段的云端版本。

导航和网页统一使用 `vehicle_dimensions.length_m/width_m` 作为车身尺寸来源，导航在长宽各加 10% 余量生成 footprint。尺寸缺失时仅禁用导航。配置示例的 0.55 m 是待现场核实的示例，不能当作新增测量证据；请填写该车含轮及附件的确认尺寸。本入口不再读取额外硬件尺寸文件。

`odom_topic` 保留原始轮速 `/odom`，供遥测和 IMU 静止测量使用。导航独立固定订阅 EKF 的 `/odom_combined`，`mapping.odom_frame` 必须为 `odom_combined`，与项目 EKF 的 TF 父帧一致。SLAM 使用该同源 odom→base 变换，导航使用同一 SLAM 会话发布的 map→odom 变换；不增加第二个 EKF 或 TF 发布者。预检核对配置帧，实际运行还须在现场核查消息 frame、TF 唯一来源及真实定位。

`driving` 是初值和恢复默认值，首次启动版本为 0。可选 `driving_maximum` 使用同一组速度字段提供网页可选上限，缺省以初始配置的速度为上限。成功保存会递增版本并按最近仍有效的归一化手柄输入重算输出，但不会延长原命令期限。版本不符或保存失败会保留当前值。兼容字段 `degraded_linear_mps` 只存储和回传。保存值以类型化版本写入控制目录的 database（默认 vehicle.db），重启继续读取。旧驾驶 JSON 只在停止实例的部署迁移中只读导入，正式配置不再包含 driving_settings_path。

状态快照包含车端软件急停与手动控制状态。网页轮速显示使用配置里程计消息的实测有符号线速度，单位为 m/s。尚未收到实测值时显示不可用。俯仰、横滚和独立车身速度估计仍需要各自确定数据接口。

CPU 和内存每秒读取一次 Linux `/proc/stat` 和 `/proc/meminfo`。CPU 使用率取可见 CPU 的两次采样差值，内存使用量取 `MemTotal - MemAvailable`。读取失败或缺字段时，相关值保持未知。采样只读取这两个文件。

## 手动静止 IMU 零偏测量（阶段 1）

此命令只测算并保存 Z 轴陀螺仪零偏，不改变运行中的网页 Yaw 或建图。保存后需在下次底盘启动时显式选择下方的校准模式才会应用；普通 `senior-vehicle` Agent 和原厂商启动入口不自动读取该文件。命令只订阅原始 IMU 和轮速里程计，不创建 Twist 发布者、不调用服务、不连接云端，也不要求设备令牌。请在已有 ROS 2 环境、正确 ROS_DOMAIN_ID 中手动运行，不需要启动车端 Agent。

```sh
senior-vehicle-imu-calibrate --config /path/to/senior-control/config.json --duration 30
# 等价模块入口；--help 不需要安装 ROS
python3 -m minimal_vehicle.imu_calibrate --config /path/to/senior-control/config.json --duration 30
```

复用 JSON 中的 `robot_id` 和 `odom_topic`；`odom_topic` 应指向原始轮速里程计（现场为 `/odom`），而不是融合后的 `/odom_combined`。默认 IMU 输入为 `/imu/data_raw`，成功测量写入同一 vehicle.db 并保留历史。可选配置如下；旧 output_path JSON 仅为停止部署时的只读导入来源。

```json
{
  "imu_calibration": {
    "raw_topic": "/imu/data_raw",
    "expected_frame_id": "imu_link"
  }
}
```

`expected_frame_id` 可省略；省略时记录首帧 IMU 的 frame，测量中 frame 不得变化。操作者须让车身和支撑面全程静止，先等待硬件温度稳定。轮速无法识别人工转动轮子不转的车身或支撑平台，命令不会自动检测或抵消这类运动，也不会自动停车。

默认测量 30 秒，`--duration` 必须为有限正数。命令最多等待一个请求时长以接收首帧有效轮速，再从该帧开始计时。采样期间轮速线速度 x 和角速度 z 的绝对值须不超过 0.005 m/s 和 0.005 rad/s，独立轮速消息的接收间隔及结束时年龄不得超过 0.5 秒。IMU Z 角速须有限，只有时间戳严格递增的消息计入样本；至少需要每请求秒 10 个独立样本（向上取整，且至少两个），首末 IMU 的消息时间跨度和本地接收时间跨度均须达到请求时长的 90%。这些资格仅作用于手动测量。

成功后输出 JSON，包含 `applied: boolean`、保存路径、robot ID、原始话题、frame、格式版本、Z 零偏（rad/s）、样本数、时长/覆盖跨度，以及最小值、最大值和总体标准差（rad/s）。估计值取 Z 角速中位数。文件通过同目录临时文件和原子替换保存；运动、数据不足、frame 不符、取消或写入失败时保留旧文件。记录读取接口要求 robot ID、话题和 frame 一致；这些是当前逻辑设备身份，无法识别沿用相同名称的硬件更换，更换 IMU 后须重新校准。不要将固定零偏校准理解为永久无漂移或绝对航向校准。

## IMU 底盘启动与运行中应用

正式 supervisor 沿现有 CLI 启动项目 chassis，只有一个 C++ 串口底盘和一个 EKF，不需要校准模式或额外设置。校准配置与数据库只由 Agent 读取；launcher 保留原 `--config` 调用形式但不读取其内容，也不注入校准启动参数。入口需要现有 Humble、launch、launch_ros、ament_index_python、sensor_msgs 和 robot_localization，以及所选驱动 overlay 与厂商描述包。

```sh
senior-vehicle-chassis --config /path/to/senior-control/config.json
# 等价模块入口
python3 -m minimal_vehicle.chassis --config /path/to/senior-control/config.json
```

入口复用项目 chassis overlay 的 `base_serial.launch.py`、`robot_mode_description.launch.py` 和原厂 `config/ekf.yaml`，仅覆盖 EKF 的 `imu0=/minimal_vehicle/imu_corrected`。同一个 C++ 串口节点保留 raw IMU 和轮速。没有匹配记录时完整透传；存在记录时仅在 corrected 输出扣除 Z 零偏并设置 `orientation_covariance[0]=-1`，原始积分姿态继续保留在 raw。Agent 启动发送最新已提交匹配记录，成功保存后发送一次更新，EKF 不重启。

请求与回执均使用 reliable、transient_local、keep_last(1)。Agent 复用现有 ROS node，首个 corrected publish 后驱动回传一次精确记录 ID 和请求 token。Agent 内存匹配后才显示 applied；不写文件、不逐帧读库、不检查 ROS 图，也不持续确认健康。该回执仅证明驱动曾发布一帧，不证明 EKF 已消费或进程持续存活。

校准减小 Z 轴零偏造成的后续漂移，已有的航向状态会保留。网页轮速、Pitch/Roll、转向指示和建图消费路径不变。

### 隔离 Humble 回放验证

本地纯Python测试覆盖profile校验、消息减偏与保留字段、无反馈和单EKF启动构造；不等于真实DDS或EKF验收。真实回放测试显式启用后，仅启动合成传感器、校正进程和两个对照EKF，不加载厂商base_serial、不接串口、不发布cmd_vel；两个EKF的TF和Odometry分别remap到私有对照话题，不发布现场 `/odom_combined`。在已source的Humble环境与空闲非零domain中运行（示例187须确认不被其他车使用）：

```sh
ROS_DOMAIN_ID=187 MINIMAL_VEHICLE_IMU_EKF_TEST=1 \
  python3 -B -m unittest discover -s minimal_vehicle/tests -p test_imu_ekf_ros.py -v
```

回放在两个对照 EKF 中使用相同的融合配置，先验证无记录时轨迹一致，再运行中提交偏置。测试输出静止和正反慢转时的 Odometry/TF 斜率，并检查静止漂移减小和提交时航向连续。夹具结果与实际车端观测分开记录。


## 网页 IMU 校准作业（后端接口）

车辆 JSON 显式包含 `imu_calibration`（可为 `{}`）且沿原配置路径启动车端时，Agent 宣告 `imu.calibration.v1`。配置项与上面的CLI共用robot ID、原始odom/IMU、预期frame与profile路径；缺少此配置保持原Agent能力。本节是已接入的后端接缝，网页手写接线另阶段完成。

沿原有已认证WebSocket请求/response，使用两种严格payload，不新增HTTP入口或浏览器可指定的命令、路径、话题和时长：

- `imu.calibration.start`：`{"job_id":"客户端稳定随机ID"}`。网页测量固定10秒。首次请求耐久登记后立即返回waiting，不等采样；同ID始终返回原作业，终态也不重采。不同ID遇活动任务返回该活动任务、`reason="busy"`；若是CLI持锁而无活动网页作业，返回所请求ID的unknown/busy，不登记新任务。
- `imu.calibration.status`：`{}` 查询当前/最近；`{"job_id":"原ID"}` 只查该ID。没有历史且不指定ID为idle；指定ID找不到为unknown并保留所查ID。status绝不创建或重跑作业。运输超时、断线、换页面后应只查询原ID，不自行新建采样。

两种成功响应均为 `ImuCalibrationStatus`：`job_id: string|null`、`state`、`duration_seconds: 10`、`reason: string|null`、`summary: null|{sample_count,bias_z_rad_s}`、`applied: boolean`。state 为idle/waiting/sampling/saved/failed/interrupted/unknown；waiting表示已登记待子进程执行，sampling包含等待首帧静止轮速与实际采样，10秒不是从点击开始到结束的硬期限。summary只在saved提供，零偏单位rad/s；失败保留旧profile但不把旧摘要当成本次结果。reason枚举为busy、sampling_failed、storage_failed、worker_failed、service_interrupted；无详细ROS异常、绝对路径或凭据。saved只说明保存；只有当前运行对该任务所保存的精确校准行产生有效样本回执，applied才为true。网页保存后继续有界查询，超时可手动刷新，不通过计时器推断应用。

作业属于 Agent 服务实例，稳定 job_id、终态和摘要保存在统一 DB 的 imu_calibration_jobs，成功测量另存 imu_calibrations 历史。采样阶段持数据库旁固定 .lock 并通过继承 FD 交给受控 worker，不长持 SQL 写事务；成功测量和作业终态短事务提交。失败或中断不覆盖最近成功测量，同一 ID 不重新采样。网页仍固定10秒，worker 监督时限仍为25秒；这些时限不参与普通车控。

正式配置、只读旧数据导入、失败回滚和程序资产路径详见[实车部署](../docs/operations/vehicle-deploy.md)。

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

加载 ROS 环境后使用上面的 `senior-robot start --control-dir ...` 入口。车端按地图选择启动并管理 `async_slam_toolbox_node`，给每次选择分配私有扫描、栅格、位姿和服务地址。恢复时先由该会话从持久位姿图生成栅格，然后接入扫描。续建采用 SDK 的首节点匹配方式，恢复后开始移动前应把车放在原建图起点附近。

在已安装 Humble `slam_toolbox 2.6.10` 的构建环境中，可以构建单进程原生入口。

```sh
source /opt/ros/humble/setup.bash
cmake -S minimal_vehicle/native/humble -B "$build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build" --target minimal_vehicle_humble --parallel 2
```

在车端原配置的 `mapping.native_executable` 填写构建后可执行文件的绝对路径，`senior-robot start --control-dir ...` 会在原有 `SlamSession` 中启动该入口。省略此字段继续启动 stock SDK。两者沿用原有私有 DDS 地址、雷达输入和位姿输出。

没有固定扩展的已保存图使用 SDK 栅格读写。原生入口下，新会话在产生可显示的稳定栅格后改用该栅格。原生入口使用 C++ 内置的 N10 Plus 墙面跟踪初值，无需新增配置字段；参数仍待目标车录制回放校准。固定 checkpoint 载入成功后直接显示重建的固定栅格。雷达及里程计显示继续独立更新。

固定地图的保存回调在同一原生 owner gate 内写 SDK 图、固定 checkpoint、栅格和摘要收据。车端校验收据后用现有 SQLite 事务提交，固定证据变化会推进 checkpoint，即使 grid ID 相同。恢复先载入 SDK 图，再核对准确锚表并重建固定栅格。若匹配的扩展损坏，激活失败并保留上一提交。stock 会话可读 SDK 图，已有固定扩展受存储保护。

连续三帧无回波可在 5 米内生成推定空闲。新回波出现后，后方仅靠该束推定的空闲格恢复为未知。真实扫描确认的空闲和其他仍有效的来源继续保留。固定 checkpoint v2 保存这些来源，载入 v1 时保留原格并把缺少来源的空闲视为未分类。旧程序只支持读取 v1，升级前应保留一份配对的 v1 存档，以便回滚。

实时主地图使用 SLAM 位姿和对应的里程计 TF 对齐坐标系，再根据最新里程计更新地图箭头。雷达预览以当前显示的车辆位姿和雷达安装 TF 投影到地图，最多 180 个点。雷达和里程计无需使用同一个采样时间戳。雷达点的期限从车端接收时起最多 500 ms，重复发送或箭头移动不会延长期限。超过期限后只隐藏雷达点，切图时旧会话的投影不会移到新地图。

保存时短暂停止该 SLAM 会话接收扫描，用同一份冻结的位姿图生成栅格并写出 SDK 的 `.posegraph` 和 `.data`。三项数据在同一事务提交，成功后更新目录版本和快照栅格。遥控、心跳和两路本地遥测在此期间继续运行。SDK 或存储失败时可用 `map.catalog` 检查 phase，已有提交可用新的操作 ID 再次激活。新建但还没收到有效栅格的地图出现在目录，快照在首个提交后发布地图引用和栅格版本。

支持 `map.catalog`、`map.create`、`map.activate`、`map.delete`、地图操作的 `operation.query`，以及 `map.manifest` 和 32×32 的 `map.tile`。Raster v1 使用 relay 提供的来源信息固定读版本，按行优先顺序提供每页最多 128 个 SHA-256 摘要。仅发生栅格内容或几何变化时更新 grid ID，Web 可以取回摘要发生变化的图块。独立 odom 保留原始坐标系。同时支持当前地图 Home 的快照与编辑、`map.clear`、`navigation.goal`、`navigation.return_home` 和 `task.execution.command` 的暂停、取消、显式继续；沿用 operation ID 去重和 `operation.query`。返航在接纳时读取当前地图最新 Home。普通栅格增量不取消任务，地图无有效期（无 TTL）；切图或清空会撤销旧地图任务。任务能力与状态以车端快照为准，ROS action 或资源不可用会回报失败，不能据离线测试认定实车可导航。地图包导入导出、定时任务、视频、日志设置和故障恢复不在此入口本轮接线范围。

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

### IMU 状态读方优先升级

//Compatible: 旧 false 响应继续可读，新增 true 只允许 saved 且带合法 summary。必须先发布使用新共享契约的云与 Web，确认旧缓存页面已刷新，再发布会产生 true 的车端；既有发布流程即可，无新增开关。旧云会在严格 DTO 验证拒绝 true，旧 Web 也会拒绝 true，因此任意新旧版本混用不兼容，单独升级车端不安全。本变更不部署任何组件。
