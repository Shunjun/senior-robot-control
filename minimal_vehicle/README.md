# 独立车端

连接现有云端的 `/ws/agent`，支持网页遥控、前后距离限速和显式软件急停与复位。通过配置的 ROS 2 话题读 `sensor_msgs/msg/LaserScan`，写 `geometry_msgs/msg/Twist` 的 `linear.x` 与 `angular.z`。车端在输出侧保持最后一条有效意图，发布周期为 20 Hz。零输入、停止、释放和 Agent 连接关闭会立即发布零速度并切断相应旧手势。

## 运行

WHEELTEC 现有车端的通过原 senior-robot deploy/start 正式启动、停机与已安装 systemd 单元迁移见
[部署入口说明](../deploy/vehicle-deploy.md)。该入口复用现有配置、配对与雷达 overlay。

在 ROS 2 Humble 的 Python 3.10 环境里操作。环境需能导入 `rclpy`、`sensor_msgs`、`nav_msgs` 和 `geometry_msgs`。启用建图还需安装 Humble 的 `ros-humble-slam-toolbox`（验证版本为 2.6.10）及 ROS 的 `ament_index_python` 和 `tf2_ros`。从仓库根目录安装本项目及同一基线的共享契约到已有 Python 环境。

```sh
source /opt/ros/humble/setup.bash
python3 -m pip install ./contracts ./minimal_vehicle
```

N10Plus UART 雷达可按 [独立雷达驱动说明](../driver/lidar/README.md) 构建并单独启动。
先加载 Humble/随车 underlay，最后加载本仓雷达 overlay，确认只有一个驱动使用
`/dev/wheeltec_lidar`；默认保持 `/scan` 和 `laser` frame。`minimal-vehicle-chassis`
不会自动拉起该雷达入口，底盘、TF 与 Agent 仍沿用各自启动方式。

使用已有云端配对流程产生的 `robot_id` 和设备令牌。在启动车端的进程环境中设置 `MINIMAL_VEHICLE_TOKEN` 为设备令牌。准备 JSON 配置文件，话题、雷达安装角度、扇区及速度数值按实际硬件填写。下例给出字段和单位，数值仅为示例。

```json
{
  "agent_url": "wss://robot.example/ws/agent",
  "robot_id": "paired-robot-id",
  "scan_topic": "/scan",
  "odom_topic": "/odom",
  "twist_topic": "/cmd_vel",
  "driving_settings_path": "vehicle.driving.json",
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
minimal-vehicle --config /path/to/vehicle.json
```

雷达的每束角度加上 `yaw_offset_rad` 后进入车身坐标，车头为 0，车尾为 π。前后扇区半宽以弧度配置。每次扫描按 `range_min` 与 `range_max` 取有效的扇区最短距离，并更新两个方向。有采样则持续按最后一帧处理，新帧方向为空时该方向恢复配置速度上限。五档曲线使用 `high_linear_mps` 作为 V。手柄转向直接乘所选档位角速度上限。手柄倒车按所选档位换算后再受 `reverse_linear_mps` 约束。

连接携带 Bearer 令牌，使用响应头的 epoch。心跳每秒发一次。状态快照通常每秒发一次，主地图有有效的扫描预览时约每秒发四次，软件急停状态变化时立即发送。5 秒内无配对的心跳回复时关闭连接，并按 1、2、4、8、16 秒退避重连，首次配对成功后恢复初始退避。认证失败或令牌被撤销会结束进程。重连后需要取得当次连线的 authority 和新输入。急停锁存在进程内保留，使用当前 revision 可立即复位，复位后须重新获取 authority 并开始新手势。

## 独立遥测与驾驶设置

配置 `odom_topic` 后，车端从 `nav_msgs/msg/Odometry` 上报原始父子坐标系、时间戳和 x/y/yaw。雷达预览每次推送最多生成 96 个点，使用原始扫描坐标系。任一路有数据即可独立上报，地图和 SLAM 定位可缺省。每个样本在车端首次收到时确定 2 秒展示期限，重复快照保留采集时刻和期限。两路各用自己的来源 ID 和序号，Agent 重连时继续沿用。展示时间字段不参与底盘输出，限速始终用最后一次完整扫描。

`driving` 是初值和恢复默认值，首次启动版本为 0。可选 `driving_maximum` 使用同一组速度字段提供网页可选上限，缺省以初始配置的速度为上限。成功保存会递增版本并按最近仍有效的归一化手柄输入重算输出。版本不符或保存失败会保留当前值。兼容字段 `degraded_linear_mps` 只存储和回传。已有持久文件会在启动时读取。默认路径是配置文件旁的 `<配置文件名>.driving.json`，可用 `driving_settings_path` 指定绝对路径或相对于配置文件目录的路径，父目录须已存在并可写。

状态快照包含车端软件急停与手动控制状态。网页轮速显示使用配置里程计消息的实测有符号线速度，单位为 m/s。尚未收到实测值时显示不可用。俯仰、横滚和独立车身速度估计仍需要各自确定数据接口。

CPU 和内存每秒读取一次 Linux `/proc/stat` 和 `/proc/meminfo`。CPU 使用率取可见 CPU 的两次采样差值，内存使用量取 `MemTotal - MemAvailable`。读取失败或缺字段时，相关值保持未知。采样只读取这两个文件。

## 手动静止 IMU 零偏测量（阶段 1）

此命令只测算并保存 Z 轴陀螺仪零偏，不改变运行中的网页 Yaw 或建图。保存后需在下次底盘启动时显式选择下方的校准模式才会应用；普通 `minimal-vehicle` Agent 和原厂商启动入口不自动读取该文件。命令只订阅原始 IMU 和轮速里程计，不创建 Twist 发布者、不调用服务、不连接云端，也不要求设备令牌。请在已有 ROS 2 环境、正确 ROS_DOMAIN_ID 中手动运行，不需要启动车端 Agent。

```sh
minimal-vehicle-imu-calibrate --config /path/to/vehicle.json --duration 30
# 等价模块入口；--help 不需要安装 ROS
python3 -m minimal_vehicle.imu_calibrate --config /path/to/vehicle.json --duration 30
```

复用 JSON 中的 `robot_id` 和 `odom_topic`；`odom_topic` 应指向原始轮速里程计（现场为 `/odom`），而不是融合后的 `/odom_combined`。默认 IMU 输入为 `/imu/data_raw`，默认输出为配置文件旁的 `<配置文件名>.imu-calibration.json`。可选配置如下，路径相对于车辆配置目录，父目录须存在且可写；输出不能覆盖车辆配置或驾驶设置文件。

```json
{
  "imu_calibration": {
    "raw_topic": "/imu/data_raw",
    "output_path": "vehicle.imu-calibration.json",
    "expected_frame_id": "imu_link"
  }
}
```

`expected_frame_id` 可省略；省略时记录首帧 IMU 的 frame，测量中 frame 不得变化。操作者须让车身和支撑面全程静止，先等待硬件温度稳定。轮速无法识别人工转动轮子不转的车身或支撑平台，命令不会自动检测或抵消这类运动，也不会自动停车。

默认测量 30 秒，`--duration` 必须为有限正数。命令最多等待一个请求时长以接收首帧有效轮速，再从该帧开始计时。采样期间轮速线速度 x 和角速度 z 的绝对值须不超过 0.005 m/s 和 0.005 rad/s，独立轮速消息的接收间隔及结束时年龄不得超过 0.5 秒。IMU Z 角速须有限，只有时间戳严格递增的消息计入样本；至少需要每请求秒 10 个独立样本（向上取整，且至少两个），首末 IMU 的消息时间跨度和本地接收时间跨度均须达到请求时长的 90%。这些资格仅作用于手动测量。

成功后输出 JSON，包含 `applied: false`、保存路径、robot ID、原始话题、frame、格式版本、Z 零偏（rad/s）、样本数、时长/覆盖跨度，以及最小值、最大值和总体标准差（rad/s）。估计值取 Z 角速中位数。文件通过同目录临时文件和原子替换保存；运动、数据不足、frame 不符、取消或写入失败时保留旧文件。记录读取接口要求 robot ID、话题和 frame 一致；这些是当前逻辑设备身份，无法识别沿用相同名称的硬件更换，更换 IMU 后须重新校准。不要将固定零偏校准理解为永久无漂移或绝对航向校准。

## 校准 IMU 底盘启动（阶段 2，显式选择）

项目提供可从安装 wheel 执行的底盘入口，需要现有 Humble `rclpy`、`launch`、`launch_ros`、`ament_index_python`、`sensor_msgs` 和 `robot_localization`，以及已安装的厂商底盘与描述包。在同一 ROS Python 环境重新安装 `./minimal_vehicle` 后使用。它只覆盖厂商默认模式（`robot_nav=false`、`carto_slam=false`），不提供其他导航或建图模式切换。

```sh
# 原厂商默认启动链，不读取校准文件
minimal-vehicle-chassis

# 在已授权切换底盘启动方式后，替代原底盘入口运行；不要与原底盘实例并行启动
minimal-vehicle-chassis --calibrated-imu --config /path/to/vehicle.json
# 等价模块入口
python3 -m minimal_vehicle.chassis --calibrated-imu --config /path/to/vehicle.json
```

未启用时直接包含厂商 `turn_on_wheeltec_robot.launch.py`。启用时从 ament 安装路径复用 `base_serial.launch.py` 与 `robot_mode_description.launch.py` 的默认配置，包括状态发布者和静态 TF；不包含厂商总入口或 `wheeltec_ekf.launch.py`，而是只启动一个同名 `ekf_filter_node`。这个 EKF 先加载厂商安装版 `config/ekf.yaml`，仅覆盖 `imu0=/minimal_vehicle/imu_corrected` 和 `imu0_config` 的索引11（Z角速）为true，其余14项为false；原 wheel inputs、frame、TF发布配置以及输出 `/odom_combined` 保持厂商默认值。负责人负责实际启动方式切换，本项目不自动停止、修改或部署任何服务，也不探测或驱逐已经运行的其他底盘实例。

校正进程用同一解释器执行 `python -m minimal_vehicle.imu_correct --config ...`，启动前读取阶段1的 profile 并核对 robot ID、原话题和可选预期 frame；缺失、损坏或不符时明确失败，整个校准启动不会开始。每条实际 IMU 的 frame 都必须与记录一致。输出固定 `/minimal_vehicle/imu_corrected`，原始输入不能与它同名（相对名字也按根命名空间解析），避免反馈。只对 `angular_velocity.z` 减去存档零偏，保留消息时间、frame、其他角速、加速度和原协方差；将 `orientation_covariance[0]` 置为 -1，声明原始 orientation 不可使用。EKF也显式关闭yaw融合，不能继续从旧姿态读入漂移。原始话题不覆盖，校正不学习新偏置、不冻结姿态、不发送任何速度命令。

IMU订阅使用sensor-data QoS（best effort），兼容原传感器的best effort或reliable发布；校正输出使用volatile/reliable、深度10，可被Humble EKF的reliable或best effort订阅接收。校正进程或项目EKF意外退出时，launch会关闭其整个启动树，并使项目入口以非零状态报告原因；正常退出流程不误报。运行期间更换profile文件不会热更新，需在下次启动读取。不要另行启动一个校正进程与此入口重复发布。

网页普通轮速及其里程计仍来自配置的 `/odom`；建图继续使用 `odom_combined → base_footprint` 的TF。此功能没有修改网页、云协议或地图逻辑。校正角速加轮速仍可能有残余零偏、温漂或滑移，真实效果须现场测量，不能据静止UI数值不变宣称永久无漂移。

只验证校正节点、不启动底盘时，可在已隔离的ROS环境运行 `minimal-vehicle-imu-correct --config PATH`（或 `python3 -m minimal_vehicle.imu_correct --config PATH`）。两个新入口的 `--help` 均无需ROS。

### 隔离 Humble 回放验证

本地纯Python测试覆盖profile校验、消息减偏与保留字段、无反馈和单EKF启动构造；不等于真实DDS或EKF验收。真实回放测试显式启用后，仅启动合成传感器、校正进程和两个对照EKF，不加载厂商base_serial、不接串口、不发布cmd_vel；两个EKF的TF和Odometry分别remap到私有对照话题，不发布现场 `/odom_combined`。在已source的Humble环境与空闲非零domain中运行（示例187须确认不被其他车使用）：

```sh
ROS_DOMAIN_ID=187 MINIMAL_VEHICLE_IMU_EKF_TEST=1 \
  python3 -B -m unittest discover -s minimal_vehicle/tests -p test_imu_ekf_ros.py -v
```

回放包含静止、有偏原始yaw、正向与反向0.01 rad/s慢转，输出实际Odometry和TF的各段航向斜率。静止要求对照原yaw融合仍漂、校正链路斜率绝对值小于0.0002 rad/s；转动段斜率须在目标值±0.002 rad/s内。这些是合成回放断言，不是实车验收阈值。测试未启用或缺少rclpy时明确skip；在本机无Humble环境时不能将skip当实际EKF通过。上车切换与真实静止/已知角度转动验收需另行授权并记录前后漂移率。

## 网页 IMU 校准作业（后端接口）

车辆 JSON 显式包含 `imu_calibration`（可为 `{}`）且沿原配置路径启动车端时，Agent 宣告 `imu.calibration.v1`。配置项与上面的CLI共用robot ID、原始odom/IMU、预期frame与profile路径；缺少此配置保持原Agent能力。本节是已接入的后端接缝，网页手写接线另阶段完成。

沿原有已认证WebSocket请求/response，使用两种严格payload，不新增HTTP入口或浏览器可指定的命令、路径、话题和时长：

- `imu.calibration.start`：`{"job_id":"客户端稳定随机ID"}`。网页测量固定10秒。首次请求耐久登记后立即返回waiting，不等采样；同ID始终返回原作业，终态也不重采。不同ID遇活动任务返回该活动任务、`reason="busy"`；若是CLI持锁而无活动网页作业，返回所请求ID的unknown/busy，不登记新任务。
- `imu.calibration.status`：`{}` 查询当前/最近；`{"job_id":"原ID"}` 只查该ID。没有历史且不指定ID为idle；指定ID找不到为unknown并保留所查ID。status绝不创建或重跑作业。运输超时、断线、换页面后应只查询原ID，不自行新建采样。

两种成功响应均为 `ImuCalibrationStatus`：`job_id: string|null`、`state`、`duration_seconds: 10`、`reason: string|null`、`summary: null|{sample_count,bias_z_rad_s}`、`applied: false`。state 为idle/waiting/sampling/saved/failed/interrupted/unknown；waiting表示已登记待子进程执行，sampling包含等待首帧静止轮速与实际采样，10秒不是从点击开始到结束的硬期限。summary只在saved提供，零偏单位rad/s；失败保留旧profile但不把旧摘要当成本次结果。reason枚举为busy、sampling_failed、storage_failed、worker_failed、service_interrupted；无详细ROS异常、绝对路径或凭据。saved只说明保存，下次使用校正模式启动读取；不证明已应用。

作业属于Agent服务实例，不属于单个WS连接。每个已接受ID和终态保存在canonical profile旁的`.jobs.json`，本版不淘汰已记录ID；服务重启只对账、不自动重跑。保存前先持久化拟写内容与SHA-256、旧profile摘要，再原子保存profile并落终态。进程在保存边界退出时，当前profile精确匹配拟写摘要且不同于旧摘要，才恢复saved；证据不足（包括新旧字节本就相同）为interrupted，不将存在的旧文件当成功证明。账本损坏或身份不符不会静默清空重采。

CLI与网页都将输出解析为canonical路径，并在该profile旁固定`.lock`文件上持OS advisory独占锁，覆盖采样、profile保存和网页终态记录；不锁被replace的profile本身、不删除锁文件解锁。网页父进程通过继承同一锁FD交给受控Python子进程，单独初始化ROS context；采样与文件写入不堵住Agent心跳/控制接收循环。网页worker有25秒监督上限（包含等首帧和采样），服务关闭会终止并回收它；WS关闭不终止它。所有这些时限仅作用于手动校准，不参与一般车控。

部署前提是一台车使用一个固定canonical profile；不同别名/软链接指向同一profile时仍共享锁，CLI会保存到真实目标而保留软链接。必须同步更新CLI与Agent到本版，旧版无锁CLI无法被网页强制约束。profile、锁和账本父目录须已存在可写，不能用删除账本或锁文件解除忙状态。此阶段未修改底盘启动或imu_correct，也不自动重启、激活、停车或发命令。

## 独立建图

启用时在车端 JSON 中添加 `mapping`。以下帧名和话题名是隔离验证样本。上车时把 `base_frame`、`odom_frame`、`map_frame` 按实际 TF 填写，并确认配置的 `scan_topic` 与扫描消息的 frame 一致接入 TF 树。建图需要每帧扫描时刻可用的 odom → base 和 base → 雷达变换。Odometry 消息用于独立遥测，车端依赖现有 TF 发布者提供变换。

```json
{
  "mapping": {
    "storage_path": "vehicle.maps",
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

`storage_path` 和三项 frame 为必填。存储路径可用绝对路径或相对于配置文件目录的路径。车端在专用目录内创建 `maps.sqlite3`，该目录须由该车端实例独占。其余字段的默认值见示例。分辨率单位为米，更新周期与 SDK 调用超时单位为秒。超时须大于两倍的更新周期。省略整个 `mapping` 即按遥控和独立遥测模式运行。

加载 ROS 环境后使用上面的 `minimal-vehicle --config ...` 入口。车端按地图选择启动并管理 `async_slam_toolbox_node`，给每次选择分配私有扫描、栅格、位姿和服务地址。恢复时先由该会话从持久位姿图生成栅格，然后接入扫描。续建采用 SDK 的首节点匹配方式，恢复后开始移动前应把车放在原建图起点附近。

在已安装 Humble `slam_toolbox 2.6.10` 的构建环境中，可以构建单进程原生入口。

```sh
source /opt/ros/humble/setup.bash
cmake -S minimal_vehicle/native/humble -B "$build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build" --target minimal_vehicle_humble --parallel 2
```

在车端原配置的 `mapping.native_executable` 填写构建后可执行文件的绝对路径，`minimal-vehicle --config ...` 会在原有 `SlamSession` 中启动该入口。省略此字段继续启动 stock SDK。两者沿用原有私有 DDS 地址、雷达输入和位姿输出。

没有固定扩展的已保存图使用 SDK 栅格读写。原生入口下，新会话在产生可显示的稳定栅格后改用该栅格。当前无标定 profile 时会积累自由证据，稳定表面保留未标定行为。固定 checkpoint 载入成功后直接显示重建的固定栅格。雷达及里程计显示继续独立更新。

固定地图的保存回调在同一原生 owner gate 内写 SDK 图、固定 checkpoint、栅格和摘要收据。车端校验收据后用现有 SQLite 事务提交，固定证据变化会推进 checkpoint，即使 grid ID 相同。恢复先载入 SDK 图，再核对准确锚表并重建固定栅格。若匹配的扩展损坏，激活失败并保留上一提交。stock 会话可读 SDK 图，已有固定扩展受存储保护。

实时主地图使用该会话的 `pose` 消息和同时间戳的底盘 TF 对齐地图与里程计坐标。每帧雷达预览只查询该采样时刻的 TF，最多投影 96 个点。车体 Yaw 是地图坐标系中绕 Z 轴的航向角。位姿和扫描更新可以沿用相同的栅格版本。地图扫描的展示期限从车端接收时起最多 0.5 秒，重复发送保留原截止时间。切图后只接收新会话的地图位姿和扫描。原始里程计和雷达独立上报。

保存时短暂停止该 SLAM 会话接收扫描，用同一份冻结的位姿图生成栅格并写出 SDK 的 `.posegraph` 和 `.data`。三项数据在同一事务提交，成功后更新目录版本和快照栅格。遥控、心跳和两路本地遥测在此期间继续运行。SDK 或存储失败时可用 `map.catalog` 检查 phase，已有提交可用新的操作 ID 再次激活。新建但还没收到有效栅格的地图出现在目录，快照在首个提交后发布地图引用和栅格版本。

支持 `map.catalog`、`map.create`、`map.activate`、`map.delete`、地图操作的 `operation.query`，以及 `map.manifest` 和 32×32 的 `map.tile`。Raster v1 使用 relay 提供的来源信息固定读版本，按行优先顺序提供每页最多 128 个 SHA-256 摘要。仅发生栅格内容或几何变化时更新 grid ID，Web 可以取回摘要发生变化的图块。独立 odom 和雷达仍按原始坐标系发布。地图 home、清空、校准、地图包导入导出、自动导航、任务、视频、日志设置和故障恢复返回 `unavailable`。

## 本地验证

使用已有 `pydantic` 和 `websockets` 运行。测试使用纯 Python 消息和同进程回环 WebSocket 对端。

```sh
PYTHONPATH=contracts/src python3 -B -m unittest discover -s minimal_vehicle/tests -v
```

测试覆盖五档限速、心跳和重连、遥控与急停、传感器快照、驾驶设置、地图操作、存储失败和栅格增量。可在已隔离、只允许本机通信的 Humble 环境启用真实 SDK 测试。它通过独立的合成传感器话题和本地回环 WebSocket 驱动车端入口。

```sh
source /opt/ros/humble/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=190 MINIMAL_VEHICLE_ROS_TEST=1 \
  PYTHONPATH="contracts/src:${PYTHONPATH}" python3 -B -m unittest discover -s minimal_vehicle/tests -v
```
