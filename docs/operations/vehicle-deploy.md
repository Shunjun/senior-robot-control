# 实车原位部署与数据迁移

实车继续使用原 `senior-robot deploy/start/stop/status/logs`、原 Docker 命令组和
`senior-agent-<control directory SHA256 前16位>.service`。deploy 只安装，start 才启动。
simulation、Jenkins 和 Caddy 沿用原行为。本轮开发没有操作真实车辆。

## 正式配置和数据

唯一正式配置是原 `senior-control/config.json`，示例见
[vehicle-real.example.json](../../config/vehicle-real.example.json)。车辆话题、速度、扇区、
`mapping` 和 `imu_calibration` 直接写在其中；`robot_id` 必须匹配原位 `device.json`。
凭据不搬迁、不重新配对，token 只注入 Agent 子进程内存环境，不写 argv、unit 或日志。

使用唯一字段 `cloud_url`，以及 `database`（默认 `vehicle.db`）、`ros_setup`、
`vendor_ros_setup`、`lidar_overlay`、`project_dir` 和 `ros_domain`。
`database` 可为控制目录内的相对/绝对路径，不可指向旧 `agent.db`、配置、凭据或目录外。
正式配置不再有 `minimal_vehicle_config`、`minimal_vehicle_lidar_overlay`、`agent_url`、
`driving_settings_path`、`mapping.storage_path`、`imu_calibration.output_path` 或旧
motion/safety/navigation/video 配置。仿真仍保留其独立配置结构。

运行先加载配置指定的 `ros_setup`，再加载厂商 underlay；只有雷达 child 最后加载指定
overlay。runtime 不硬编码 ROS setup，新示例使用 `/opt/ros/humble/setup.bash`。
overlay 须有 `local_setup.bash` 和 `live-n10plus.yaml`；原生引擎使用
`mapping.native_executable` 指定的已验证绝对可执行路径。它们是程序资产。
安装环境须有同版本项目、contracts、车辆包、ROS Python 依赖；启用 mapping 还需
slam_toolbox、ament_index_python 和 tf2_ros。本 CLI 不下载或构建资产。

雷达速度与姿态使用独立 `vehicle_telemetry_node` 程序资产，固定安装在
`<project_dir>/native-install/libexec/minimal_vehicle/vehicle_telemetry_node`，不增加操作员配置。
在 Ubuntu/Humble 离线验证后，以该版本源码的 `minimal_vehicle/native/humble` 为 CMake 入口，
将 `CMAKE_INSTALL_PREFIX` 设为 `<project_dir>/native-install`；不安装旧 motion ingress 节点。
安装、`ldd`、源码与二进制 SHA256 留证流程见
[遥测验证记录](../testing/2026-12-10-lidar-motion-telemetry.md)。`deploy` 本身不构建此资产。
运行时订阅 `/lidar/timed_sweep` 与 `imu_calibration.raw_topic`（缺省 `/imu/data_raw`）。
控制页的相对转角独立积分现有零偏校正和死区处理后的车体角速度，不应用历史校准。
车体原点固定为厂商安装树父帧 `base_footprint`，外参从扫描/IMU 各自源时刻的现有 TF 获取，
不得把 `laser_link` 的 URDF 旋转冒充实际 `laser` 安装。安装树未提供时对应计算值留空。

supervisor 在首个完整原始 TimedSweep 到齐后启动必需的融合进程，详见[启动次序](../../deploy/vehicle-deploy.md)。
上线 `imu_yaw` 前，先升级所有云端读方和网页，再升级 Agent 与配套 contracts，最后更新原生节点。
旧 Agent 会丢弃带新键的整条遥测。已经严格解析 `VehicleTelemetry` 的旧云端会拒绝新快照并断开连接。
新网页接收旧消息时保留原速度和图表，转角显示不可用。回滚时先恢复旧原生节点，确认新键已从上报和缓存中消失后再降级读方。
只在完整离线 ROS/基准验证后把资产纳入受控发布；本次没有部署或启动实车。

驾驶版本、IMU 成功测量/作业、地图/选择/操作回执统一保存在该 DB。
地图暂存 `.mapping`、SLAM 临时文件 `.tmp`、ROS `ros-home/ros-log`、锁和 `.runtime`
均在控制目录下。网页 IMU 作业接口的 `duration_seconds` 固定为 10，读取时重建，
没有增加作业时长列；完整测量仍保存实际 duration_s。

Docker 的 `project_dir`、ROS setup、overlay/native 路径指容器中的程序安装。
命令的 `--control-dir` 是宿主目录；原最深可写 bind mount 决定容器控制根。
运行、校验、config、device、database、日志、锁和停止回执使用同一个映射根。
相对数据库路径会随该根映射。共享容器须已运行；CLI 不启动、停止或杀死共享容器。

## 原命令

```sh
senior-robot deploy --control-dir /absolute/senior-control --dry-run
sudo senior-robot deploy --control-dir /absolute/senior-control
sudo senior-robot start --control-dir /absolute/senior-control
sudo senior-robot stop --control-dir /absolute/senior-control
senior-robot status --control-dir /absolute/senior-control
senior-robot logs --control-dir /absolute/senior-control
```

Docker 在相同命令前加 `docker`，例如：

```sh
senior-robot docker deploy --control-dir /absolute/senior-control --dry-run
sudo senior-robot docker deploy --control-dir /absolute/senior-control
sudo senior-robot docker start --control-dir /absolute/senior-control
sudo senior-robot docker stop --control-dir /absolute/senior-control
senior-robot docker status --control-dir /absolute/senior-control
senior-robot docker logs --control-dir /absolute/senior-control
```

保留原 `--container` 和默认 ros2。实车不支持显式 `--profile` 生命周期；仿真独立。
dry-run 只读输入并输出计划，不创建 DB、目录、备份或迁移回执，不启动/停止/reload。
Docker dry-run 仍 inspect 既有容器并用其原解释器校验。

## 一次性升级旧双配置

由负责人在维护窗口记录原 config、unit/drop-in、agent.env、enable 状态、实际数据、
overlay/native 安装来源及校验结果。保留旧数据文件、`agent.db` 和 `device.json`。
**不能直接移动 ROS install 树**：其中可能包含绝对前缀、RPATH、包索引或符号链接。
若现有 overlay/native 位于旧数据根，先在旧数据根之外构建/安装并验证，或使用其它
能验证包索引、依赖和运行位置的方案；不能把旧数据根保留为正式运行依赖。
在旧 config 中设置新的 `lidar_overlay`，如需替换 native，在其内联 `mapping` 中设置
已验证的 `native_executable`；旧字段保留至本次事务完成，以识别原单位。
`project_dir` 必须切到本次新发布目录。例如原实车使用
`/home/wheeltec/ros2_shared_dir/senior-robot-release-eee638ba`，应把它记录为一次性输入
`previous_project_dir`，并将 `project_dir` 改为已安装、已验证的新 release 根。
Docker 中这两个项目根都填写容器内路径；控制目录内相对 `lidar_overlay` 会按
bind mount 转为容器路径，控制目录外的绝对安装路径保持原值。
临时旧根只用于重新渲染并逐字节核验完整旧 unit，包括 ExecStart、ExecStop 和
WorkingDirectory；启动、停止及环境检查始终使用 `project_dir`，不会执行旧根代码。
成功事务自动从正式 config 中剥离 `previous_project_dir`，不新增 deploy 命令。
纯新版 release A 到 B 再部署也使用此一次性输入；不改变的话可省略。
不要仅复制目录后宣称可重定位；本地假 ROS 测试不能替代现场验证。

使用原安装的 stop 正常停机。检查 host inactive/failed、MainPID=0、ControlPID=0、
旧 IPC 消失、所有原锁释放。旧联合 runtime 必须有 version=2 且 resources 和
unconfirmed_cleanup 为空的 module-recovery.json。已有外部 supervisor 必须保留
匹配 run_id/组清单、groups_exited=true 的 stopped.json，且 owner.lock 释放。
不能删除锁或 `.runtime` 绕过停止证据。

历史静态 `senior-minimal-vehicle.service` 和旧显式 profile unit 必须由其原安装方式
正常停止、核对并禁用；CLI 不生成这种名称的新服务，也不猜测未知 unit 的归属。
支持原控制目录 hashed unit 的两类精确历史内容：原联合 service_runtime，及上一版
外部 vehicle.json 的 versioned runtime；unit、环境、权限、属主、系统链接必须匹配。
未知/篡改/孤立 artifact 拒绝覆盖。历史内容识别在代码中标注 `//Compatible`。

随后仍执行同一个 deploy。读取旧 vehicle.json 的实际 `agent_url` 作为唯一
`cloud_url`，保留原话题/速度/帧和指定 `ros_setup`；仅旧配置完全没有 ros_setup 时
沿用旧 wrapper 当时使用的 Humble underlay 默认值。来源只读，路径相对原 vehicle.json
解析；地图 SQLite、驾驶 JSON、IMU profile/jobs 经 Stage 1 importer 进入控制目录内
暂存 DB。地图仅导入 ID、名称、版本、选择与操作回执，丢弃旧图内容并推进地图及选择代次；
选中地图下次从空图重建，不导出、不迁移旧 checkpoint。驾驶和 IMU 数据仍完整导入。
import 数据和迁移标记同事务提交；不存在的来源不记作已导入。

安装 DB、内联 config、agent.env 和 unit 属于同一部署事务。旧存在的文件以
`.previous` 保留；原 config 和 unit 可逐字核查，旧数据文件和 agent.db 从不改写。
该既有部署流程对受支持的目标 DB先通过 SQLite backup 复制到暂存 DB，导入只修改暂存副本。
它不是旧大库瘦身入口：含 `map_checkpoints` 的 `schema:1` 必须先执行下面的离线重建，
不得让部署或运行时对旧大库做通用 backup/VACUUM。
导入/安装/reload 失败恢复原 config/DB/环境/unit/链接，不启动旧或新硬件。
成功后再次部署只使用内联 config，不再读旧数据根，import marker 防止重入。

已有 `.previous` 会阻止覆盖回滚证据。失败后检查原文件已恢复，保留并审查备份，
不要直接重试覆盖；成功后在维护验收完成前也保留这些文件。进程中断/断电可能留下
部分已安装文件及 `.previous`，本实现不会自动猜测恢复或自动启动。由负责人保持
停机，对照备份逐项恢复 config/DB/环境/unit（原先不存在的 DB须撤下归档），恢复
原链接并 daemon-reload，然后重新核对停止证据和整个计划，再决定 start。

## 旧地图大库停机重建

新运行时仅接受 `schema:2`，没有 `map_checkpoints` 或替代表。`maps` 只存相对文件引用、
摘要及小元数据；相对路径以实车 `senior-control/.mapping` 为根，文件位于
`.mapping/map-files/<随机组 ID>/`。完整图组落盘、
目录 rename 与 fsync 后才提交 SQLite 指针，提交成功后回收旧组。正常连存只留当前完整组；
中断留下的有归属标记且无引用的暂存/完整组在重开或下次保存时回收，不删除未知文件。
软删除保留目录记录和最后图组；清空保留地图身份，推进代次并撤销当前引用，从空图启动。

以下为现场负责人维护步骤，本次开发不执行停机、实车访问或替换：

1. 确认已接受损失边界：所有既有地图 checkpoint 丢弃，包含软删除地图的旧 payload；
   地图 ID、名称、版本、选择、软删除标记、操作回执、驾驶设置、IMU 校准和任务保留。
   地图及选择 generation 各加一，旧回执保留原代次。配对凭据和配置文件不在复制范围，原样保留。
2. 核对 `vehicle.db` 的实际控制根、大小、属主与 inode。若磁盘已满，先在批准范围释放无关
   日志等空间，供旧 hot journal 的正常恢复和独立小库使用；不复制整个旧大库，不 DROP/VACUUM，
   不删 `-journal`、`-wal`、`-shm`，不使用 immutable 打开未恢复的库。
3. 按已有 stop 流程停止所有 DB/硬件 owner，核对进程组退出、锁释放和正常停止证据。
   保持停机，用原属主及普通 SQLite **可写连接**打开旧库，让 SQLite 自身先恢复 hot journal：
   `sqlite3 /实际控制根/vehicle.db 'PRAGMA quick_check; PRAGMA foreign_key_check;'`。
   预期 quick_check 为 `ok`、外键检查无输出，随后正常关闭连接；若失败保留原库和 journal，
   先处理空间/权限/完整性问题，不绕过恢复。确保正常关闭后没有 SQLite sidecar；工具遇到任一
   sidecar 都拒绝，工具自身不会恢复。不要为了通过工具手删 sidecar。
4. 在安装了新代码、依赖的离线维护环境运行
   `python -m minimal_vehicle.rebuild_database /实际控制根/vehicle.db /实际控制根/vehicle.light.db`。
   输出必须不存在，且与控制根同卷。工具仅只读打开已恢复的旧库，严格校验 schema、白名单列、
   代次、外键、轻数据逐值比较和目标完整性；从不 SELECT checkpoint 表或导出其 payload，
   不覆盖或删除输入/既有输出，不修改服务、配置或部署入口。失败保持停机并核对错误，
   不把不完整结果安装为运行库。
5. 独立核对新库 `PRAGMA integrity_check` 为 `ok`、`PRAGMA foreign_key_check` 无输出，
   新库 schema 为 `schema:2` 且无 `map_checkpoints`；逐项比较上述轻表内容、地图/选择的
   generation 加一、所有 checkpoint 引用为 NULL，并核对原库 inode、大小和修改时间未被工具改变。
   确认新库属主、0600 权限、控制根和图目录权限及配对文件均正确。
6. 仍保持停机，按已核对的**精确路径**在同一卷将旧库 rename 到一个不存在的退役路径，
   再将验收后的小库 rename 为原 `vehicle.db`。不允许运行进程跨替换持有旧连接。
   发生中断时由负责人根据 inode 明确哪个是旧库、哪个是新库，核对完成后再继续，禁止猜测启动。
   rename 本身不释放旧大库占用；独立验证新位置和全部轻数据后，才删除明确记录的退役 inode，
   核对无进程持有它且空间已释放。不对目录做通配删除，不动旧 journal、凭据或其他 DB。
7. 使用原有部署/启动入口。确认保留的地图仍选中且从空图建图，首次完整保存生成文件组，
   重复保存只保留当前完整组；检查回执、驾驶设置、IMU 校准/任务和配对仍可用，再结束维护。
   原 `maps.sqlite3` 的导入标记保留，因此旧图不会在启动时重新导入。

## 状态与验证边界

status 分开显示 Process、Runtime、ROS IPC、Cloud；active 和旧日志不证明云认证或
硬件就绪。新 runtime 不使用旧 agent IPC。Runtime 的 stopped 需当前回执和释放锁。
停机按 Agent → 雷达 → 底盘回收整个 PGID；child 提前退出即收敛其余组，不自动重启。
详见[运行与监督边界](../../deploy/vehicle-deploy.md)。

本地测试使用临时目录、真实本机进程和假 ROS/云端，不替代 Linux systemd/Docker、
真实 Humble/厂商 launch、串口、TF、云认证和资产可重定位验收。现场由负责人核对
唯一硬件 owner、cmd_vel publisher、正常停止后整个组退出及数据一致性。本轮不连接
车辆，不改 simulation、Jenkins、Caddy，不启用额外车控门槛。
