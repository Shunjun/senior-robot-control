# 实车部署与原命令接管

实车只有简化版作为部署入口。原命令、unit 身份和配对目录保留；deploy 只安装，不启动，start 才运行。仿真仍由原 kind=simulation 分支处理，云端 Jenkins、Caddy、Compose 不参与车端部署。

## 现场配置是唯一权威

在原控制目录 config.json 中增加两个必填路径：

- minimal_vehicle_config：已经验收的 vehicle.json。
- minimal_vehicle_lidar_overlay：已经安装且验通的 N10Plus overlay，须含 local_setup.bash 与 live-n10plus.yaml。

两者可用绝对路径，或相对于控制目录 config.json 所在目录的路径。Docker 的 project_dir 和两个新版路径均指容器中的安装位置；control-dir 仍是 host 绝对路径，必须经过现有最深可写 bind 校验。不要移动配置文件：驾驶设置、地图、IMU profile/jobs 的相对路径以 vehicle.json 所在目录解析。

保留原 project_dir、vendor_ros_setup、ros_domain、配对身份和实际数据。统一目录继续用 device.json。robot_id 必须与原凭据一致，token 只读到 supervisor 内存并只传给 Agent 环境，不写 unit、argv、agent.env 或日志。不需要重新配对或创建 Linux 账户。

vehicle.json 必须提供 agent_url、robot_id、scan_topic、twist_topic、scan_sectors 三项角度与 driving 五项限速；可选 odom_topic、driving_maximum、driving_settings_path、mapping、imu_calibration 仍使用原值。缺少值就修正现场配置，不能从样例生成速度、地图或 TF 帧，也不能把旧 motion/safety/navigation 配置直接转换成这些字段。

新版代码与 contracts 使用 project_dir 的同一版本；不要继续从现场临时 LIVE 源树加载 Agent。原 .venv 须使用本次版本的 vehicle-manager，并已安装匹配的 contracts/minimal_vehicle 及 Python 依赖，能导入 rclpy、sensor_msgs、nav_msgs、geometry_msgs。需要安装时，在原 ROS Python 环境中安装 ./contracts 与 ./minimal_vehicle，不替换原凭据和数据。启用 mapping 还需已有 slam_toolbox、ament_index_python、tf2_ros；原 native_executable 可执行文件保持原路径。已有可用 overlay/native 引擎无须重编译；不存在时先由负责人另行构建安装，本 CLI 不下载、编译或回退驱动。

运行环境先 source /opt/ros/humble/setup.bash，再 source 厂商 underlay；只有雷达 child 最后 source 指定 overlay，并运行 n10plus.launch.py params_file:=<overlay>/live-n10plus.yaml。保持现有串口、屏蔽角和 frame；确保没有第二个串口 owner。本次不启用 IMU 校正底盘或旧导航运动模式。

## 原命令

本机使用：

```sh
senior-robot deploy --control-dir /absolute/original-control --dry-run
sudo senior-robot deploy --control-dir /absolute/original-control
sudo senior-robot start --control-dir /absolute/original-control
sudo senior-robot stop --control-dir /absolute/original-control
senior-robot status --control-dir /absolute/original-control
senior-robot logs --control-dir /absolute/original-control
```

Docker 使用原 docker 命令组；共享容器须由负责人提前启动，本 CLI 不启动或停止它：

```sh
senior-robot docker deploy --control-dir /absolute/original-control --dry-run
sudo senior-robot docker deploy --control-dir /absolute/original-control
sudo senior-robot docker start --control-dir /absolute/original-control
sudo senior-robot docker stop --control-dir /absolute/original-control
senior-robot docker status --control-dir /absolute/original-control
```

保留 --container NAME、默认 ros2 与原容器映射；Docker 不支持 --profile。实车只使用 --control-dir（或其原默认目录）；显式 real --profile 的 deploy/start/stop/status/doctor/logs 均拒绝，不再提供兼容部署或生命周期回退。--profile 仅保留独立仿真与配对用途，即使文件名为 config.json 也不能绕过此限制。原 Python CLI 的 --container 也只使用已经运行的容器。

dry-run 只读配置、输出完整生成 unit 和路径；不调用启动、停止、安装、reload，也不连接云端或 ROS。Docker 预览仍按原契约 inspect 已运行容器并在其原解释器中校验。doctor 只加载运行环境和验证依赖，不起硬件、SLAM 或 Agent。生成 unit 指向 project_dir/deploy 的版本化 runtime/supervisor，不再部署独立旧 agent。

## 已安装服务升级和现场静态 unit 接管

统一目录 unit 身份仍由规范控制目录路径的 SHA256 前16位决定。部署程序只升级本控制目录的精确已知 unit/环境内容，并验证类型、权限、属主及 systemd 链接归属；未知或不完整配置拒绝替换。不再识别、归档或升级旧显式 profile 静态模板及其 /etc 环境文件。

升级前由负责人用原 stop 停机。仅 inactive/failed、MainPID=0、ControlPID=0 不足以证明硬件已经退出：还须原锁释放、旧 IPC 消失，存在的 module-recovery.json 是版本2且无 resources/unconfirmed_cleanup。旧联合 runtime 升级必须有该清理账本；不知道如何证明时停止迁移，不删除锁/账本绕过。旧显式 profile 实例须由负责人使用其已安装服务管理方式正常停机、禁用，并核对外部 adapter/硬件与启用状态；不能依赖已退休的 --profile stop。control-dir 的 deploy/start 会拒绝仍 active/enabled 的已安装旧 stem 单元，socket、锁或清理证据残留也会阻止接管。未知归属留待人工交接，不隐式停止或删除旧服务。

现车已经运行的 senior-minimal-vehicle.service 本轮不操作。实际接管必须在维护窗口先记录其 unit/drop-in、enable、overlay、启动布局和 PGID，正常停止并确认同一 run_id 的三组 stopped 回执与 owner.lock 释放，再禁用该静态 unit。deploy/start 会拒绝仍 active 或 enabled 的静态 unit，不能生成并行服务接管它。静态 unit 文件仍作为项目版本化的既有安装记录，不是第二套默认安装流程。

新 unit 不自动重启。停止按 Agent → 雷达 → 底盘顺序确认整个 PGID，CLI 等待60秒、unit 停机55秒、supervisor stop 等待45秒；失败不会继续 restart。进程组机制不涵盖主动 setsid/setpgid 脱组的后代，负责人须核对实际厂商 launch 后代归属及唯一硬件 owner。无法确认就保留证据，不扩大 kill 范围。

已知旧文件替换前保留 .previous 证据，失败恢复原文件/链接且不自动启动旧硬件。已有 .previous 或孤立 artifact 时拒绝再次覆盖，由负责人先审查恢复/归档；不自动清理证据。deploy 不改 enable 策略、不启动车端。之后手动 start 使用同一安装计划，配置变更须先重新预览和部署。

## 数据、状态与验收

保留整个原控制目录、vehicle.json、地图目录/maps.sqlite3 与其 WAL/SHM/固定扩展、驾驶设置、IMU profile/lock/jobs、日志、overlay 和厂商 underlay。旧 agent.db 不作为新版地图导入。禁止删除 .runtime 解锁。已安装副本的临时脚本仅在 unit、进程和回滚链均无引用并归档后按精确清单清理，不能按 live/new/overlay 通配符删除。

status 分开显示 Process、Runtime、ROS IPC、Cloud。新版不用旧 agent.sock identity；service active 不代表硬件就绪或认证成功，旧 connection_opened 日志不能作为新版证据。当前 Cloud 明确 unverified，Runtime 只在匹配当前 run_id/组清单的停机回执与锁证据成立时显示 stopped；缺证据如实 unverified。

维护窗口验收只订阅 scan/odom、检查唯一 cmd_vel publisher 与零速，核对真实云认证心跳、正常 stop/restart 后三组退出及数据未变。离线测试和静态 unit active 均不能替代这些现场证据。详见 deploy/vehicle-deploy.md 的监督边界。
