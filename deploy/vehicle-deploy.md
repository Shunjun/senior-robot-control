# 车辆版本化运行入口

正式操作见[原位部署与迁移](../docs/operations/vehicle-deploy.md)。入口仍为原
senior-robot CLI 及其 Docker 命令组，unit 仍为控制目录 hashed 名称。
`senior-vehicle.service` 仅为配置参考，不作为第二个服务安装。

生成 unit 从 `project_dir/deploy/vehicle-runtime.sh` 调用同目录 supervisor，明确传入
config、device、ROS 域、overlay、项目代码、Python、ros_setup 和厂商 underlay。
配置是原 control/config.json；数据、ROS 日志、暂存、锁和 `.runtime` 均在 control 下。
包源码保留 `minimal_vehicle` 名称，正式入口和运行环境不使用该历史公共前缀。
Python 搜索路径按同版本项目/契约/manager → 所选驱动 overlay → 厂商 → ROS 拼接；启动时不继承调用者源码。

四个子组使用同一 ROS_DOMAIN_ID：

1. `minimal_vehicle.chassis --config`，组合项目 chassis overlay 的串口和车型安装 TF。
2. 同版本 `minimal_vehicle.agent` 尽早提供管理和观测，读取同一 control/config.json。
3. 轮速、原始 IMU 和安装 TF 到齐后直接 exec 所选 overlay 的 lslidar_driver_node，保留 /x10、节点名和 live-n10plus.yaml；lidar_serial_port 可覆盖默认串口。
4. 完整原始 TimedSweep 到齐后启动同版本 vehicle_telemetry_node 融合；融合里程计、TF 和补偿圈到齐后才恢复已选地图。

token 从原 device.json 私有文件读取，只进入 Agent 环境；unit/env 文件和硬件子组
没有 token。IMU 校准沿已有配置和数据库生效，不增加操作开关、导航或第二个硬件 owner。

既有驱动 overlay 还须构建 `driver/chassis` 的 `turn_on_wheeltec_robot`，
并保留独立使用的厂商 serial、wheeltec_robot_msg 和车型描述 underlay。
运行和环境检查均 source 该 overlay；检查底盘包、消息模块和可执行文件来源。
原始话题不变，EKF 输入改为同一 C++ 节点的 corrected 话题；更新记录不会重启 EKF。

私有 `.runtime` 保存 `owner.lock`、`current.json`、启动就绪记录 `ready.json` 和
主动停止请求 `request.json`。监督器取得锁后检查上一轮记录的底盘、Agent、雷达、融合定位
和已启动的相机主进程。PID 必须仍是该轮的会话首进程，并有相同的 `SENIOR_STARTUP_RUN`。
锁被持有或有任一匹配的主进程时拒绝重启。锁已释放且已记录主进程都退出后可重新启动。
若权限等原因使已定位主进程的身份无法核对，启动会报告进程检查错误，状态显示未核实。
旧 `stopped.json` 原样保留，退出无需生成凭据。监督器与主进程一起意外退出后，
孤立后代可能继续占用资源，启动检查只核对已记录的主进程。

主动停止按当前 `run_id` 发请求。先停止 Agent，保留其发零速的机会，再停止融合定位、
雷达和底盘。可选相机组可并行清理。单组按既有顺序升级信号，等待窗口为 6、2、2 秒。
监督器停机客户端最多等待 45 秒，unit 和 CLI 的超时分别为 55、60 秒。客户端拿到锁后
核对同一轮跟踪进程组的所有存活成员，包括组首进程退出后留下的后代。僵尸进程视作已退出。
进程组仍有存活成员或无法核对时，主动停止失败，`restart` 到此为止。
组清理覆盖同一 PGID 内的进程。主动脱组的后代可能仍在，真实厂商进程树、PGID、
唯一串口 owner 和正常退出由负责人在维护窗口核对。保留 `.runtime` 和锁文件，
避免给历史 PID 发送信号。

隔离检查：

```sh
python -m pytest senior_control/tests/test_control_directory_cli.py tests/deploy/test_minimal_vehicle_runtime.py senior_control/tests/test_shell_cli.py
bash -n deploy/vehicle-runtime.sh deploy/vehicle-stop.sh bin/senior-robot.sh
```

macOS ps 和 PTY 需要测试进程拥有系统读取权限；其结果不能替代 Linux `/proc`、
systemd、真实 Docker bind、Humble SDK/硬件和云认证验证。此文档与代码更新没有部署
到真实车辆。旧数据和安装副本保持只读归档，验收后仅按负责人核定的精确清单处理。
