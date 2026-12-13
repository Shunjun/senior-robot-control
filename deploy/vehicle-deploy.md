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

私有 `.runtime` 有 owner.lock、随机 run_id、current/request/stopped.json。
停止请求必须匹配当前 run_id 和组清单；旧请求、旧回执不能确认新运行。
先停止 Agent（保留其发零速机会），再融合、雷达、底盘；各组依次升级信号，最长 10 秒。
supervisor stop 最长45秒，unit 55秒，CLI 60秒；失败不会继续 restart。
保留已退出 leader 的 PGID，核对全部 live members，zombie 不算运行资源持有者。
只在组停机边界读进程表，正常运行不扫描进程表。

证明只覆盖这三个组，不涵盖主动 setsid/setpgid 脱组的后代。真实厂商安装属于外部
underlay，负责人须在维护窗口检查实际进程树、PGID、唯一串口 owner 和正常退出。
缺乏权限、supervisor 强杀或后代无法确认时，不发成功回执，不扩大 kill 范围。
禁止删除 `.runtime` 或锁强行解锁；长期失联 PID 不能据此手工补发信号。

隔离检查：

```sh
python -m pytest senior_control/tests/test_control_directory_cli.py tests/deploy/test_minimal_vehicle_runtime.py senior_control/tests/test_shell_cli.py
bash -n deploy/vehicle-runtime.sh deploy/vehicle-stop.sh bin/senior-robot.sh
```

macOS ps 和 PTY 需要测试进程拥有系统读取权限；其结果不能替代 Linux `/proc`、
systemd、真实 Docker bind、Humble SDK/硬件和云认证验证。此文档与代码更新没有部署
到真实车辆。旧数据和安装副本保持只读归档，验收后仅按负责人核定的精确清单处理。
