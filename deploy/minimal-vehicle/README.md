# WHEELTEC 简化车端正式服务

本目录替代现场临时 supervisor，保留 `senior-minimal-vehicle.service`、共享 Docker 容器
`ros2` 和已验通的厂商默认底盘。仅监督三个固定进程组，不添加重启策略或行为调度。
不提供安装器，不复制/生成实际配置、地图或凭据；真实迁移由负责人单独操作。

## 路径与依赖

| host 与容器中的路径 | 用途 |
| --- | --- |
| `/home/wheeltec/ros2_shared_dir/senior-minimal-vehicle` | 下文 `LIVE`，现有 Python 源与生产数据 |
| `LIVE/deploy/{runtime.sh,supervise.py,stop.sh}` | 本目录三个入口文件的安装位置 |
| `LIVE/vehicle.json` | 原车辆配置，Agent 沿同一绝对路径读取 |
| `LIVE/minimal_vehicle`、`LIVE/contracts/src` | 保留现场原有 Python 源码搜索路径 |
| `LIVE/<已安装雷达overlay>/local_setup.bash` | 独立雷达最后加载的环境 |
| `LIVE/<已安装雷达overlay>/live-n10plus.yaml` | 当前雷达参数，原位保留 |
| `/home/wheeltec/ros2_shared_dir/senior-robot-control/.venv/bin/python` | 原有车端解释器 |
| `/home/wheeltec/ros2_shared_dir/senior-control/{device.json,config.json}` | 原配对身份/token 和 ROS 域，只读 |
| `/opt/ros/humble/setup.bash` | Humble 环境 |
| `/home/wheeltec/wheeltec_ros2/install/setup.bash` | 厂商 underlay，含底盘、EKF、描述与依赖 |

需要 Linux、bash、Python 3.10+、fcntl、可读 `/proc`、Docker、host systemd，以及现有
车端 Python/ROS 依赖。这里不重新安装源码。服务以 host root 操作 Docker，运维沿用
`sudo`，不改变 Docker 权限或用户组。上表共享目录当前同名，迁移前仍须核对 bind mount。

配对目录必须私有。device.json 须为非软链普通文件、无 group/other 权限、不超过
4096 字节、与配对目录同属主，robot_id 与 vehicle.json 相符。token 只读到 supervisor
内存，仅注入 Agent 子进程环境，不传给底盘/雷达，不写 argv、unit 或日志。
root/同 UID 能读取进程环境，仍在原有权限边界内。

## 启动接线

容器内的调用形式为：

```sh
bash /home/wheeltec/ros2_shared_dir/senior-minimal-vehicle/deploy/runtime.sh run \
  /home/wheeltec/ros2_shared_dir/senior-minimal-vehicle \
  /home/wheeltec/ros2_shared_dir/senior-minimal-vehicle/现场已有的雷达overlay目录
```

手动启动仅限已获准维护窗口，不可与 systemd 或旧 supervisor 并行。
正常运行由 unit 调用，不依赖交互 shell。runtime 先 source Humble，再 source 厂商
underlay，用原解释器运行 supervisor。可通过 `MINIMAL_VEHICLE_PYTHON`、
`MINIMAL_VEHICLE_CONTROL_DIR`、`MINIMAL_VEHICLE_ROS_SETUP`、
`MINIMAL_VEHICLE_VENDOR_SETUP` 显式选择安装布局，默认均为上表路径；这些变量不含凭据，
当前 unit 不覆盖它们。使用前应核对路径，不可换成 host 的非 ROS Python。

supervisor 只读现有 senior-control/config.json 的 ros_domain，缺省/null 沿用 0，
非法值则失败。三个子组按序启动，均继承同一 ROS 域：

1. `ros2 launch turn_on_wheeltec_robot turn_on_wheeltec_robot.launch.py`。
2. 独立 bash source 指定 overlay 的 local_setup.bash，再运行
   `ros2 launch lslidar_driver n10plus.launch.py params_file:=<同一overlay>/live-n10plus.yaml`。
3. 原解释器 `python -Bu -m minimal_vehicle.agent --config <LIVE>/vehicle.json`。

不启动厂商 wheeltec_lidar.launch.py、旧 adapter/motion/navigation 栈或诊断 Agent，
不重新 stage 配置、不添加 IMU 校准模式。雷达与 Agent 原有重连行为不变。
任一必要 child 提前退出（含 exit 0）即收敛其余组并以非零退出，不自动重启。

## systemd 安装交接

项目 unit 保留原服务名、原冲突 `senior-agent-7ff3ec16e7809371.service`、
docker start ros2、network/docker 顺序与 multi-user.target enable 策略，不添加 Restart。
Type=simple 的 active 仅表示服务进程运行，不代表云端认证或硬件已就绪。

负责人迁移时把三个入口装至 LIVE/deploy/，把 unit 安装至 host
`/etc/systemd/system/senior-minimal-vehicle.service`。
**安装副本的 MINIMAL_VEHICLE_LIDAR_OVERLAY 必须设为现场已验通的 overlay 绝对路径**，
可修改该 Environment 行或通过 systemd drop-in 覆盖。仓库不固定雷达提交号；默认
LIVE/lidar-overlay 仅为安装参数位置，不会创建软链、构建或替换现有 overlay。

入口通过 bash/Python 执行，无需 executable bit；文件应由可信维护者管理，不可被其他
用户改写。维护窗口运行 `sudo systemctl daemon-reload`，验收切换后按原策略
`sudo systemctl enable senior-minimal-vehicle.service`；启动/停止仍用
`sudo systemctl start/stop senior-minimal-vehicle.service`。本次不在车端执行这些操作。

不要复制其他 unit 的 ProtectHome=true 隐藏 `/home/wheeltec`。host ExecStop 经 stop.sh
用绝对 /usr/bin/docker exec ros2，在容器内请求同一 supervisor，不停止共享容器。
systemd 回收 host Docker 客户端的 cgroup 不等于回收容器内硬件进程。

## 停机证据与机制边界

私有 LIVE/.runtime/ 内保存 exclusive owner.lock、含随机 run_id 的 current.json、
request.json 和 stopped.json。stop 请求绑定当前 run_id；仅同 run_id、同组清单的
stopped 回执且 owner 已释放锁才确认成功。旧请求/回执不确认新运行；此前运行没有
可信回执时，新启动拒绝。不能删除状态文件强行解锁。

先给 Agent SIGTERM 并等整个组退出，让现有 Agent 有机会发零速并关闭地图；再回收
雷达、底盘。每组依序升级信号，最多 10 秒；stop 等待 45 秒，host TimeoutStopSec=55。
保留已退出 leader 的 PGID，核对整个组的 live members，不能仅 wait(leader)。只在组
停机阶段边界读进程表，正常运行不扫描 `/proc`；等待中仅检查已跟踪 PGID。
zombie 已退出且不持有硬件资源，不算 live member；直接 child 仍执行 wait 回收。
无法确认、权限不足或 supervisor 强杀时不发成功回执，stop 非零并保留证据。

**证明只覆盖三个固定组，不涵盖主动 setsid/setpgid 脱组的后代。** 仓库独立 N10Plus
launch 仅定义一个 Node；厂商底盘 launch 在外部 underlay，本仓库无法证明其完整树
不会脱组。迁移前负责人须检查实际 launch/包装命令和运行时 PGID，确认底盘、EKF、TF、
雷达与其后代留在三个组内，且没有另一个未归属的硬件 owner。发现脱组/不明占用应阻止
迁移并上报，不能扩大 kill 范围或声称已清理。这种 PGID 机制也没有跨 PID 复用的持久
birth registry，不应对长期失联的旧 PID 手动补发信号；本实现不搬入旧 recovery 框架。

## 隔离验证与验收后清理

集成测试运行真实本机子进程和进程组，仅用临时 helper 替代 ROS/硬件/云端 Agent。
覆盖 shell 启动管线、overlay 参数、ROS 域、token 隔离、顺序停机、leader 先退出仍有组
成员、child 早退、旧回执、新运行、supervisor 丢失拒绝替换及凭据私有权限：

```sh
python3 -B -m unittest discover -s tests/deploy -p test_minimal_vehicle_runtime.py -v
bash -n deploy/minimal-vehicle/runtime.sh deploy/minimal-vehicle/stop.sh
ruff check deploy/minimal-vehicle/supervise.py tests/deploy/test_minimal_vehicle_runtime.py
systemd-analyze verify deploy/minimal-vehicle/senior-minimal-vehicle.service
```

沙箱禁止进程表读取时须报告权限问题；macOS 的 ps 分支通过不能替代 Linux `/proc` 与
systemd 验证。systemd verify 的本机 Docker executable/旧 unit 缺失应与语法错误区分。

负责人车端迁移前记录旧 unit/enable 状态、精确清单，证明旧 owner 退出，设置原 overlay
路径，保持原 vehicle.json、maps、驾驶设置、校准与配对不变。无控制输入时只订阅验收
scan/odom、唯一 cmd_vel publisher 与零速，另核对云端已有认证心跳，不用 monkey patch
生成标记。正常 stop/restart 后核实三组与硬件占用、数据未迁移，才清理旧文件。

白名单候选仅为 LIVE 下的 runtime-new.sh、supervise-live.py、stop-runtime.sh、
candidate-agent.py、stage-config.py、probe-live.py、deploy-live.sh，及确认残留的
runtime.sh、observe.py、stop、supervisor.started、supervisor.stopped。
须先确认新 unit/进程/回滚链不再引用这些精确路径并归档证据；此处无自动删除逻辑。

保留整个 senior-control、当前 overlay（含 live-n10plus.yaml）、厂商 underlay、项目
.venv、live Python 源、vehicle.json、驾驶设置、IMU profile/jobs、maps 及日志留存资料。
不能按 live/new/overlay 命名或通配符清理，不能删除 .runtime 解除未确认运行。
任何停机不明先停止迁移和清理，留给负责人查证。
