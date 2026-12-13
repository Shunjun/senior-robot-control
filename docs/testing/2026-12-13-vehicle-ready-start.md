# 阶段 A：错峰启动和雷达直启（离线）

基线：干净工作树，HEAD `a6f0315fbd2b0cb50f761167e303bf8003695a9c`。
分支：`feat/vehicle-ready-start`，正常合回目标 `feat/vehicle-relocalization`。
未提交、推送、合并；未接车、使用 VM 或启动产品/开发服务。

## 实现与接口

- 监督器按 chassis → agent → lidar → localization 启动，按 agent → localization → lidar → chassis 退出。
- 保留 run_id、进程组退出证明、旧请求与旧回执隔离。`current.json.waiting_for` 表示下一等待阶段。
- Agent 在现有 RosIO 节点和 spin 循环中订阅真实输入。`ready.json` 原子替换，带当前 run_id 和已观察输入；监督器不接受旧 run 回执。
- 轮速、原始 IMU、安装 TF 到齐放行雷达；完整原始 TimedSweep 放行融合；融合里程计、TF 与对应原始 source 的补偿圈到齐后恢复已选地图。无雷达期间 Agent 和停止入口继续运行。
- 动态输入时间不得早于本轮启动。静态安装 TF 允许零时间戳；依赖原有监督器在替换前证明旧进程组全部退出，避免静态 TF 永久等待。安装链使用融合器真实车体帧 base_footprint，经任意完整静态链到雷达帧；监督启动从所选 live-n10plus.yaml 读取 frame_id，当前源码配置为 laser。融合 TF 使用原生程序实际发布的 odom_combined → base_footprint，与 SLAM 可选的显示/建图帧配置分离。
- 直接 exec 所选 overlay 的 `lib/lslidar_driver/lslidar_driver_node`（兼容 isolated 安装的 `lslidar_driver/lib/lslidar_driver/lslidar_driver_node`），保留 `/x10`、`lslidar_driver_node`、`live-n10plus.yaml`，默认 serial_port 为 `/dev/wheeltec_lidar`，配置 `lidar_serial_port` 可覆盖。先 source overlay，继承动态库环境。
- `Mapping.startup_inputs` 控制重型启动；输入缺失时管理切图/建图返回可恢复错误，不在管理处理期间无限等待。
- `Mapping.run(initial_matching_complete=callback)` 在首轮恢复结束（也包括无地图或恢复失败）通知。`Nav2Action.initial_matching_complete()` 幂等释放一次预检，供 C 在首轮匹配释放计算资源、包括等待人工时调用；C 未集成时当前恢复流程仍会调用。无地图无需等待融合即可完成此通知。Nav2 仍按导航任务启动。
- 非监督器启动保留原有行为；兼容入口有 `//Compatible` 标记。

## 实际验证

系统默认 Python 3.14.4 没有 pytest。使用主工作区已有 Python 3.10.22 / pytest 8.4.2；从本机 uv 缓存复制 websockets 15.0.1、httpx 0.29.0 到 `/tmp/vehicle-ready-deps`，不安装网络依赖、不修改主工作区环境。ruff 0.17.3。

命令中的 `PY` 为 `/Users/zhangshunjun/Wheel 机器人/senior-robot-control/.venv/bin/python`。

```sh
"$PY" -m pytest -q tests/deploy/test_minimal_vehicle_runtime.py -k StartupGate
"$PY" -m pytest -q tests/deploy/test_minimal_vehicle_runtime.py
PYTHONPATH=/tmp/vehicle-ready-deps "$PY" -m pytest -q minimal_vehicle/tests/test_{agent,nav2,mapping}.py tests/deploy/test_minimal_vehicle_runtime.py
"$PY" -m ruff check deploy/vehicle-supervise.py minimal_vehicle/{agent,mapping,nav2,ros_io,startup,startup_ros}.py tests/deploy/test_minimal_vehicle_runtime.py
git diff --check
```

初轮新增场景得到 2 失败、1 通过：旧监督器缺 stage_ready 和 lidar_command；输入 gate 的新模块当时已加入，未取得该模块的旧版失败证据。原有部署 15 项在允许 ps 的沙箱外执行全部通过。新增缺原始圈停止和预检通知回归后，合并回归为 55 通过、17 跳过；静态检查通过。沙箱内运行曾因 ps 和本地测试 socket 权限失败，扩大权限后通过；测试仅运行隔离进程替身及短期本地 WebSocket。

## 限制

没有 ROS/Humble、实际雷达二进制、串口、动态库解析或车端 CPU/RSS/时序测量证据。安装版 Nav2 和原生恢复测试按既有条件跳过，离线假输入不证明实车数据和性能验收。就绪来源依赖既有进程组所有权、替换前退出证明、当前 run 回执、动态采集时间及原始圈 source 对应关系；不提供对同 ROS domain 外部发布者的 DDS 身份认证。预检释放的 C 状态机时点仍由 C 集成调用，A 只保留接口与当前流程可用性。

## 返修：一次性探测与静态链（当前未提交改动）

每类输入首次通过后立即 destroy_subscription，原始圈、补偿圈和高频 TF 不再持续参与 Agent 的 spin_once 调度。七类探测均完成后关闭探测器并清空静态链；提前关闭和重复 close 均幂等，退订前已排队的迟到回调不会改变门控或再次销毁句柄。Agent 的原有业务订阅和 ROS 上下文保留。

安装变换按有效静态边累积完整链，支持中间帧、反向查询、跨消息到达及零时间戳；无效四元数不构成边，环路不放行。实际 frame 核对依据为 driver/chassis/turn_on_wheeltec_robot/launch/robot_mode_description.launch.py、driver/lidar/lslidar_driver/config/lslidar_x10.yaml 和 minimal_vehicle/native/humble/vehicle_telemetry_node.cpp。所选驱动参数文件经 SENIOR_STARTUP_LIDAR_PARAMETERS 传给 Agent，避免探测帧和实际 YAML 不一致。

核对 BeamTiming::reset 确认串口重连保持 source、packet 和 circle 计数，只有同步状态和未完成圈清空；进程新建会产生新 source。探测器在首个有效原始圈后退订原始流，补偿探测直接验证消息携带的 raw 圈，不依赖首圈 source 锁。合法的新 source 能完成尚未就绪的补偿门控，旧时间戳、错误帧、非有限采集字段或无有效补偿几何不会放行。字段检查是一次性输入可用性判断，不替代原生解析、去重和匹配资格。

ready.json 从探测构造时即原子写入 missing 输入列表，拒绝数据时记录 rejected 原因，并包含预期 body/odom/lidar 帧，缺输入无需等到第一条成功数据才有诊断。

返修新增适配器测试首轮 4 失败，复现未退订、重复 close、多跳 TF 和 source 锁问题；修复后 StartupObserver 与 StartupGate 定向 10 项通过。覆盖全部就绪自动释放、迟到回调、零戳完整链、无效边、错误/过期输入后恢复、新 source 补偿及实际 YAML 帧选择，沿用前述命令与本地离线测试环境。最终合并回归为 **61 通过、17 跳过（32.33 秒）**，含原有进程组退出、旧回执、取消、Agent 与 Mapping 回归；ruff check、format --check 和 git diff --check 通过，未增加新服务或车端操作。
