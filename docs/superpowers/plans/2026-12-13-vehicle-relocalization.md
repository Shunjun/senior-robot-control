# Vehicle relocalization implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox syntax for tracking.

**Goal** 减少启动峰值，启动、切图和运行中丢失定位后自动找回车辆，无法确认时由用户在图上指定位置和朝向再匹配。

**Architecture** 监督器按数据就绪调度。原生匹配器只读已认证地图，Mapping 管理定位尝试和原子切换，导航只接受当前已确认的位姿。

**Tech Stack** ROS 2 Humble、C++17、Python asyncio、React/TypeScript。

**Spec** [运动设计](../specs/2026-11-12-vehicle-motion-redesign.md) 和 12 月 13 日用户确认的上述行为。主分支 feat/vehicle-relocalization，基于 72a0eefb。A/B 可并行，C 依赖 B，D 的预览可并行，正式接线跟随 C，E 联调。每阶段核对 diff 和测试证据后提交，子分支正常 merge。

## Global Constraints

地图无 TTL。新空图原样建图。保留 Home、地图版本、旧存档认证和回放、手动与导航 250 ms 命令期限、手动接管、急停和断网规则。禁止用时间延迟或进程存在代替就绪。兼容代码标注 //Compatible。禁止虚拟机和未经安排的车端操作。

## Review Focus

- 原始流与补偿流互等会卡死启动。
- 旧进程或旧图的迟到回调不得放行。
- 走廊重复结构不能仅凭最高分定位。
- 旧坐标仍在缓存时失锁必须撤销导航。
- 人工提示不可直接改地图或 Home。

### A 启动与雷达

- [ ] 在 tests/deploy/test_minimal_vehicle_runtime.py 验证首批有效输入按序放行、缺雷达时管理仍响应、直启参数等价。运行 python -m pytest -q tests/deploy/test_minimal_vehicle_runtime.py 记录旧版失败。
- [ ] deploy/vehicle-supervise.py 保留当前 run_id 和进程组退出凭据。底盘先启，Agent 尽早提供管理和观测，minimal_vehicle/ros_io.py 与 agent.py 复用现有 ROS 上下文。只接受本轮来源的真实数据。底盘轮速、IMU 和安装 TF 到齐后启动雷达，原始完整 TimedSweep 后启动融合。缺输入可诊断并允许恢复，等待期间可停止，退出时先停 Agent，底盘最后。
- [ ] 从所选 overlay 直接 exec lslidar_driver_node，保持 /x10、节点名、live-n10plus.yaml、串口覆盖和动态库环境。融合里程计、TF 和补偿圈齐备才开始重型恢复。minimal_vehicle/nav2.py 的预检由 Agent 在首次恢复和匹配释放计算资源后触发，无地图或等待人工不能永久阻塞。Nav2 按任务启动。
- [ ] 重跑部署测试和 python -m pytest -q minimal_vehicle/tests/test_{agent,nav2}.py，验证旧退出及取消保护。

### B 原生搜索

- [ ] minimal_vehicle/native/tests/relocalization_test.cpp 构造远离上次位置且反向、对称走廊、重复扫描后运动补偿确认、人工局部匹配四场景。先验证缺实现失败。
- [ ] 在 minimal_vehicle/native/relocalization.{hpp,cpp} 和 CMakeLists.txt 实现只读匹配。输入带原点和分辨率的固定图、独立补偿命中点及同期 odom、可选局部 seed 和取消信号。输出候选 x/y/yaw、分离度、残差、支持数和确认状态。稳定障碍构建多分辨率上界，分支限界覆盖全图和全朝向，精配分离候选。未知和推断空闲不充当命中。限制工作量并可取消，超预算未排除竞争解不得报成功。
- [ ] 初始采用三圈独立一致证据，按里程计增量对齐，重复帧不累计，冲突重置。以正反样本记录质量阈值依据。C++17 独立编译运行测试并报告耗时、峰值内存。

### C 恢复、失锁与导航

- [ ] minimal_vehicle/tests/test_mapping.py、test_navigation.py、test_observation_journal.py 覆盖重启里程计归零后的合法重锚与复放、切图迟到候选隔离、失锁仍有旧 pose 时立即撤权。
- [ ] mapping.py 和 slam_io.py 分离只读恢复和实时写入。状态 restoring/global_matching/confirming/manual_required/local_matching/ready 按 map_ref、generation、attempt 绑定。旧存档先认证重放。stable_slam.cpp 通过独立重锚记录关联原存档及新证据，计算 map→odom，新锚可恢复且不冒充旧静止见证。确认前禁止新写入及候选 TF，成功后原子启用。
- [ ] navigation.py 和 nav2_map.py 在切图或失锁时先撤权、停旧任务、隔离旧缓存。按持续地图几何不一致或实时证据中断判断失锁。正常跟踪不逐帧做全图搜索。新定位不能复活旧任务。
- [ ] python -m pytest -q minimal_vehicle/tests/test_{mapping,navigation,observation_journal,cell_pipeline,drive}.py 验证旧图、Home、心跳和手动控制回归。

### D 手动辅助

- [ ] web/src/features/devices/ControlSurface.tsx 原位预览自动定位中、失败提示及点选位置拖动朝向，在正式接线前移除预览。用现有 devices.test.tsx 覆盖失败提示到提交后等待确认。
- [ ] 复用 map.calibrate 和现有地图引用。minimal_vehicle/protocol.py、共享快照与网页同步目标地图和尝试状态，拒绝旧图提示。提示仅用于 B 的局部搜索。失败可重选，手动控制、取消和切图仍可响应。
- [ ] 在 web 运行 npm test -- --run devices.test.tsx 和 npm run typecheck，验证同图确认后才显示车辆并开放导航。

### E 验收

- [ ] 对照同一车、同一地图和输入，记录进程树 CPU 峰值、累计 CPU 秒、RSS、管理首响应、首圈、恢复、定位耗时及丢帧，区分启动冷暖和失败样本。分别比较原版、仅直启、仅错峰及合并版。
- [ ] 在隔离 Humble 用生产程序验证旧图重锚与重放、实际参数和退出。记录未验证项，更新 minimal_vehicle/README.md。git diff --check，核对 PR #69 合入情况，禁止回退实车双零修复。

### F 与 G 并行开发，基于包含 c7d8dc46 的 feat/vehicle-relocalization

- [ ] F 在 lslidar_driver 的 scan_builder 和 TimedSweep 共用逐回波车体过滤。通过部署配置和实际静态变换获得车身矩形与安装位置，按采集时刻几何判断。遮挡视为未知，保留外部回波、原始诊断与真实双零推断。覆盖边界、采集坐标、双回波、双零、双路一致、空闲证据、手动测距、就绪、重放及预览。
- [ ] G 在 vehicle_telemetry_node.cpp 旁路积分死区后角速度，独立时间戳，经可选遥测字段、共享契约与生成类型送达 StatusOverlay。首样本为零，拒绝重复积分和跨长间断积分，无地图回退。覆盖启动、迟到定位、间断、心跳、旧协议、无定位、缺值与地图隔离。
- [ ] 合入车端重定位和 F/G 后执行 E，检查全遮挡时的定位状态与就绪回调。云端和网页先支持新协议，再部署车端。
