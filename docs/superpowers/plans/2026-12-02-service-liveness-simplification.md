# Service Liveness Simplification Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking. 2026-12-02 负责人已派发后端 Task 1、2；网页与实车验收仍另派。

**Goal:** 按用户批准的 12 项移除重复时效准入，以真实新上报和一秒后主动核对监督服务，保留算法、命令、身份和有限恢复保护。

**Architecture:** 复用现有 provider/service/原资源 owner，统一记录当前实例新进展；持续数据兼作心跳，无持续数据的实际 loop 5 Hz 报状态。一秒无新进展仅触发一次有界核对，确认无响应后才由原 owner 清理并按原预算恢复；不构建通用 supervisor 或第二套状态机。

**Tech Stack:** Python/asyncio、ROS 2 Python/C++、现有 framed IPC、React/TypeScript 与现有测试框架；不新增依赖。

**Spec:** [2026-12-02-service-liveness-simplification-design.md](../specs/2026-12-02-service-liveness-simplification-design.md)

## Global Constraints

- 同一 checkout/分支，核查基线 `15aa6dbbe75360606a3dc916999a487473924043`；不新建分支/worktree，不混 Nav2 图层修复。
- 持续上报复用原频率/新水印；无持续上报从实际 loop 5 Hz；一秒无新上报只触发主动核对，进程退出立即交原 owner。
- 正常 SDK starting 不因第一秒无首包直接 kill；复用真实启动边界，不新增多套阈值。IPC 核对沿现有有界响应，不新增多轮超时状态机。
- 五秒预算稳定期按服务持续在线；PID/birth/group/run/epoch/claim、资源证明、单 flight、最多额外三次及持久预算不变。
- 原始算法时间、手动 300 ms、管理请求 5 秒及最终输出期限不变；不新增健康截止字段/报告 TTL，不用原样本年龄筛健康报告。
- 当前授权实施后端 Task 1、2 和相关定向 Python 回归/类型检查；不操作网页、实车、SSH、服务、提交或推送。锁定依赖仅装入独立验证环境。

## 后端实施接口记录

- `ServiceProgress(reported_at: float, received_at: float, sequence: int, online_since: float)`：ledger 内唯一当前实例进展记录；由已验证 owner 的实际新报告更新。实例变更/真实失败/退休清除，重复或非法报告不刷新。
- `RecoveryLedger.healthy(module: RecoveryModuleId, owner: str, *, now: float, reported_at: float, sequence: int) -> bool`：`now` 为接收端 steady，`reported_at` 为报告生成 steady；返回预算稳定是否已确认，不代表算法数据有效。
- `RecoveryLedger.probe_required(module: RecoveryModuleId, owner: str, *, now: float) -> bool`：当前实例已有进展后，一秒无新进展返回 true；不自行失败、清理或扣预算。starting 尚无报告不据此杀进程。
- `ProviderRequest.reported_at: float` 替换 `sampled_at` 的健康用途；身份/sequence 不变，无新截止字段。删除 dependencies RPC 与 data_deadline_exceeded reply。有效的 probe 响应仍须来自目标实际 loop，作为该实例新报告进入同一 healthy 入口。
- 后端接线更新：ControlInputs 使用当前子进程独占的共享请求/应答槽，native receipt 使用既有私有 socketpair 的有界 token 帧，均由实际 executor 回答。建图在现有 provider IPC 内长轮询领取 token，仅 MappingCatalog ingestion 循环在新进展报告中回答。当前 owner 的新报告可以结束探测，重复或旧 epoch 不行。建图超时由仍可调度的 Agent 清理该会话，不据此终止 Agent。
- Adapter 以实际 ROS/asyncio 循环报告；运动栈使用 SafetyGate 同一个单线程 executor 上的只读核对。外部底盘、雷达、相机及压缩支路通过已注册 Adapter 请求目标节点的现有参数服务。目标不存在、重名或 carrier 身份不明是不可确认，不是故障许可。厂商固件发布节奏和参数回调与采集线程的关系仍需实车验证。

## Review Focus

1. 同 sequence 的 RuntimeReports 重发、压缩缓存、旧 run/epoch 不续命；归任务 1。
2. SDK starting、mapping idle/等待输入、相机无需求不得被当一秒故障；归任务 1。
3. probe 响应来自目标真实 loop，不能由后台 reader/wrapper 代答；长同步调用和串行 camera RPC 不掩盖卡死；归任务 1。
4. 超时与取消/切图/旧 PID 重用竞态仍只有一个 owner，清理未证明不重建且不洗预算；归任务 1、2。
5. 旧网页快照且连接正常仍能发普通请求，实际断线不可伪装已接受；算法数据过期仍阻止相应输出；归任务 2、3。

## 文件地图与依赖

为避免重复长路径，以下前缀均指仓库内目录：

| 前缀 | 完整目录 |
|---|---|
| C | `ros2/src/senior_motion_control/senior_motion_control/` |
| S | `ros2/src/senior_sensor_ingress/senior_sensor_ingress/` |
| M | `ros2/src/senior_mapping/senior_mapping/` |
| A | `senior_control/src/vehicle_manager/agent/` |
| D | `senior_control/src/vehicle_manager/media/` |
| T | `senior_control/src/vehicle_manager/tasks/` |

| 阶段 | 产品候选文件（同路径只计一次） | 依赖/交付 |
|---|---|---|
| 1 统一报告/核对 | `vehicle_core/{module_recovery,recovery_transport,launch_recovery}.py`；`senior_control/src/vehicle_manager/service.py`；C `control_inputs.py,safety_node.py`；S `native_receipt.py,ros_video.py`；`ros2/src/senior_motion_estimation/senior_motion_estimation/motion_observation_adapter.py`；`ros2/src/senior_robot/senior_robot/agent_adapter.py`；A `mapping_catalog.py,logs_wire.py`；M `runtime.py`；D `camera_demand.py`（14 个） | 唯一进展/核对/原 owner 恢复路径；真实实例与 idle 接线 |
| 2 后端准入清理 | 上行共享文件，另加 `ros2/src/senior_navigation/senior_navigation/navigation_adapter.py`；A `ipc_state.py,local_state.py,settings_wire.py`；T `models.py,executor.py`；`vehicle_core/runtime_state.py`；C `report_projection.py`；M `native_session.py`（另 9 个） | 依赖阶段 1 接管监督，删除全部退休 RPC/状态/字段 |
| 3 网页清理 | `web/src/api/client.ts`；`web/src/features/tasks/TaskList.tsx`；`web/src/features/mapping/MapManager.tsx`；`web/src/features/devices/RobotPanel.tsx`（另 4 个） | 可与阶段 1 并行准备；集成依赖阶段 2 的状态语义 |
| 4 集成实车验收 | 已有测试/fixture、`tools/verify_batch_one_install.py`、当前操作/验收文档 | 依赖阶段 1–3 亲审；运行须负责人另行授权 |

27 个明确产品候选；如真实 loop 核对需拆 SLAM/同步任务，可能另增 2–4 个，先报告具体路径/理由再扩范围。测试及数据预计 11–15、工具文档 4–6（含本次两文档）、配置构建 0–2，总计 42–54；无明确整文件删除候选，不为减量删除有效场景。

### Task 1: 后端统一上报、主动核对与恢复记账

**Files:** 文件地图阶段 1；测试首选下表 ownership/control/camera 及现有 `ros2/tests/test_launch_recovery.py`。

**Interfaces:** 保留 `RecoveryLedger.healthy(module, owner, *, now, sampled_at, sequence)` / `observed` 所在单一接收入口，但将原样本时间语义整体迁成具名报告生成时间，producer/client/service 同步迁移，不并存两套时间接口。沿 `ProviderRequest` 的 run/epoch/claim/sequence 和原 owner 注册资源接通核对；不得把现有 `poll` 的 service 自答当成目标工作 loop 响应。阶段 2 只消费统一监督结果，不再读样本年龄。

- [ ] 在已有测试加入候选行为：当前实例新上报维持在线，但原算法数据仍会过期；重复/旧实例/未来非法报告不推进 last-received；五秒稳定按在线记账而非样本窗口。
- [ ] 在已有 owner 测试加入一秒后有响应不重启、无响应仅一次清理/重启、进程退出不等一秒、旧 PID/birth/run 与清理未证明禁止替换；保留三次与持久预算断言。
- [ ] 接通目标实际 loop 的有界核对响应；复用现 IPC/单 pending 接缝，收包不可同步等待 probe。明确 starting/running/idle/等待上游的真实状态；不能靠 wrapper 自答替被监督进程证明存活。
- [ ] 按设计模块表迁移进展点：新 snapshot version、新 runtime sequence、native 同 loop 状态与 parent 消费、各 driver 原始新包、各 camera 支路新帧。取消 sender 六处 100 ms 健康过滤，不修改原数据时间或业务准入。
- [ ] adapter/mapping 无持续报告时由实际 loop 5 Hz 状态覆盖 idle。核实外部 driver 的正常 idle 发布契约；相机无需求不启动。对真实 loop 无可用响应的目标先呈报接线缺口，不以独立心跳线程补洞。
- [ ] 收敛 ledger 为一份当前实例进展/在线记账，删旧 `_health` 连续样本、250 ms 降级、30 秒合格数据重启；五秒仅决定合法恢复预算稳定。移除 ControlInputs/native 五秒运行断流自判坏，保留退出/EOF、真实启动失败及传输期限。
- [ ] 迁移 camera 串行 report 链，避免管理 RPC 挡住新帧进展；保留真实捕获/压缩实例绑定，重复缓存不续命。长同步 callback/SDK 不具一秒上界的路径逐项亲审，不靠新超时层遮盖。
- [ ] 后续获派实施时运行上述现有定向 Python 测试；核对 identity/cleanup/预算负例继续通过，再交负责人审查真实 diff。此计划编写阶段不运行。

### Task 2: 后端准入与死链清理

**Files:** 文件地图阶段 2，加阶段 1 中 ledger/transport/service、M `runtime.py`、D `camera_demand.py`。

**Interfaces:** 使用任务 1 接收端记录的当前实例进展与原 owner 恢复；删除 `mapping_dependencies_ready`、`dependencies` action/reply/caller 整链及旧 `data_deadline_exceeded` 协议用途；实际地图 readiness/选择身份不走替代恒真门。

- [ ] 逐场景迁移下表 mapping/settings/runtime/native 断言，先区分退休字段/年龄门与保留的静止、任务、地图和原始时间条件。
- [ ] 删除 mapping dependencies RPC 及 `_dependency_check_at`，删除只服务健康的 `NativeSession.recovery_sample` tuple/interface/caller；保留 accept_scan/evidence.consume 真实算法与 session/selection/cleanup 屏障。
- [ ] 删除 camera 250 ms dependency_lost/鲜帧启动资格和 no_frames30 秒计时器/注入参数；保留需求、真实组件顺序、退出、清理和预算，交任务 1 的统一监督。
- [ ] 整体删除 `create_planner_readiness` 的 GetState 缓存/timer/调用/import，保留 DedicatedController 真实生命周期、availability 和 role/run 许可。
- [ ] 删除 `ipc_state` 500 ms gate、local_state/ExecutionContext 专用 `valid_until` 与 executor `fresh` 分支；保留实际地图、定位 generation、任务身份与并发资格。
- [ ] 删除 settings evidence 时间 gate、runtime 成对死字段/validator、projection None producer、共享 fixture 与安装验证脚本假字段；保留 stationary、任务/手动互斥、配置版本/串行 guard。
- [ ] 后续定向验证映射、settings、任务和报告生产测试；确认算法测量/最终输出/手动/管理命令有效期保护未改变。搜索被删符号的剩余生产引用，不能以恒真 stub 掩盖残留；交负责人审查。

### Task 3: 网页操作与显示陈旧解耦

**Files:** 文件地图阶段 3；`web/src/features/devices/devices.test.tsx`，涉及的现有 tasks/mapping 测试。

**Interfaces:** 普通请求依据真实 socket/认证/当前控制 scope 与原请求有效期；snapshot.stale 继续用于显示，不能反向新增服务存活资格。

- [ ] 迁移下表两条 stale ordinary-request 否定断言，增加“旧快照、连接活着，普通请求可发送”的候选；拆分同时设置 connected=false/stale=true 的混合 fixture。
- [ ] 删除 client/TaskList/MapManager/RobotPanel 的旧快照操作禁用/停止视频耦合；保留真实断线拦截、urgent stop、认证/epoch 和缓存陈旧标记，地图源资格仍由真实数据决定。
- [ ] 后续运行已有相关网页定向测试；确认断线不伪装任务已接受、重连不重放命令。亲审接口与组件 diff，不扩大到 UI 重构。

## 已有 14 函数 / 20 参数场景迁移清单

行号均按基线；参数计数不是拟删除测试数。只退休旧断言，其余迁移或保留，不整文件删除。

| 现有函数/it 与位置 | 场景数 | 退休断言 → 必须保留/迁移 |
|---|---:|---|
| `tests/unit/test_hardware_reconnect_ownership.py:33` `test_five_seconds_of_advancing_fresh_data_not_pid_clears_budget` | 1 | 合格 sample 五秒窗口 → 当前服务在线五秒预算期，有限预算 |
| 同文件 `:60` `test_expired_duplicate_keeps_advancing_health_window` | 1 | 原 sample100 ms 安排/窗口 → 重复不推进、不续命 |
| 同文件 `:86` `test_invalid_new_sample_restarts_full_health_window` | 2 | advancing-stale 重置完整窗口 → 拒绝未来报告/旧序号；不再以原样本年龄重置在线期 |
| `ros2/tests/test_control_process_resources.py:247` `test_reception_health_uses_original_wheel_sample_time` | 1 | 原样本年龄决定健康发送 → 原 wheel 时间/epoch/sequence/root 不因 snapshot 或心跳重盖 |
| `senior_control/tests/test_camera_demand.py:253` `test_live_but_frameless_camera_exhausts_and_really_stops` | 1 | frame_timeout 触发 → 无响应核对后真实停止、初始加三次、无需求不偷启动 |
| 同文件 `:305` `test_compression_waits_for_real_capture_evidence_without_spending_budget` | 1 | 鲜帧年龄准入 → 真实 capture 实例/顺序、需求和正确预算消费 |
| 同文件 `:345` `test_unproven_component_cleanup_keeps_camera_owner_and_siblings_alive` | 1 | frame_timeout 刺激 → 未证明清理不替换、不杀 siblings、不双 owner |
| `ros2/src/senior_mapping/test/test_mapping_runtime.py:105` `test_health_delivery_timeout_keeps_successful_mapping` | 2 | dependencies RPC/原 sample payload fixture → 两种 timeout 不关闭成功会话、选择/单 owner；非 timeout 真实错误仍保留 |
| `tests/integration/test_settings_logs_wire.py:183` `test_real_runtime_gate_rejects_unsafe_write` | 5 | stale evidence 年龄负例退休 → future 按报告语义迁移，released_not_still/prepared/task 三项保护保留 |
| 同文件 `:353` `test_settings_gate_uses_real_framed_ipc_and_durable_task_phase` | 1 | expired sample 单独拒绝 → framed IPC、durable task/concurrency 与移动拒绝 |
| `web/src/features/devices/devices.test.tsx:892` `allows an urgent stop on a stale snapshot while rejecting ordinary commands` | 1 | stale 拒普通命令 → stale 可发普通请求、urgent stop 保留、真实断线拒绝 |
| 同文件 `:910` `still permits urgent stop after the cached snapshot times out` | 1 | 超五秒普通命令 offline → 仅显示陈旧；stop 与实际断线行为保留 |
| `senior_control/tests/test_runtime_reporting.py:152` `test_report_heartbeat_does_not_extend_motion_evidence` | 1 | 死 evidence 字段断言 → 新报告不延长真实 BodyReference/算法数据期限 |
| `ros2/tests/test_native_motion_observation_adapter.py:90` `test_actual_runtime_report_producer_emits_named_runtime_and_diagnostic_values` | 1 | 期待两项 None 死字段 → 其他生产字段/owner/sequence/stationary 不变 |

合计 ownership4 + control1 + camera3 + mapping2 + settings6 + web2 + runtime1 + native1 = **20**。另迁移 `tests/integration/test_manual_wire.py` 共享 fixture、`tests/fixtures/runtime_guard_ready.json` 三份 packet 的成对死字段和安装验证脚本；不新建测试文件。现有身份/预算/清理、进程死亡、有界 mailbox、原样本不续命、导航参考/命令截止和真实断线测试不能为全绿而删除。`test_runtime_guard_ready.py` 已有“旧报告 deadline 不作为 gate”的有效断言继续保留。

### Task 4: 集成审查与实车验收（另获运行授权后）

**Files:** 前三阶段实际 diff、现有运行/验收文档；不改独立暂停的 Nav2 图层代码。

**Interfaces:** 负责人确认统一监督已接管且退休链无生产调用，前端/后端协议一起迁移；实车由获授权执行者操作，本轮不运行任何命令。

- [ ] 汇总实际修改文件/增删行，与 42–54 个候选范围核对；若超出，先说明具体新需求与路径，不悄悄扩大重构。
- [ ] 审阅定向回归证据及完整 diff，确认无第二套健康窗口/依赖 RPC、无后台假心跳、无额外 deadline、无身份/预算/清理保护退化。
- [ ] 实车核验完整启动无错、正常手动运动/松杆/急停恢复、正常建图/导航和闲置状态；检查数据失效仍按原算法处理、网页快照陈旧但连接活着可发普通请求。
- [ ] 对 starting、缺报有响应、无响应清理、退出恢复及同实例水印路径留可核验证据；不把静态审查或仿真当实车完成，不擅自扩大故障注入专项。
- [ ] 如遇独立 Nav2 崩溃等阻塞，记录未验收并交负责人处理，不混修。全部所需实车验收后才由负责人决定提 PR；本计划不授权自动提交/推送。
