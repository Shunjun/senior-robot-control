# Hardware Reconnect Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement task-by-task. 用户已指定直接实施并要求负责人一次实际diff复核，不再增加方案/执行方式确认或重复审核。

**Goal:** 故障模块最多三次独立重连、耗尽停止且可从日志页重启，控制页仅跳日志，相机默认手动开启。

**Architecture:** service统一有限预算和幂等状态，原资源owner执行确定清理/重建。固定DTO管理链独立于运动数据；UI使用当前连接scope和明确健康事实。两项类型治理任务在各自分支并行，本修复不覆盖它们。

**Tech Stack:** Python/asyncio/Pydantic、ROS2 Humble现有native bridge、React/TypeScript、现有WebSocket/IPC与pytest/Vitest。

**Spec:** `docs/superpowers/specs/2026-12-01-hardware-reconnect-design.md`

## Global Constraints

- 额外重试3次，间隔2秒，稳定5秒才清预算；首次免费仅真正首次，人工重启最多3次实际重试。
- 原100ms、8192字节、身份/时效/源/CAS/急停保护不变；不重放旧动作或外部地图变更。
- 管理服务继续；不改厂商、内核、USB电源或udev。实际设备未重新枚举只能有界等待并清楚报错。
- 布局沿原位置；默认视频off，真实scope换代作废开启意图；兼容代码标`//Compatible`。
- 功能主分支fix/hardware-reconnect，所有子任务正常merge回它，不cherry-pick、不推main、不擅自部署车端。

## Review Focus

- 外层重建或换租约不能刷新已耗尽的子模块预算：任务1、2。
- 新PID/heartbeat/旧样本不能伪装数据恢复；旧线程/旧boot不能回流：任务2。
- 地图选择/Home变更和迟到stop必须取消旧恢复，不能吞永久拒绝：任务2。
- 管理请求撤权、旧scope及重复id不能重启foreign/new owner：任务1、3。
- 所有模块多字节错误仍在IPC容量内，旧网页重连不自动开相机：任务1、3。

## File Structure / 预算

产品29：
`vehicle_core/owned_processes.py`（新）、`vehicle_core/module_recovery.py`（新）、`vehicle_core/launch_recovery.py`、`vehicle_core/lifecycle_events.py`；
`ros2/src/senior_robot/senior_robot/vendor_launch.py`、`ros2/src/senior_robot/launch/safety_motion.launch.py`；
`ros2/src/senior_sensor_ingress/senior_sensor_ingress/native_receipt.py`、`ros2/src/senior_motion_control/senior_motion_control/control_inputs.py`；
`ros2/src/senior_mapping/senior_mapping/runtime.py`、`native_session.py`、`ros_runtime.py`；
`senior_control/src/vehicle_manager/service.py`、`media/camera_demand.py`、`agent/mapping_catalog.py`、`agent/main.py`、`agent/composition.py`、`agent/logs_wire.py`；
`contracts/src/senior_contracts/wire.py`、`cloud/src/cloud/relay.py`；
`web/src/api/protocol.ts`、`vehicleState.ts`、`client.ts`；
`web/src/features/devices/controlStatus.ts`、`ControlStatusRegion.tsx`、`ControlSurface.tsx`、`RobotPanel.tsx`、`VehicleTools.tsx`；
`web/src/features/logs/VehicleLogs.tsx`、`web/src/features/video/VideoPanel.tsx`。

测试12：`tests/unit/test_hardware_reconnect_ownership.py`（新）、`tests/unit/test_native_receipt_forwarding.py`、`tests/integration/test_runtime_fault_isolation.py`、`senior_control/tests/test_camera_demand.py`、`senior_control/tests/test_mapping_production.py`、`tests/ros/test_launch_recovery_live.py`、`tests/unit/test_protocol.py`、`cloud/tests/test_cloud.py`、`web/src/api/client.test.ts`、`web/src/features/devices/controlStatus.test.tsx`、`web/src/features/logs/logs.test.tsx`、`web/src/features/video/video.test.tsx`。

文档3：本spec、本plan、`docs/operations/hardware-reconnect.md`（最终实际行为表）。配置/工具0。允许最多2个必要装配/职责拆分文件预留，在实际新增前点明路径及原因，总数不得静默超46。

## Task 1: 固定管理契约、唯一预算与owned清理

**Files:** core四文件、wire.py、service.py及必要装配；对应ownership/protocol/runtime fault测试。

**Interfaces:**
- 产生`RecoveryModuleId/RecoveryPhase/ModuleRecoveryState/ModuleRecoverySnapshot/ModuleRestartBody/ModuleRestartReceipt/ModuleRestartResult`于canonical wire。
- 公共kind `module.status/module.restart/module.restart.status`；管理port `status()->snapshot`、`restart(body)->receipt`、`result(restart_id)->result`，均async且具体类型。
- core `RecoveryLedger`独占预算、revision、latch和回执；`RecoveryProviderClient`以私有service.sock做固定目标登记/attempt/health，不接受用户shell/PID。owned资源注册绑定run/PID/birth。

- [ ] 先核定当前生产node/子进程到固定模块id的实际映射，尤其CommandNode与ControlInputs子进程不得误共享预算；冻结DTO和管理port后报告可供UI消费的接口与实际源路径/版本。
- [ ] 实现单owner预算、2秒退避、3次上限、稳定5秒清零、持久latch及idempotent restart/result；旧run/revision/provider拒绝，payload有界。
- [ ] 补owned组注册、确定清理和稳定设备租约，确认退出前不开新owner；foreign/未知cleanup明确阻塞。
- [ ] 实现service.sock窄管理和provider分支，管理仍在线；不要新造全模块框架或全局宽catch。
- [ ] 验证候选：旧独立session拒绝退出时不spawn；首次+3失败耗尽且外层重建不重置；短时/旧样本不清预算、5秒合法样本才清；重复restart原id不再reset；坏provider/stale拒绝；最坏DTO私有编码≤8192。

## Task 2: 原owner接入及地图恢复

**Files:** vendor/safety launch、native_receipt、control_inputs、camera_demand、mapping三个owner及mapping_catalog、service。

**Consumes:** 任务1固定账本/许可及owned清理。**Produces:** 各模块有实际健康、耗尽停止和目标重启动作；不是只给UI模拟状态。

- [ ] 叶节点/组/相机只有一个重试预算；底盘和雷达deleted及暂态打开错误可恢复，永久错误保留。相机30秒无新帧也会失败耗尽；无视频需求时idle不启动、不消费预算。
- [ ] native单次attempt清理与终态close分离，撤销原证据、join旧线程/child、用新receiver boot接相同订阅；ControlInputs整体子进程退出也能有界恢复，不留下永久死slot。
- [ ] 为saved地图失败恢复新增内部flight，不重放外部map.activate/create；依赖等待不耗attempt，预约后失败计数，坏session完整close，stop绑定boot，选择变化取消旧flight。
- [ ] 维持普通切图flush失败拒绝、canonical Home及旧source/clock/epoch保护；无checkpoint新建失败明确不可自动重放边界。
- [ ] 定向回归：native exit10先撤销再新boot；motion/adapter子组失败管理不退且无双owner；saved启动restore暂态失败后同选择恢复；选择换代拒绝旧flight；camera耗尽实际树停止且压缩不重启健康capture。复用既有急停/旧动作/source/CAS及Home保护。
- [ ] 对实际改动跑一次相关pytest/Ruff/diff检查，失败可修因后必要补跑；Linux/ROS未跑单列，不用mock绿替代实车保证。

## Task 3: 管理链与日志页、手动开启视频

**Files:** Agent main/composition/logs_wire、cloud relay及上述十个网页文件；五个网页/协议/云测试文件。

**Consumes:** 任务1冻结DTO、status/restart/result语义。**Produces:** 故障运动缺失时仍可管理的`ModuleRecoveryPort`，真实scope绑定的视频开启。

- [ ] 先在原ControlStatusRegion/VehicleLogs/VideoPanel位置做显示数据交互预览，展示retry2/3、耗尽、accepted/等待与恢复或再次耗尽；自行检查桌面/窄屏点击与禁用，用户已授权直接继续正式实现，不另卡预览批准。
- [ ] Agent投影独立module状态和capability，转发service管理；云逐次复查授权、controller_generation、pending相关和容量，不能借日志socket执行命令。
- [ ] client实现具体typed port与解码，accepted仅登记、超时查询原id；不依赖motion available，旧scope结果隔离。
- [ ] 控制页模块错误只跳目标日志；日志页明确状态、原因、次数、最后时间、按钮及结果查询，保留日志分页/跟随/下载/gap。
- [ ] 视频初始off，无点击不offer；手动打开后才租相机，关闭释放；换车/agent epoch/service run换代立即失效旧开启意图。耗尽时跳日志，不从视频按钮洗预算。不按sequence推epoch。
- [ ] 删除临时预览数据/入口，保留具名props和局部样式。
- [ ] 回归：认证/撤权与旧回执；missing motion仍能查看/重启；控制提示只跳；日志accepted后真实恢复、再次耗尽两条场景；换车旧日志/回执隔离；默认不自动视频、明确点击开启、旧网页重连回off；原日志功能保留。
- [ ] 执行受影响Vitest、typecheck/build及Python真实DTO消费关联，代码未变不重复同样检查。

## Task 4: 整合、实际diff复核与交付

任务1/2顺序依赖。任务3可在契约冻结后独立子worktree并行，必须从功能主分支分叉、正常merge回来；资源不足则顺序执行，不重复创建owner。类型治理两worker不参与此实现。

- [ ] 负责人亲自复核实际diff：职责/复杂分支、唯一预算、源/权限/取消、清理证明、相机默认off、测试实际触发路径。
- [ ] 只为整合变化或证据缺口补必要检查。完整source/运行资格、Linux/Humble、实车未验如实列；不自动部署车端。
- [ ] 根据最终实现写operations故障表：事件/错误、真实影响模块、实际次数/计数点、停止/清理条件、控制提示与日志、重启效果、验证证据及未覆盖边界。
- [ ] 提交并推送功能分支、创建PR（必要时Draft明确Linux/实车限制），不自动合并main；独立typing功能后续正常merge，不能覆盖其成果。
