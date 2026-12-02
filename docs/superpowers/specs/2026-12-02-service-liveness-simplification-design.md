# 服务存活监督与重复准入清理设计

日期：2026-12-02。用户已批准本轮简化；后端已按实施计划接线，ROS SDK 和实车验收仍未完成。核查基线：`fix/motion-intentional-exit`，`15aa6dbbe75360606a3dc916999a487473924043`。

本文与[车端运动设计](2026-11-12-vehicle-motion-redesign.md)共同使用，用户本轮要求覆盖冲突的旧健康、恢复及快照资格要求，包括[硬件恢复设计](2026-12-01-hardware-reconnect-design.md)中的合格样本稳定期和断流窗口。独立暂停的 Nav2 CurrentScanLayer 崩溃修复不在本轮。

## 统一语义

- 服务存活和算法数据有效性分开。健康报告带报告生成时间；接收端校验当前实例及新水印，再记录本机收到新进展的时间。不上溯原样本年龄过滤健康报告，不新增健康 `valid_until` 或另一套报告 TTL。
- 持续数据按原频率兼作心跳，不增加独立心跳。重复发送缓存、重编号旧数据、另一传感器的新帧、仅 reader 线程有包，均不能证明目标工作循环推进。原始采集/接收时间和数据有效截止不能被健康报告改写。
- 没有持续上报的模块，从实际工作循环目标 **5 Hz** 上报服务状态，覆盖 idle/waiting；禁止独立线程为卡死的工作循环续命。相机无需求时保持未启动，不为心跳启动相机。
- 同一实例 **1 秒无新上报仅触发主动核对**。已确认退出/EOF 立即交原 owner 恢复，不再等一秒。仍在线且实际工作循环有响应则继续；无响应才进入原 owner 清理、资源退出证明、有限重试路径。单目标仅一个在途核对/恢复，不因多个依赖同时缺报而并行 spawn。
- 核对复用现有 IPC 的有界请求/响应接缝，必须得到目标实际工作循环的响应；service 对旧 `poll` 自答、PID 存在或 wrapper 定时响应不能冒充目标响应。不再叠加多轮探测、额外失败计数或新的超时状态机。
- 正常 SDK starting 尚无首包不按一秒直接 kill。保留原 owner 的真实配置、握手、启动完成/失败、取消边界；启动核对不能替尚未可响应的 SDK 宣称正常，也不能并行创建替代者。不凭本设计新增另一套启动宽限值。
- 恢复预算的 **5 秒稳定期改按当前服务持续在线**，不按合格样本连续推进。疑似失联待核对时不得靠时间流逝重置预算；在线响应确认后按同一实例记账。耗尽锁定、坏账本、清理未证明及人工重启授权边界不变。

## 已批准的 12 项清理

位置为冻结基线的函数/行，实施后行号会变化；同一条规则的整条调用链一起退休，不留恒真 RPC 或双轨状态。

| 项 | 删除或替换的生产链 | 仍保留的边界 |
|---|---|---|
| 1. 健康六处 100 ms | `control_inputs.py:194,205`；`native_receipt.py:479`；`camera_demand.py:121,379`；`module_recovery.py:380`。删除健康发送/接收的原样本年龄过滤、scan/wheel 二选一与偶数序号节流 | 报告生成时间、当前实例、新水印；算法数据时刻不变 |
| 2. 健康 250 ms 连续间隔 | `RecoveryLedger.healthy` 的 `_health` 样本连续窗口及重置分支 | 单一在线记账，拒绝重复/旧序/非法或未来报告 |
| 3. healthy 250 ms 降级 | `data_deadline_exceeded:620–632` 的 waiting/failure_id/写盘分支 | 一秒后主动核对，真实故障由原 owner 处理 |
| 4. 建图 250 ms 依赖资格 | `mapping_dependencies_ready` → `ProviderAction.dependencies` / `ProviderReply.dependencies_ready` → service 分派 → `MappingRuntime.execute/_restore_once`，连同 `_dependency_check_at` 完整删除 | 真正 session/child readiness、地图选择代次、checkpoint/CAS、清理证明 |
| 5. 压缩 250 ms 依赖资格 | `CameraDemand.run` 的 `dependency_lost` 和捕获鲜帧准入 | 真实捕获实例/启动顺序、各压缩支路身份、无需求释放 |
| 6. 五秒样本稳定 | `RecoveryLedger.healthy` 旧连续样本五秒窗口 | 替换为五秒服务在线预算期；最多额外三次重试 |
| 7. 三十秒合格数据重启 | ledger `_last_data` / `data_deadline_exceeded`、launch `next_data_poll`、camera `frame_timeout/no_frames` | 统一新上报监督和核对；缺算法输入不等于进程故障 |
| 8. 五秒 snapshot/native 断流自判坏 | `ControlInputs._run:151–153`、`NativeReceiptGroup._read:266–267` | 新 slot version、实际 native loop 状态、EOF/进程退出；真实启动与传输边界分别处理 |
| 9. planner 1.5 秒缓存资格 | `navigation_adapter.create_planner_readiness:521–560` 及其 0.2 秒 timer、0.6 秒请求缓存超时和调用/专用 import | 真实 Nav2 生命周期、controller availability、role/run 身份许可 |
| 10. manager 500 ms 任务准入 | `ipc_state` 年龄门及专用 `RuntimeState/ExecutionContext.valid_until` 传递、executor `fresh` 条件 | IPC/schema/身份、任务版本/并发、实际地图定位资格 |
| 11. settings evidence 时间门 | `settings_wire` 时间准入；`runtime_state` 成对 evidence 时间字段/validator；`report_projection` 的 None producer 与 fixture/tool 死字段 | 静止、任务/手动互斥、配置版本和串行 guard |
| 12. web 五秒快照禁操作 | `api/client.ts` 普通请求 stale gate 与 TaskList/MapManager/RobotPanel 的旧快照交互门 | 显示陈旧标记、真实连接/认证/控制 scope、命令有效期；陈旧地图/scan 不变成有效算法证据 |

## 按实际模块接线

完整路径与阶段分工见[实施计划](../plans/2026-12-02-service-liveness-simplification.md)。以下频率为代码/配置事实，不代表本轮动态测量。

| 目标 | 已有进展来源与实际接收点 | 本轮接线约束 |
|---|---|---|
| sensor_receiver | SafetyGate 接收角色每 0.05 秒发布 ControlSnapshot；`ControlInputs.update:179–183` 取到新 version | 直接复用，空输入也应发布；`child.is_alive` 每 0.05 秒检查保留 |
| motion_stack | 正常控制 tick 当前配置 20 Hz；CommandNode 接受新 MotionRuntime sequence | RuntimeReports 每 0.05 秒重发同缓存不续命；零输出仍可反映真实 tick |
| motion_receiver | native child 同 loop 每 20 ms 状态；Python `_drain` 实际消费 | child 状态和 parent 消费分别证明各自进展；不能用后台 reader 代替 parent callback |
| chassis_driver / lidar_driver | 对应实际 writer 的新原始包/capture，算法滤除前记水印 | 厂商真实 idle 频率未由本仓库证实；先核对发布契约，缺报先核对，不用雷达证明底盘存活 |
| adapter | ROS/asyncio 主循环，没有持续状态上报 | 同实际 loop 5 Hz，idle 也报；4 ms callback 批次限制不能抢占单个阻塞 callback |
| mapping_runtime | ingest 工作时间加 0.05 秒等待，不保证 20 Hz；无选择时合法 idle | owner loop 5 Hz 状态；native 图处理须真实响应，不能拿 ingress 的 QualifiedScan 或无变化 commit 当全部存活证据 |
| camera_capture | 配置 30 fps；RosCameraSource 新帧被消费后上报 | 复用帧；补当前实例绑定。SDK 初始化无首帧不直接判死 |
| camera_jpeg / camera_depth_compressed | 限速上限 15 fps；CompressionHealthObserver 实际新 stamp/sequence | 各支路独立新帧；缓存 take 重报不续命；避免串行管理 RPC 阻塞帧进展交付 |

## 必须保留与实施风险

- 保留 PID/birth/group、run/epoch/claim、owner/资源证明、单 flight、先清理后重建、有限三次、持久预算及取消/迟到许可隔离。退出恢复不重放手动或导航指令，不清急停，不任意清账本。
- 算法原始测量有效时间、感知缺失发零、命令及最终输出期限保持不变，含手动 300 ms、管理请求 5 秒、native 100 ms 写入 deadline、最终输出本地 250 ms 租期。不能按关键词批删。
- 已接受非手动任务断网继续；云/网页 snapshot 当前可低于 1 Hz，不能拿网络快照作为本机进程一秒心跳，也不新增 RTT 资格。
- mapping 几何/SLAM SDK、ROS 单 callback、`/proc` 枚举、账本 fsync 均无已证小于一秒的 wall-time 上界；本轮未实测其延迟，不宣称它们是现场根因。核对必须不阻塞监督收包。若需拆长同步任务，应限定具体工作边界，先由负责人审查，不能另加保活线程掩盖卡死。
- 外部 SDK/driver 尚无可信同 loop 响应时，应明确报告证据不足，不能将 wrapper 活着标为被监督 SDK 正常。接通有界核对能力是实施门槛，不以直接超时重启代替。
- 若管理 Agent 整个 asyncio 循环被同步调用卡住，建图核对仍可在服务进程超时，但 Agent 无法消费结果或完成会话清理。该情况没有自恢复保证，也不授权因此终止 Agent。

## 验收与范围

先迁移已有混合测试中的退休断言，保留身份、预算、清理、算法和命令有效期负例；再覆盖统一新上报/核对行为。预计产品 27–31、测试及数据 11–15、工具文档 4–6、配置构建 0–2，合计 42–54 个文件（去重候选，非实施统计），不承诺代码或测试净减。

负责人逐阶段亲审后再派实施；完整实车启动无错、正常运动及建图验收前，不声明交付完成或提 PR。本次文档不代表任何运行检查已通过。
