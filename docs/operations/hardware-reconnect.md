# 模块故障、有限恢复与人工重启

本文对应 `fix/hardware-reconnect` 的实际实现，尚未部署到实车。USB 物理过流原因未被软件修复。

## 恢复规则

- 正常首次启动不计重试；之后最多额外重试 3 次，失败后至少间隔 2 秒。
- 当前 owner 持续提供合法、新鲜且推进的数据满 5 秒，才清除该模块重试预算；进程存在、换 PID、旧样本和心跳都不算恢复。
- 账本持久化未稳定次数及耗尽状态，重建前缀、子组、相机租约或外层服务不会赠送次数。人工重启最多提供 3 次实际尝试，没有额外免费首次。
- 替代进程启动前必须确认旧 owner 和登记资源已退出。清理无法证明时进入 cleanup_blocked，保留旧资源证明，禁止重叠启动；确认旧资源退出后才继续。
- 管理 Agent、云连接与日志通道独立保留。重启不解除急停、不执行 fault.recover、不授予手动权限、不重发旧速度、任务或导航目标。
- 许可已登记但回复丢失时，用同 service run、peer PID/birth、claim、请求序号结算；旧请求不能再次获得启动许可，已花次数不退还。

## 实际事件与影响范围

| 事件或错误 | 影响模块 | 自动处理 | 何时停止及页面行为 |
| --- | --- | --- | --- |
| 底盘驱动退出、串口异常，或 30 秒无推进的合格轮速 | chassis_driver | 清理原驱动树，再按该模块预算启动 | 耗尽只停止该驱动；运动证据失效，控制页提示并跳日志 |
| 雷达驱动退出、N10Plus 持有 deleted 串口，或 30 秒无推进的合格扫描 | lidar_driver | 旧树退出后重新打开设备链接，最多 3 次额外尝试 | 耗尽只停止雷达；依赖扫描的运动/建图资格不再成立 |
| SafetyGate 的输入子进程退出、native 通道终止，或 5 秒无输入快照 | sensor_receiver | 撤销旧扫描，join 旧子进程后以新 slot/boot 重建整体输入进程 | 耗尽保留安全节点和管理通道；不会在内层 native 再叠加预算 |
| CommandNode 的 native 收包子进程退出、坏帧触发终止，或 5 秒通道不推进 | motion_receiver | 撤证据、清 pending、关闭 socket、join reader/child，再建新 boot | 耗尽停止该收包组；旧数据不能恢复运动权限 |
| motion ROS 启动组成员最终退出或启动失败 | motion_stack | 原组资源确定退出后重建组；底盘/雷达/输入子模块预算保持 | 该组预算耗尽则停止运动组，Agent/云/日志继续运行 |
| adapter 进程退出或启动验证失败 | adapter | 确定清理 adapter 及登记的接收/SLAM 资源后重建 | 耗尽停止 adapter；身份等永久失败不自动反复启动 |
| 相机 capture 退出，或实际合法图像 30 秒不推进 | camera_capture | 旧树清理后有限重开；压缩组件等待 capture | 耗尽停止 capture，保持管理循环；无视频需求不会启动 |
| JPEG 或 compressedDepth 进程退出，或合法压缩帧 30 秒不推进 | camera_jpeg / camera_depth_compressed | 仅重建对应组件；capture 无有效数据时先等待，不烧依赖尝试 | 耗尽停止对应压缩组件，其他独立组件继续 |
| 相机组件清理暂不可确认 | 对应 camera 模块 | 保留旧 child/树证明并继续有界清理，必要依赖等待 | 不退出相机管理循环；禁止同组件替代进程，日志显示清理阻塞 |
| 已有完整 checkpoint 的选中地图遇到临时输入/IPC 故障 | mapping_runtime | 等底盘、雷达、运动组、adapter 合格数据及停车条件，再内部恢复相同选择 | 有限尝试耗尽后停止恢复；不重放 map.create/activate/Home 指令 |
| 新建地图没有完整 checkpoint，或地图/身份/CAS 等永久冲突 | mapping_runtime | 不假装能够无损重建；拒绝自动重放或进入永久失败 | 明确错误并保留目录/操作事实；无 checkpoint 不等于可自动恢复 |
| 选图合法换代、显式关闭或取消 | 对应旧恢复 flight | 取消并清理旧 flight，stop 绑定原 SLAM boot | 迟到许可、回复和旧数据不能复活旧会话；过期 CAS 不能取消新 flight |
| 旧进程仍活着、PID 身份变化、资源归属不明 | 对应资源模块/依赖组 | 不猜测杀进程，不启动替代者 | cleanup_blocked；不能用人工重启绕过清理证明 |
| 恢复账本损坏、权限或归属异常 | 所有受管模块 | 保留坏账本，管理仍在线；不初始化免费预算 | 显示 ledger_unavailable，禁止自动/人工绕过 |
| 页面打开、重连、服务 run 改变或旧网页自动 offer | camera 需求 | 默认关闭；受管 Agent 在申请租约前拒绝缺失/旧 run 的 offer | 必须在当前服务范围明确点击开启；关闭或离页释放租约 |
| 急停、障碍物限速、定位/地图资格缺失 | 运动输出/相应功能资格 | 保持既有安全拒绝或零输出规则 | 不代表管理服务退出；模块重启不会绕过这些条件 |
| 控制权撤销或连接代次改变 | 网页管理/视频请求 | 旧请求和迟到结果失效，云端重新核验权限 | 不向旧页面交付新恢复结果，也不自动恢复视频意图 |

原有单帧过期、TF 有界等待和证据拒绝规则保持原实现；不是每个扫描拒绝都计作模块进程故障。表中时间是故障检测/预算清除条件，不是新的运动许可门槛。

## 日志页操作

控制页仅给故障摘要及到目标日志的入口。日志页展示模块、原因、最后错误时间、已用次数、停止/等待/清理状态和可用的重启按钮。

重启请求绑定 service_run_id、owner_epoch、state_revision 和 restart_id。accepted 只表示登记成功，之后查询同一 restart_id，结果可能为 pending、recovered、exhausted、cleanup_blocked 或 canceled。超时不自动重发变更。无视频需求时，相机人工重启仅解除耗尽并等待明确开启视频。

restart receipt 最多保留 32 条；满容量会明确拒绝新的人工重启，需要运维处理，不能靠重复点击刷新预算。

## 验证与限制

本地 macOS portable 验证覆盖真实 Unix socket、helper 子进程、持久账本、清理/许可控制流、Agent/cloud 路由、网页 socket 和界面。初轮组合为 99 passed / 2 failed / 5 skipped；两项连续 checkpoint 读版本竞态保留资格断言后定向 2 passed。cloud 16 项、video 协议 10 项通过。随后许可丢回复、相机清理阻塞、adapter 继承前缀定向回归分别保留 RED/GREEN 证据。没有以重复整套测试伪装成一次全绿。

Linux 的 /proc、SO_PEERCRED、真实独立 session 清理、ROS Humble/厂商 SDK、实际 USB 拔插/过流和车体运动尚未验收；本地注入身份的测试不能替代这些验收。私有 IPC 上限保持 8192 字节，最坏十模块 UTF-8 status 实测 6672 字节。

实现入口：vehicle_core/module_recovery.py、owned_processes.py、recovery_transport.py；vehicle_manager/service.py、media/camera_demand.py；native_receipt.py、control_inputs.py；senior_mapping/runtime.py。最终现场验收前保持 PR Draft。
