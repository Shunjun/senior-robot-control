# 有限次模块恢复与日志页重启

日期：2026-12-01。功能主分支：`fix/hardware-reconnect`，基线 `62d4a88`。

用户已明确要求直接实施，不再等待方案确认。本文记录已确认需求及负责人选定的实现细节；最终故障行为表必须按实施完成后的实际代码生成。

## 目标

设备掉线不打断管理、云连接和日志。发生故障的模块独立清理并重连；一次连续故障最多额外重试三次，耗尽后停止该模块，保留可远程查看和重启的管理通道。控制页只提示模块错误并跳转目标日志；日志页给出详情及目标重启。控制页进入、车辆重连和服务换代默认不启动相机，视频必须由用户主动开启。

本车已证实：native接收失败后永久close、motion/adapter子组退出不重建、启动地图restore失败后不再恢复。USB过流物理原因未确认。仅开口/双进程持口实验未复现；完整项目干净启动复现过流，随后串口恢复、相机枚举失败，地图仍failed。

## 方案与范围

沿用现有资源owner：vendor prefix、service子组、native接收/独立输入子进程、CameraDemand、MappingRuntime。service唯一重试账本只负责许可、代次、预算、状态与幂等，资源清理仍归原owner。整服务restart会切断管理和重复启动无关硬件，不采用；仅依靠厂商自动重连覆盖不了已退出子组和failed地图，也不采用。不引入通用supervisor框架。

固定目标至少包括 chassis_driver、lidar_driver、camera_capture、可配置camera_jpeg/camera_depth_compressed、motion_receiver、sensor_receiver、motion_stack、adapter、mapping_runtime。`motion_receiver`指CommandNode实际共享native组；`sensor_receiver`指ControlInputs独立SafetyGate输入进程/其接收资源。实现前核对真实node装配，不能让不同生产消费进程误共享一个预算，也不能在同一模块父子层叠加两套预算。

不改厂商驱动、内核、udev、电流限制或ModemManager，不做USB reset/power-cycle。不合入或覆盖正在独立开发的`feat/message-contracts`成果，两功能以后通过正常merge解决接缝。

## 重试与停止

- 真正首次正常启动不计重试；故障后每个实际重建原子消耗一次，最多额外3次，间隔2秒；spawn失败同样计数。
- 清理旧owner并确认退出之前不得创建替代者。使用PID+Linux birth/run身份，精确登记独立session子树及稳定设备租约；不杀foreign进程，不以进程名或变化的tty编号作为所有权。
- 故障先撤销数据。清理无法确认则`cleanup_blocked`，不宣称已停，不继续spawn。
- 新数据通过原身份/时效/源资格且持续推进稳定5秒后才重置本轮预算；这是记账稳定期，不新增运动资格门，不以PID/heartbeat/零输出代替。
- 第三次失败后清理并锁定`exhausted`。外层重建、网页重连、相机换租约、地图换对象不得洗掉预算。设备后来自己出现也不解除耗尽锁定。
- ledger私有原子持久化耗尽、未稳定预算及有界重启回执；单owner写、固定文件、O_NOFOLLOW/owner检查、原子替换。旧provider/health证据在service新run中失效；坏记录明确故障，不能默认为全新预算。
- 设备等待不能无期限伪装正在恢复：底盘/雷达/相机一次启动有效数据窗口默认30秒，adapter沿用35秒，native首次通道沿用5秒，地图原start/gate deadline不变。传感器离线不能误计为健康接收桥自身故障。
- 上游未就绪时依赖模块进入等待，不创建无效session、不消耗实际重建次数。事件唤醒，兜底只读检查最多1Hz。
- 永久配置、协议、身份、CAS、图完整性错误不盲重试；保留原拒绝。未知崩溃最多同一预算内有限探测，不能冒充已知USB暂态。
- 显式close、context关闭、选图换代和取消终止旧flight；旧回复、旧thread/pending不能复活。

## 安全与地图

保留当前失效撤销、零输出、采集/接收时间、GID/boot/generation/barrier、队列上限及100ms native传输deadline。重启不清急停、不调用fault.recover、不授予手动authority、不重放旧速度或导航目标；非手动任务断网规则不变。

NativeReceipt终态close和单次attempt清理分离，先撤销/清队列/关闭socket/join旧reader和child，再以新receiver boot建立原订阅清单。ControlInputs独立子进程也必须有实际恢复边界，避免只修CommandNode而留下原始输入进程永久失效；不得给同一逻辑模块父子分别重试三次。

地图采用内部恢复flight，捕获当前map_ref、selection generation/token及owner epoch。只在相同选择且依赖恢复后，完整关闭坏会话并重建新boot；不循环重发map.create/activate/home/calibrate。正常切图flush失败仍禁止换图；坏会话恢复有单独quiesce/close路径，迟到stop绑定boot不能杀新会话。保留最近完整checkpoint及canonical Home的CAS，不承诺保留尚未持久化增量。无完整checkpoint的新建失败不能自动重放创建；明确呈现边界和可重启原因，不能伪造成功。

## 类型、协议与权限

在canonical wire定义固定`RecoveryModuleId`、`RecoveryPhase`、`ModuleRecoveryState`、`ModuleRecoverySnapshot`、`ModuleRestartBody/Receipt/Result`；内部provider许可/结果同样具名类型。禁止新泛dict/Any逃逸。

公开消息采用`module.status`、`module.restart`、`module.restart.status`，复用v1外层robot/session/request/epoch/seq/controller_generation与认证授权复查。快照新增可选typed `module_recovery`及能力`module.recovery.v1`，独立于motion vehicle_ui。旧端缺能力显示不支持，不猜healthy；兼容处标`//Compatible`。日志socket继续只读，重启走独立typed管理port，经Agent转service.sock。

`ModuleRestartBody`包含固定module_id、restart_id、expected_service_run_id、expected_owner_epoch、expected_state_revision。不得接收任意shell、PID或路径。相同id同内容返回原结果，不同内容冲突；多id连点只允许一次flight。响应`accepted`不等于恢复；超时只查原id，不能自动再reset。人工重启只给目标重新开启最多3次实际重试，不额外赠送首次。目标无依赖时等待，仍禁止重复点击重置。

service私有provider只能登记/上报获准目标，绑定peer PID/UID/birth/run与claim，不能自行重置预算。管理Agent才能执行合法重启。旧run/epoch/revision、撤权和foreign provider拒绝；管理入口不能依赖已坏motion接口。

ROS回调/控制tick不得同步等待管理socket或在其中asyncio.run；许可、持久化和健康上报走有界异步/后台接缝，旧请求取消后迟到许可不能spawn。相机没有用户视频需求时人工重启只解除目标耗尽并等待明确开启，页面说明“等待开启视频”，不能以日志页重启偷偷创建常驻视频需求。

公共状态只暴露UI必需字段：模块、phase、预算、owner/state revision、故障/主因身份、最后错误时间、明确短原因、can_restart及固定不可重启原因。详细原始原因保留结构化日志。列表及所有字符串有界，最坏多字节内容编码后也不得超过现有8192字节私有IPC上限，不能扩宽协议容量来掩盖。

## UI与默认相机关闭

控制页沿原顶部状态区，模块故障一行摘要可点击，带当前车辆/连接代次/module/failure定位到日志页；按明确failure/root cause合并派生地图/视频错误，不按文案模糊去重。不在控制页展开模块详情或放故障重启按钮。非模块业务反馈保留原规则。

日志页沿原VehicleLogs，顶部模块状态区显示掉线模块、原因、最后错误时间、重试N/3、等待/耗尽/清理阻塞状态，给获准故障模块重启按钮。受理后禁用直到真实状态或结果查询；不可用原因清晰。现有筛选、跟随、分页、下载、gap及日志scope保护保留，按车辆和连接代次隔离旧回调。独立日志失败不隐藏管理故障卡。

VideoPanel初始off，仅用户点击开启视频才建立新offer/相机需求。进入控制页不能发offer；车辆切换、连接epoch或service run变化后旧开启意图失效，旧网页不能自动启动新服务的相机。不得从sequence编码猜epoch，须用真实连接scope。关闭视频释放租约。模块已耗尽时只给错误跳日志，不借“开启视频”绕过耗尽锁定。首次手动开启是正常操作，不是故障重启。沿现有主副画面布局与样式。

UI先在原位置做可交互显示预览并自行核对，用户已明确直接实施，不再额外等一次预览批准；正式接线后删除临时预览数据/开关。props超过3项用具名interface，不新增全局CSS。

## 验证与交付

基准29个产品（车端相关18、网页10、云独有1），12测试文件、3文档；预留最多2个装配/职责拆分产品文件，总44–46。扩大前重新报告。

只做相关检查，失败后针对原因修正及必要补跑，不机械重复已充分通过的同样测试。负责人亲自检查实际diff、恢复/权限/复杂分支和证据；不额外安排反复审核。跨平台未运行的Linux/ROS/实车明确列限制。最终操作文档及用户行为表来自完成后的实际实现；PR不自动合并，不在本轮自动部署车端。
