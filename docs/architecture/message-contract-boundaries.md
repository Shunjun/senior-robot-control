# 消息类型边界

## 归属与实际接线

| owner | 固定接口 | 原始输入边界 |
| --- | --- | --- |
| senior_contracts | 跨云车/网页 DTO、请求/结果关联、HTTP/logs | Frame/HTTP/logs decoder；保持各模型原有扩展规则 |
| vehicle_core | state/control/navigation/map/service/operator 本地 DTO | IPC/service codec；业务结果与有 v 的 transport reply 分开 |
| vehicle_manager / cloud | Agent、LocalClient、Hub、settings/logs、快照投影 | 未知网络 JSON 先验证，业务调用使用具体 DTO |
| ROS owner | mapping/learning/motion 固定投影与 typed handler | 真实 SDK 字段在适配边界收窄；原 IDL 不重新定义 |

contracts 不导入 manager、vehicle_core 或 ROS；cloud 的独立分发不依赖 manager/rclpy。本地 service.sock、agent.sock 和运动 IPC 的同名 stop 不合并。实际 `RuntimeReports.publish(MotionRuntimeState)` 直接进入同泛型 LatestSnapshot；子进程只在最终发布时序列化给 SDK String，没有新增 object 发布口。MotionRuntimeState局部接受内部schema_version及现有schema别名，便于严格嵌套实例重校验；真实runtime_report具名构造使用schema_version，serializer对外仍为schema。该已确认bug由真实IPC/快照原场景回归，未全局放宽StrictModel。

Hub 仅在已有 manual/settings/learning 权限及 epoch/session 分支通过后，复制已收窄的具体 envelope 并具名赋值 controller_generation。Supervisor 的 ROS 扩展调用与真实 IpcMotion.call 同为 JsonValue；不擦成 Any。此类型整理不改变权限、代次、时序或控制算法。

## 辅助扫描的精确许可

`tools/check_message_boundaries.py` 的 PERMISSIONS 是机器可检查的逐位置清单：每项包含 repo path、qualified function、operation、完整 AST anchor、用途和精确次数。移动行号不会放宽；操作/anchor/次数变化或许可失效都会失败。没有目录/整包白名单，不是历史诊断 baseline。

| 准确位置（完整 anchor 见工具） | 用途及限制 |
| --- | --- |
| contracts/base.py OpenBody.__pydantic_extra__；snapshot.py ModuleFault/VehicleUI.__pydantic_extra__ | 既有合法未知扩展字段；已知字段仍具体化，vehicle_ui 整体不能作泛字典 |
| report_projection.py StatusReport.values | 原诊断 counters/trace/timing 扩展 JsonObject；不覆盖同文件 runtime_report，也不覆盖 CoreDiagnostics._publish_runtime |
| contracts 的各具名 wrap serializer / json_types.serialized_object；vehicle_core 的具名 reply serializer | 序列化输出 dict[str,object]，不是固定业务构造输入；每个 serializer 独立许可 |
| contracts/wire.py SettingsApplyPayload.values、OperationPayload.body | //Compatible: 原公开构造兼容输入，不是动态日志；不在 Frame/registry，serialize_envelope 再通过具体 Frame 验证。新 producer 禁止引用它们作为固定业务接口 |
| senior_mapping/messages.py sdk_text/sdk_field/sdk_int/sdk_float 的 getattr(value,name) | 第三方 SDK 原始读取，严格 primitive adapter 验证后具名构造 GraphCut/GraphObservation；不是为项目固定 API 放宽 Any |
| catalog_api.py CatalogEndpoint.request；ros_runtime.py RosMappingBackend.request | //Compatible: 旧 JSON codec 入口的 kwargs、宽返回和确定 decoder；实际生产 LocalClient 走具体方法。许可仅限各自三处操作 |
| vehicle_core/process_resources.py LatestSnapshot.take 的 cast(SnapshotT,pickle.loads(payload)) | 同 owner 跨进程泛型 codec；put、RuntimeReports.publish 和 slot 有实际静态正/负例。不是动态日志许可，也不提供反序列化运行时类型证明 |

扫描覆盖共享模型、本地 DTO、LocalClient、relay/supervisor 和纯 ROS 消息投影；嵌在历史算法模块中的固定接口通过具体 qualified scope 指定，scope 消失会失败。它发现 Any、typing.cast、type:ignore、model_construct、固定 dict 验证、宽 kwargs、dump 展开、model_copy(update) 和宽公开字典接口。深复制后具体字段赋值及 memoryview.cast 不属于这些逃逸。扫描无法证明所有别名/间接动态值的数据流；mypy 和真实 producer/consumer 证据不可省略。

## ROS owner 与外部 SDK

`tools/check_message_types.py` 保留原 42 个 owner 目标和原 29 个 portable 目标，另把 24 个 callee 纳入显式目标，当前合计 42 + 24 = 66 个；其中最新两项为 vehicle_core.pose_history 与 senior_perception.geometry_contracts，之前 22 个 callee/64 目标的检查保留为历史证据。严格检查直接检查这些文件，导入闭包数量不冒称严格目标数量。当前 2c6a167 加未提交闭环改动的本机 Python 3.10/mypy 检查，实际 66 条 BuildSource、644 模块、零错误；本机缺少 Humble SDK，此结果包含下述外部动态例外，不能当作真实 ROS 接线运行通过。

本轮补齐实际 caller/callee 签名、具体字段与容器。SCF3 decoder 返回既有布局的具名 `CommandFrame`；真实 wheel producer 的 `ReferencePose` 直接交给 motion ingestion 和 scan interpolation，历史字典仅在标明 Compatible 的输入边界适配。扫描 SDK view 借用原 ranges，接收 executor 不遍历或复制 rays；fixed store 的 support/tile/projection、CAS watermark、快照与归档输入保持具体类型。JSON codec 具名构造 canonical record，保留原容量、重复键、字段、有限值与截止检查；V2 数字收窄保留整数/浮点原表示，避免改变摘要字节。`ContractSlot` 以具体记录泛型保存候选，`RuntimeReports` 仍只接收具体 runtime DTO。

原生观察生产订阅直接调用 `_typed_callback`，以 timed/laser 两种具名 handler binding 保留各自参数签名和 bool 决策，receipt callback 使用 `NativeReceiptInfo`。原 `_callback` 仅是标明 Compatible 的旧 SDK 注册 facade，生产构造不走它。原 SDK 消息对象的未知字段仍只在观察 adapter 内读取并转换成项目值；这不证明第三方字段或 setter 已获静态验证，也不把 handler、sample sink、快照和回报改成动态业务接口。

配置与工具逐项记录 24 个准确外部模块：`action_msgs.msg`、`ament_index_python.packages`、`diagnostic_msgs.msg`、`geometry_msgs.msg`、`lifecycle_msgs.msg`、`lifecycle_msgs.srv`、`nav2_msgs.action`、`nav_msgs.msg`、`rclpy`、`rclpy.action`、`rclpy.clock`、`rclpy.executors`、`rclpy.node`、`rclpy.parameter`、`rclpy.qos`、`rclpy.serialization`、`rclpy.subscription`、`rclpy.time`、`rclpy.timer`、`senior_interfaces.msg`、`senior_interfaces.srv`、`sensor_msgs.msg`、`std_msgs.msg`、`tf2_ros`。PRE-MERGE `fe539194e309b696849e0bd7f885297fdf567d8f` 的真实车端探针已记录全部 24 个模块的实际来源、分发与 py.typed 状态（均无 py.typed），包含 `rclpy.serialization`；该证据不属于合并提交 `5c29de8`。仅这些模块使用 `ignore_missing_imports`，不扩大为 `rclpy.*` 或项目包；原 optional Launch override 保留。strict 与 `warn_unused_ignores` 保持启用，不设置 baseline 或 skip。

仅三处真实 SDK Node 继承行允许 `type: ignore[misc]`：`command_node.CommandNode`、`safety_node.SafetyGate`、`navigation_adapter.create_navigation_node.NavigationNode`。每行说明 SDK Node 缺类型元数据。边界工具核对准确路径、qualified class、唯一直接 Node import、实际父节点、唯一 misc code 与说明；许可失效、重复、换父节点、多 code 或同文件其他 ignore 都失败。该例外不证明 SDK 内部类型正确；固定 DTO、回调、槽和项目值继续严格检查，不自造 SDK stub 或影子消息。

原 mac 391→359、61pass1fail，以及原车端 360/14/42 与 309 非 import 的比较属于各自历史时点。旧完整车端 JSON/raw/哈希未能恢复，恢复目录仅有原回包与明确标为 partial 的 64 条片段，不能补造缺失条目。最新合并接缝的本机检查独立记录；PRE-MERGE `fe539194` 已通过真实 SDK 与 64 个显式 strict 目标检查，但不能替代合并 SHA 的 Humble CI 或实车功能验收。`ros-sdk` 模式继续检查原 26msg/8srv 同源生成及 34 类 typesupport，另打印准确 SDK 路径/分发/py.typed 信息，并对真实生成的 `DriveExecutionFeedback` 做 serialize/deserialize 字段与类型往返，不启动 Node。这些探针在 PRE-MERGE `fe539194` 已通过：26msg/8srv 源码与安装 share 同源逐字节一致、34 类真实 typesupport 全部加载、DriveExecutionFeedback 字段和类型序列化往返一致，64 个显式 strict 目标零诊断；没有启动 Node 或部署真实行为。以上真实 SDK 成功仅属于 PRE-MERGE fe539194；后续 2c6a167 的 CI 阻碍和当前闭环待验证状态见下节，不能将旧成功转记到新源码。

## 当前合并检查点与证据（2026-12-01）

功能主分支仍为 `feat/message-contracts`，当前 HEAD 为 `2c6a167e5c4de1af9d6328237627edbd017f76f9`，另有本轮未提交改动。历史正常 merge 为 `5c29de865dbe9ad65e7e55bd0e7d2b4e38c38f73`，父提交为 `fe539194e309b696849e0bd7f885297fdf567d8f` 与含 PR51 的 `85ab4f93d0b3667ba704625669b8c5acccfb07a5`。PR51 已正常合入，首次 source=None 到已验证 source 的接缝回归已通过，不能再列作待合入依赖。

canonical registry 为 60 条：原 57 条加 `module.status`、`module.restart`、`module.restart.status` 三个请求及其具体结果关联；继承 PR51 的 snapshot `module_recovery` 与 SDP `service_run_id`，None 时按各自序列化规则省略。协议版本仍为 v=1，但不应称完全没有新增字段。

历史 5c29de8 合并接缝证据：本机 64 个显式 strict 目标零错误、管理/契约相关 30 个 source files strict 零错误、web 定向 17 项通过、typecheck/build 和 canonical60 生成及漂移检查通过。最终辅助 boundary 审计为 43 个文件、42 个 operation candidates、0 错误；它不是全仓类型或数据流证明。这些验证在同一主工作区合并解析期间完成并形成报告，不冒称合并提交后的重新执行。

证据位置：

- Python：`/Users/zhangshunjun/Library/Application Support/orca/chat-scratch/4b2159b36339411f3eeadf32e02621b6/pr52-python-merge/report.md`；最终 boundary：同 scratch 下 `pr52-video-return-review/boundary.txt`。
- ROS 合并：`/Users/zhangshunjun/Library/Application Support/orca/chat-scratch/e8868db6738acc94881e9095c15b89e4/pr52-merge-ros/report.md`。
- Web：`/Users/zhangshunjun/Library/Application Support/orca/chat-scratch/bbe90c9a061c5aa90602bb4408bd09c3/pr52-merge-web/final-report.md`。
- PRE-MERGE 真实车端：`/Users/zhangshunjun/Library/Application Support/orca/chat-scratch/934a62ed7002519486fecffc1bc37b38/pr52-fe539194-car-16e7ba8f/REPORT.md`。

5c29de8 历史检查点相对 `origin/main` 为 209 个文件；当前 2c6a167 加工作树改动相对 `origin/main` 的去重范围为 233 个文件（git diff 加 untracked，已包含 settings 测试路径）。历史 192 条预算与 209 文件计数均不是当前文件数，不需等待 settings 测试完成再计数。保留 strict、准确 SDK 有限例外和无 baseline 策略；不部署、不启动真实行为，未完成实车功能验收。

`5c29de8` 的真实 CI 已发现两处失败：Backend run `46596971648` 的完整 186 source 检查在 `launch_recovery.py` 静态导入可选 Launch SDK 顶层类时报两条 attr-defined；Humble run `46596971744` 在 Prepare 的 rosdep 缓存未初始化处失败，尚未创建 venv 或生成消息，后续缺失是派生结果。本次仅将这两个 SDK 类改为原运行边界内的 importlib 实际加载，并在 rosdep install 前按默认源列表是否存在决定 init、随后 update；未放宽 mypy 或改变生命周期、时序、重试逻辑。这是 5c29de8 的历史失败和当时修复状态；后续 2c6a167 已越过 Launch 与 rosdep 两处阻碍，当前结果如下。


### 2c6a167 与当前未提交闭环

2c6a167 的 Backend 已越过旧 Launch 问题，完整 186 source mypy 通过；随后 pytest 仍有 145 项失败，主要是旧 fixture 尚未适配固定 DTO，不能把 mypy 通过写成后端全绿。Humble 已越过旧 rosdep 初始化问题，但在 IDL 生成链被 git dubious ownership 阻断；该次原 64 个显式 strict 目标通过，也不能替代未完成的同源 IDL/真实 SDK/typesupport 链。

当前工作树针对该 Git 调用采用局部 git -c safe.directory 修复，保留 strict、SDK 有限例外和原失败证据。最新中立 perception 闭环的本机 66 目标 strict、五组8条精确负例、46文件/42候选/0错误 boundary、12项定向回归及独立安装无服务隔离核查均已通过；这些结果属于 2c6a167 加未提交 diff，局部 Git 修复、新66目标和测试迁移仍待新的 Linux CI 验证。没有在本机重跑真实 Humble 或实车。

负责人已收到的测试迁移结果分别为：一组 218 passed、1 skipped、1 mac peer failure；另一组11文件为118 passed、3 failed，随后只对其中2个原失败场景定向复验，结果2 passed。这些批次和复验不能机械相加为“全套通过”，其余失败与平台限制保留；设置单文件既有62场景通过，原参数矩阵保留；该结果与其他批次分别记录，未将其相加称全套CI通过。

本轮 perception 实施报告及 actual diff/哈希/原始日志：`/Users/zhangshunjun/Library/Application Support/orca/chat-scratch/b2c22c31615dcfb78c7f7389b9c4a644/pr52-perception-implementation-report.md`。旧64目标/PRE-MERGE fe539194真实SDK证据仍按原SHA归档，不全局替换为66。

## 历史范围与交付（原 Task6 检查点）

以下仅为原 Task6 时点的范围记录，不代表当前合并状态或当前预算。

功能主分支固定 feat/message-contracts，子分支正常merge，不cherry-pick。当时批准总预算192条去重路径；Task6最多21条（产品4、测试3、配置4、工具3、文档7），web/package.json现有脚本足够时不修改。当时尚未合入PR51，硬件恢复、雷达图层/body尺寸未纳入该检查点；当前PR51已合入；不部署、不SSH、不启动开发服务。只补改动需要的验证，已有充分且代码未变的证据不重复运行。
