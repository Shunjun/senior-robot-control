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

`tools/check_message_types.py` 保留原 42 个 owner 目标和原 29 个 portable 目标，另把本轮实际修改的 22 个 callee 纳入显式目标，合计 64 个。严格检查直接检查这些文件，导入闭包数量不冒称严格目标数量。当前本机 Python 3.10/mypy 检查 64 个目标为零错误；本机缺少 Humble SDK，此结果包含下述外部动态例外，不能当作真实 ROS 接线运行通过。

本轮补齐实际 caller/callee 签名、具体字段与容器。SCF3 decoder 返回既有布局的具名 `CommandFrame`；真实 wheel producer 的 `ReferencePose` 直接交给 motion ingestion 和 scan interpolation，历史字典仅在标明 Compatible 的输入边界适配。扫描 SDK view 借用原 ranges，接收 executor 不遍历或复制 rays；fixed store 的 support/tile/projection、CAS watermark、快照与归档输入保持具体类型。JSON codec 具名构造 canonical record，保留原容量、重复键、字段、有限值与截止检查；V2 数字收窄保留整数/浮点原表示，避免改变摘要字节。`ContractSlot` 以具体记录泛型保存候选，`RuntimeReports` 仍只接收具体 runtime DTO。

原生观察生产订阅直接调用 `_typed_callback`，以 timed/laser 两种具名 handler binding 保留各自参数签名和 bool 决策，receipt callback 使用 `NativeReceiptInfo`。原 `_callback` 仅是标明 Compatible 的旧 SDK 注册 facade，生产构造不走它。原 SDK 消息对象的未知字段仍只在观察 adapter 内读取并转换成项目值；这不证明第三方字段或 setter 已获静态验证，也不把 handler、sample sink、快照和回报改成动态业务接口。

配置与工具逐项记录 24 个准确外部模块：`action_msgs.msg`、`ament_index_python.packages`、`diagnostic_msgs.msg`、`geometry_msgs.msg`、`lifecycle_msgs.msg`、`lifecycle_msgs.srv`、`nav2_msgs.action`、`nav_msgs.msg`、`rclpy`、`rclpy.action`、`rclpy.clock`、`rclpy.executors`、`rclpy.node`、`rclpy.parameter`、`rclpy.qos`、`rclpy.serialization`、`rclpy.subscription`、`rclpy.time`、`rclpy.timer`、`senior_interfaces.msg`、`senior_interfaces.srv`、`sensor_msgs.msg`、`std_msgs.msg`、`tf2_ros`。原车端证据支持其中 23 个模块缺类型信息；新增的 `rclpy.serialization` 安装来源仍须在新 SHA 复核。仅这些模块使用 `ignore_missing_imports`，不扩大为 `rclpy.*` 或项目包；原 optional Launch override 保留。strict 与 `warn_unused_ignores` 保持启用，不设置 baseline 或 skip。

仅三处真实 SDK Node 继承行允许 `type: ignore[misc]`：`command_node.CommandNode`、`safety_node.SafetyGate`、`navigation_adapter.create_navigation_node.NavigationNode`。每行说明 SDK Node 缺类型元数据。边界工具核对准确路径、qualified class、唯一直接 Node import、实际父节点、唯一 misc code 与说明；许可失效、重复、换父节点、多 code 或同文件其他 ignore 都失败。该例外不证明 SDK 内部类型正确；固定 DTO、回调、槽和项目值继续严格检查，不自造 SDK stub 或影子消息。

原 mac 391→359、61pass1fail，以及原车端 360/14/42 与 309 非 import 的比较属于各自历史时点。旧完整车端 JSON/raw/哈希未能恢复，恢复目录仅有原回包与明确标为 partial 的 64 条片段，不能补造缺失条目。当前修改后本机检查独立记录；真实 Humble 新 SHA 复验仍待负责人审核提交后安排。`ros-sdk` 模式继续检查原 26msg/8srv 同源生成及 34 类 typesupport，另打印准确 SDK 路径/分发/py.typed 信息，并对真实生成的 `DriveExecutionFeedback` 做 serialize/deserialize 字段与类型往返，不启动 Node。CI required 与 PR Draft 状态不在本 worker 修改范围。

## 范围与交付（原 Task6 检查点）

功能主分支固定 feat/message-contracts，子分支正常merge，不cherry-pick。批准总预算192条去重路径；Task6最多21条（产品4、测试3、配置4、工具3、文档7），web/package.json现有脚本足够时不修改。未合入PR51的硬件恢复、雷达图层/body尺寸不纳入；不部署、不SSH、不启动开发服务。只补改动需要的验证，已有充分且代码未变的证据不重复运行。
