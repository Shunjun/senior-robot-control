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

## ROS 与历史类型债务

完整 42 owner 检查始终执行 strict mypy 并原样返回失败。29 portable 通过不代表 Node 接线通过；223 个本地导入闭包也不是223个严格目标。完整42在本轮初次实际执行仍359条错误，后续局部别名修复仅补查双文件与精确fixture、不重跑全量，Task5函数级历史证据区分54条缺失SDK相关诊断和305条历史函数/未typed调用；不是所有错误都属于SDK。新Linux环境可能改变诊断种类和数量，不固定“359个允许错误”。

例如 HardwareReference._diagnose、MotionCoreOutput.tick、SafetyGate._on_timer 的历史算法/兼容转发仍有未typed定义和推断问题；CoreDiagnostics._publish_runtime 调用历史 stationary/wheel_linear，navigation_bridge 调用 offer/CostmapGeometry.of/close，ros_runtime 调用 subscribe 也仍有 no-untyped-call。该事实不许可这些函数中新增的固定 DTO 错误。SDK 安装后仍可能缺类型信息，必须如实记录，不能新造项目 .pyi、整包ignore或跳过Node。

`.github/workflows/ros-message-types.yml` 在真实 Humble SDK 上构建当前源码的 senior_interfaces，并检查26msg/8srv生成来源/typesupport，然后执行全部42目标；即使生成检查失败也尝试收集实际owner诊断，保留所有失败和artifact，不启动节点。该job首次真实运行尚待CI。PR保持Draft，不改变required检查或分支保护，不引入受控baseline。

## 范围与交付

功能主分支固定 feat/message-contracts，子分支正常merge，不cherry-pick。批准总预算192条去重路径；Task6最多21条（产品4、测试3、配置4、工具3、文档7），web/package.json现有脚本足够时不修改。未合入PR51的硬件恢复、雷达图层/body尺寸不纳入；不部署、不SSH、不启动开发服务。只补改动需要的验证，已有充分且代码未变的证据不重复运行。
