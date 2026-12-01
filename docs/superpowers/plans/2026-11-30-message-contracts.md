# 固定消息与接口静态类型整理 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 固定请求、响应、嵌套字段及真实跨模块生产/消费接口在 mypy/tsc 阶段受约束，动态 JSON 只留在编解码边界。

**Architecture:** Python/Pydantic DTO 是跨端消息的规范来源，车内 IPC DTO 留在车内包；业务结果与传输信封分开。TS 静态类型确定性生成，保留现有 decoder 和业务语义检查。固定 kind 与 payload/result 关联，不允许调用者任意声明返回泛型。

**Tech Stack:** Python >=3.10、现有 Pydantic 2 与官方 mypy 插件、strict mypy、TypeScript/tsc、现有 pytest/Vitest；不新增运行时依赖。

**Spec:** `docs/superpowers/specs/2026-11-30-message-contracts-design.md`（用户于2026-11-30确认）。

**2026-12-01实施状态：** 功能分支正常合入 Task1 c11d202、Task3 3fb0315、Python consumer e71d3c5、本地IPC检查点 a3c9527 和 ROS/service producer be46120；Task6分叉基线6b8ef0f，已正常fast-forward到网页最终8f97b5d合入后的父分支f8cf982。下方原阶段checkbox保留阶段验收要求，不表示每项已全量闭环。Task6本机182 manager/core/cloud/contracts与29portable通过，完整42本轮初次实际执行359诊断/13文件而失败（后续局部修复未重跑全量）；真实Humble首次CI未执行，PR保持Draft。原网页任务负责最终样本整合，本任务不读取其未提交代码；不提交/推送/部署。

## Global Constraints

- 固定功能主分支 `feat/message-contracts`，由 main@678c6ef 正常分叉，设计提交2aeb4d3；PR50/7510539通过正常merge合入，不cherry-pick。子任务正常merge回本分支。
- 全部41种Frame以及现有heartbeat/connection/logs/HTTP、车内IPC/服务与ROS消息生产接口纳入；不改协议在线v=1或新增线上字段。
- 保留现有合法省略/null/扩展规则、身份/代次/序号/时效/地图资格及安全策略；不把schema检查当作业务准入。
- 动态JSON使用object/递归JsonValue并在边界验证；固定API不得借Any、cast、type:ignore、model_construct、**dump/asdict或model_copy.update字典绕过约束。第三方SDK未知数据仅在适配边界解析。
- contracts不得导入manager/ROS/vehicle_core业务；cloud保持独立包闭包，车内DTO归vehicle_core/实际owner。兼容重导出明确标注//Compatible。
- 不部署车端、不启动开发服务、不捎带雷达解耦/Nav2/USB/视频或独立学习能力修复。范围扩大先预报。
- 实际源代码路径必须在测试命令输出中核实，不能用其他worktree editable环境误测旧源码；已有充分证据不重复运行同一套测试。

## Review Focus

- producer只加外层注解却仍从Any字典构造：由真实构造负例与实际producer正例验证（任务1/5）。
- kind与payload/data丢关联或调用者generic扩宽：由Python错配、TS错返回和settings错配验证（任务1/3）。
- serializer省略/null/default及合法扩展变化：由实际快照、settings及跨语言消费者验证（任务2/3）。
- 直接调用与IPC走不同返回契约：由owned-map直调与socket两条实际路径验证（任务4）。
- ROS SDK或检查目标漏掉实际接线：便携projection与Linux/Humble Node接线分别给证据（任务5/6），不使用本项目影子pyi或整包ignore。

## 任务1：共享规范与静态构造基础

**Files:** contracts/src/senior_contracts/{base,json_types,transport,manual,settings,learning,tasks,workspace,mapping,snapshot,video,responses,http}.py（新）；wire.py/logs.py/navigation.py；pyproject.toml；tools/check_message_types.py；tests/typing/negative_{missing_version,wrong_field,wrong_return,wrong_request_payload,wrong_response_data}.py、positive_producer_consumer.py及tests/unit/test_message_typing.py。精确总清单见附录。

**Interfaces:** `StrictModel`与EnvelopeMetadata归base；`JsonValue`/`JsonObject`归json_types。保留现有wire公开名称和验证/序列化函数；新增具体请求类、业务data DTO和按request_type关联的响应联合。`wire.contract_specs() -> tuple[ContractSpec, ...]`是TS生成器唯一入口，`ContractSpec`归base，含规范名、通道/方向、输入与输出模型/别名及序列化省略元数据；不重复维护字段表。保持既有41type不增删。

- [ ] 正常merge PR50依赖，记录实际HEAD与干净状态；使用已有环境收集现行mypy基线，以及启用插件/新增目标产生的错误清单，分别归类。不以忽略错误降低门槛。
- [ ] 配置官方pydantic.mypy：init_typed、init_forbid_extra、warn_required_dynamic_aliases；用真实生产DTO构造负例证明缺字段/类型/名字/关联被拒绝，再批量接线。
- [ ] 提取已有DTO职责，补齐settings固定values/get/result、workspace/task/catalog、snapshot.vehicle_ui、logs、HTTP、heartbeat.reply/control.connection；复用现有字段及实际producer，不从TS倒推改变Python行为。
- [ ] 保留真实输入/输出的required/default/null/omit/extra规则，尤其settings.result:null、可省data的旧成功响应、intent只发流、logs无新tag及HTTP204；写入contracts源元数据和README。
- [ ] 在`tools/check_message_types.py`实现负例runner：每个fixture匹配预期位置和mypy错误类别，导入/环境错误算验证失败；正例必须零错误。固定返回类型用显式构造或确定签名，不用运行时model_validate字典假装静态受检。
- [ ] 检查共享模型/公开入口及原tests/unit/test_protocol.py相关回归，报告全局接线仍待后续任务的错误；仅标共享基础完成，不声称整个项目已类型安全。
- [ ] 负责人亲审实际diff和证据，提交本阶段。后续worker以该提交为基线。

## 任务2：Python云车真实收发接线

**Files:** cloud/src/cloud/{app,relay,logs,snapshots,ports,runtime_logs}.py；senior_control/src/vehicle_manager/agent/{main,websocket,snapshots,settings_wire,logs_wire,frame_projection,snapshot_state,snapshot_decode,pairing}.py；settings/models.py、vehicle_logs/models.py、media/signaling.py；附录中的对应既有测试。

**Interfaces:** 真实producer返回任务1的具体DTO。业务Outcome（归agent/outcomes.py）与WS Reply分开；Agent回应使用明确的成功/失败payload构造。`Frame`解析仍在网络边缘，relay按确定request_type取得正确data类型；owner权限不搬到schema。

- [ ] 将实际固定构造逐字段接入DTO，收口`_reply(result:Any)`和宽字典返回；支持类型传播到调用者，不只迁类型声明。
- [ ] 迁移共享请求/响应判别与所有分发分支；固定operation.body和settings.values使用类型相关联合，保持原默认/可选字段和业务校验。
- [ ] 迁移state/UI/performance、HTTP及日志实际边界；动态模块键的值为确定ModuleFault类型，诊断扩展为JsonValue。旧导入用显式兼容转发。
- [ ] 用真实Agent/Hub复现错误map.catalog data被拒，保留正常目录路由；运行真实settings get/apply/result、正常snapshot经cloud投影的既有/选定回归。
- [ ] mypy覆盖这批真实模块，执行对应既有agent/cloud/settings/logs回归及包独立导入检查；不为本轮机械新增权限/时钟矩阵。
- [ ] 负责人亲审diff后合回功能主分支并提交。

## 任务3：生成TS结构并接入网页

**Files:** tools/export_message_contracts.py、export_message_examples.py（新）；web/src/api/generated/messages.ts（新）；web/src/api/{protocol,client,vehicleState,workspace,mapping,logs,demo}.ts；ControlSurface.tsx、HomeControls.tsx、MapCatalogController.tsx、MapManager.tsx、TaskList.tsx；web/package.json；附录的TS测试/夹具。

**Interfaces:** exporter只读取`senior_contracts.wire.contract_specs()`，输出确定的类型、枚举和request→payload/result关联；提供`--check`及指定输出路径。HTTP、额外WS与logs是独立命名通道，不能硬塞B信封。`RobotLink.request`以具体请求联合/精确overload取得正确响应，去除调用者任意`<T>`返回断言；pending保存并消费对应decoder。

- [ ] 源DTO/metadata冻结后从功能主分支分叉。用标准库及已有Pydantic实现限定schema emitter，未知结构明确失败，不能降级any/unknown或自造完整运行时validator。
- [ ] 替换完整手工wire镜像，保留本地normalized状态类型与原decoder语义；导出生成值给旧入口兼容重导出。
- [ ] 迁移实际request/video/HTTP/logs构造及全部受影响调用，保持布局和业务行为。测试fake实现相同typed接口，不通过断言伪装RobotLink。
- [ ] 加TS静态反例：map.home漏expected_home_revision、task.get错当MapTile、settings.group/values错配；@ts-expect-error仅放专用负例fixture。
- [ ] 从真实Python serializer及WorkspaceReader/日志/HTTP边界导出样本，在RobotClient/API consumer验证：完整snapshot、manifest/tile、日志query/download、listRobots。禁止在TS手抄合法样本代替生产输出。
- [ ] 检查生成漂移与确定性、tsc、受影响Vitest及build；保留现有Q/身份/扩展兼容回归，不新增雷达/视频策略。
- [ ] 负责人亲审后正常merge回功能主分支。本任务可与任务2并行；共享contracts/CI/docs由单一owner写入。

## 任务4：车内业务结果与IPC类型

**Files:** vehicle_core/{ipc_models,control_messages,state_messages,navigation_messages,map_messages}.py（新）与ipc.py/runtime_state.py；agent/outcomes.py/local_clients.py（新）；agent/{connection,ports,runtime_ports,request_ports,local_ports,state_ports,bootstrap_ports,dispatcher,workspace,workspace_bindings,mapping_catalog,ipc_motion,ipc_navigation,ipc_state,local_state,pose_reply,local_adapters,request_bindings,runtime_bindings,production,production_bindings,composition,supervisor,snapshot_bindings,state_projection}.py；waypoints/{direct_navigation,home_capture,ports,home_ports}.py。

**Interfaces:** typed业务读取如`manifest(ref: MapRef) -> ManifestData`，IPC返回为独立VersionedManifestReply。transport只负责已解析请求/回复的编码及长度/identity，不反向importmanager/ROS。对必须统一分发的API用确定请求union/overload，Raw JSON仅留codec内部；所有固定client均构造具体请求，不留宽Requester作为业务接口。

- [ ] 先固定本地DTO与client/owner签名，保留原state/pose/navigation/mapping字段及停止/任务语义；与任务5交付同一签名，不让两端各自定义。
- [ ] 将adapter的裸领域结果与有v/ok的信封拆分；typed直接调用返回类型明确，socket解包后到同一consumer，PR50的行为由新的正确边界保留。
- [ ] 收口state/map/control/navigation和各DI接口的固定返回、错误与factory签名；不移动执行策略、数据库存储或权限判断。
- [ ] 分别验证真实owned-map直接调用与IPC路径，检查active/manifest/tile内容和身份；执行原IPC frame、mapping生产、任务owner等有效回归。
- [ ] manager/core类型检查通过并报告尚未接线的ROS/service调用；本任务与任务5在一组确定签名下顺序集成，不能以临时Any桥接称为完成。
- [ ] 负责人亲审并正常merge。

## 任务5：ROS生产端与辅助服务接口

**Files:** ROS侧附录D全表（messages/backend_messages/reference_messages/report_projection新文件及既有owner/Node）；service_messages.py/operator_messages.py（新）；vehicle_core/{lifecycle_events,diagnostics,launch_recovery,process_resources}.py；service.py、media/camera_{demand,lease}.py、cli.py、operator_actions.py、platform_ports.py、performance/monitor.py、observability.py、deployment.py。

**Interfaces:** Node/owner固定回报和IPC handler使用任务4 DTO；纯projection返回具体类型，SDK原始值在明确适配边界解析。service.sock的status/stop/camera租约与agent.sock不同，分别定义；同名stop不能混为一种方法。

- [ ] 迁移真实运动/定位/地图/学习消息生产和接收函数；保留senior_interfaces的26msg/8srv同源生成，不重定义IDL，不只检查新模型而漏掉Node调用。
- [ ] 将纯projection与必要SDK适配边界明确化，第三方缺类型不使用本项目影子pyi/全包ignore；不要捎带类型化算法内部。
- [ ] 迁移现有service/camera/lifecycle/operator固定公开消息，动态日志上下文保留JsonValue，不改重启/租约/启动顺序策略。
- [ ] 正例引用真实producer与consumer符号；在便携环境检查projection，在Linux/Humble环境检查Node及生成消息接线，命令和限制分别报告。
- [ ] 执行现有ROS/native observation/startup learning/mapping/service/camera/CLI相关回归，非实车测试不得称实车通过。
- [ ] 负责人亲审后正常merge。未解决SDK环境时明确任务未完成，不在CI静默跳过。

## 任务6：CI、整体验证与交付

**Files:** .github/workflows/backend.yml、ros-message-types.yml（新）、pyproject.toml、web/package.json（现有脚本足够则不改）；tools/check_message_boundaries.py（新）、check_message_types.py（Task1已有）、verify_batch_one_install.py；contracts/README.md、docs/protocol/{v1,http-ws,message-contracts}.md、docs/architecture/message-contract-boundaries.md；本计划与已批准设计。负责人另批准接管原已预算cloud/src/cloud/relay.py、senior_control/src/vehicle_manager/agent/supervisor.py和tests/typing/{positive_producer_consumer,negative_wrong_return}.py；最多21路径；负责人另批准唯一tests/integration/test_manual_wire.py夹具迁移，累计192；另批准vehicle_core/runtime_state.py局部别名修复及原已预算ros2/src/senior_motion_control/senior_motion_control/report_projection.py一行producer同步，不新增fixture文件。

- [x] 将共享源码、真实portable producer/consumer和TS生成漂移检查加入现有CI；新增真实ROS类型job，列明SDK/生成消息来源。保留原测试、安装闭包与构建步骤；此项仅表示配置已实现，真实Humble job尚未运行。
- [x] 边界扫描仅辅助发现固定API逃逸，不以AST关键字扫描代替mypy。逐位置operation/qualified function/AST anchor/次数及用途记录，失效许可失败，不放宽整包；临时副本恢复原两处update及Supervisor Any能被准确拒绝。
- [ ] 运行选定静态负例/正例、既有相关回归、TS类型与跨语言消费、包构建/安装闭包；代码变化后只补必要检查。不得在缺环境/失败时称全绿。
- [ ] 负责人核对全部diff、消息族覆盖与动态白名单；记录哪些真实路径验证、哪些仅静态或无服务，完整范围未达成则保持Draft并写明阻碍。
- [ ] 所有任务合回同一功能主分支后推送并创建/更新唯一PR，不自动合并、不部署车端；子分支清理前核对成果已合入且会话不再使用。

本次决定：完整42目标严格执行并保留原始失败，不采用受控baseline、continue-on-error、计数豁免、删目标或项目包ignore，不改变required/分支保护。原5组精确静态负例及正例增加实际RuntimeReports.publish/slot与object错参，仍沿原runner核对行/code；不是SDK模拟。relay具体类型收窄后copy+具名controller_generation赋值，Supervisor沿实际IpcMotion.call使用JsonValue，不改epoch/session/manual权限或时序。相关22项既有回归通过。额外manual全链路首次旧IpcClient缺.state已保留，获准迁移唯一测试文件后，真实socket/typed_handler/LocalClient及具名StateReply接线对齐，同helper影响的heartbeat/reconnect单项补跑通过；manual又暴露MotionRuntimeState嵌套实例的schema别名重校验问题；负责人批准runtime_state模型局部配置与原预算report_projection唯一具名构造字段同步，真实嵌套及线上只输出schema的定向回归通过，严格重校验/全局模型/线上键不放宽。原194/61/全套及不变17/182/29不重跑。详细入口和限制见docs/protocol/message-contracts.md与docs/architecture/message-contract-boundaries.md。

## 任务所有权与数量

共享contracts由任务1单一owner维护；任务2与3在接口冻结后可并行；任务4先定义本地DTO，任务5按同一版本接入，最后任务6收尾。生成工具归任务3，CI与公共文档归任务6，避免并行写同一文件。

当前批准完整预算192条去重路径，替代早期174–175估算，不要求凑数。Task6最多21路径（产品4、测试3、配置4、工具3、文档7），web/package.json无需变更时实际20；新增workflow/scanner/两份边界文档均原计划已列，额外test_manual_wire.py已逐路径报批。下面附录是原清单，阶段已批准路径调整以实际交接manifest核对，不凭粗分组声称累计精确192；范围扩大必须先预报。原任务文字中的service/operator DTO实际归vehicle_core/{service_messages,operator_messages}.py，不再在manager目录造第二套。PR51硬件恢复、雷达图层/body尺寸不纳入。

## 附录：精确文件归属清单

附录在本计划保存时由两份已审阅清单合并；不包含临时报告、依赖安装目录或车端文件。

| 变更 | 文件 |
|---|---|
| M | `.github/workflows/backend.yml` |
| N | `.github/workflows/ros-message-types.yml` |
| M | `cloud/src/cloud/app.py` |
| M | `cloud/src/cloud/logs.py` |
| M | `cloud/src/cloud/ports.py` |
| M | `cloud/src/cloud/relay.py` |
| M | `cloud/src/cloud/runtime_logs.py` |
| M | `cloud/src/cloud/snapshots.py` |
| M | `cloud/tests/test_agent_snapshots.py` |
| M | `cloud/tests/test_cloud.py` |
| M | `contracts/README.md` |
| N | `contracts/src/senior_contracts/base.py` |
| N | `contracts/src/senior_contracts/http.py` |
| N | `contracts/src/senior_contracts/json_types.py` |
| N | `contracts/src/senior_contracts/learning.py` |
| M | `contracts/src/senior_contracts/logs.py` |
| N | `contracts/src/senior_contracts/manual.py` |
| N | `contracts/src/senior_contracts/mapping.py` |
| M | `contracts/src/senior_contracts/navigation.py` |
| N | `contracts/src/senior_contracts/responses.py` |
| N | `contracts/src/senior_contracts/settings.py` |
| N | `contracts/src/senior_contracts/snapshot.py` |
| N | `contracts/src/senior_contracts/tasks.py` |
| N | `contracts/src/senior_contracts/transport.py` |
| N | `contracts/src/senior_contracts/video.py` |
| M | `contracts/src/senior_contracts/wire.py` |
| N | `contracts/src/senior_contracts/workspace.py` |
| N | `docs/architecture/message-contract-boundaries.md` |
| M | `docs/protocol/http-ws.md` |
| N | `docs/protocol/message-contracts.md` |
| M | `docs/protocol/v1.md` |
| N | `docs/superpowers/plans/2026-11-30-message-contracts.md` |
| N | `docs/superpowers/specs/2026-11-30-message-contracts-design.md` |
| M | `pyproject.toml` |
| M | `ros2/src/senior_localization/senior_localization/hardware_reference.py` |
| M | `ros2/src/senior_localization/senior_localization/live_mapping_reference.py` |
| N | `ros2/src/senior_mapping/senior_mapping/backend_messages.py` |
| M | `ros2/src/senior_mapping/senior_mapping/catalog_api.py` |
| N | `ros2/src/senior_mapping/senior_mapping/messages.py` |
| M | `ros2/src/senior_mapping/senior_mapping/native_session.py` |
| M | `ros2/src/senior_mapping/senior_mapping/navigation_bridge.py` |
| M | `ros2/src/senior_mapping/senior_mapping/ros_runtime.py` |
| M | `ros2/src/senior_mapping/senior_mapping/runtime.py` |
| M | `ros2/src/senior_mapping/senior_mapping/workspace.py` |
| M | `ros2/src/senior_mapping/test/test_mapping_runtime.py` |
| M | `ros2/src/senior_motion_control/senior_motion_control/command_node.py` |
| M | `ros2/src/senior_motion_control/senior_motion_control/manual_control.py` |
| N | `ros2/src/senior_motion_control/senior_motion_control/report_projection.py` |
| M | `ros2/src/senior_motion_control/senior_motion_control/runtime_reports.py` |
| M | `ros2/src/senior_motion_estimation/senior_motion_estimation/motion_observation_adapter.py` |
| N | `ros2/src/senior_motion_estimation/senior_motion_estimation/reference_messages.py` |
| M | `ros2/src/senior_navigation/senior_navigation/navigation_adapter.py` |
| M | `ros2/src/senior_perception/senior_perception/learning_client.py` |
| M | `ros2/src/senior_perception/senior_perception/learning_service.py` |
| M | `ros2/src/senior_perception/senior_perception/learning_wire.py` |
| M | `ros2/src/senior_perception/test/test_learning_client.py` |
| M | `ros2/src/senior_robot/senior_robot/agent_adapter.py` |
| M | `ros2/src/senior_robot/senior_robot/real_runtime.py` |
| M | `ros2/tests/test_native_motion_observation_adapter.py` |
| M | `ros2/tests/test_startup_learning_chain.py` |
| M | `senior_control/src/vehicle_manager/agent/bootstrap_ports.py` |
| M | `senior_control/src/vehicle_manager/agent/composition.py` |
| M | `senior_control/src/vehicle_manager/agent/connection.py` |
| M | `senior_control/src/vehicle_manager/agent/dispatcher.py` |
| M | `senior_control/src/vehicle_manager/agent/frame_projection.py` |
| M | `senior_control/src/vehicle_manager/agent/ipc_motion.py` |
| M | `senior_control/src/vehicle_manager/agent/ipc_navigation.py` |
| M | `senior_control/src/vehicle_manager/agent/ipc_state.py` |
| M | `senior_control/src/vehicle_manager/agent/local_adapters.py` |
| N | `senior_control/src/vehicle_manager/agent/local_clients.py` |
| M | `senior_control/src/vehicle_manager/agent/local_ports.py` |
| M | `senior_control/src/vehicle_manager/agent/local_state.py` |
| M | `senior_control/src/vehicle_manager/agent/logs_wire.py` |
| M | `senior_control/src/vehicle_manager/agent/main.py` |
| M | `senior_control/src/vehicle_manager/agent/mapping_catalog.py` |
| N | `senior_control/src/vehicle_manager/agent/outcomes.py` |
| M | `senior_control/src/vehicle_manager/agent/pairing.py` |
| M | `senior_control/src/vehicle_manager/agent/ports.py` |
| M | `senior_control/src/vehicle_manager/agent/pose_reply.py` |
| M | `senior_control/src/vehicle_manager/agent/production.py` |
| M | `senior_control/src/vehicle_manager/agent/production_bindings.py` |
| M | `senior_control/src/vehicle_manager/agent/request_bindings.py` |
| M | `senior_control/src/vehicle_manager/agent/request_ports.py` |
| M | `senior_control/src/vehicle_manager/agent/runtime_bindings.py` |
| M | `senior_control/src/vehicle_manager/agent/runtime_ports.py` |
| M | `senior_control/src/vehicle_manager/agent/settings_wire.py` |
| M | `senior_control/src/vehicle_manager/agent/snapshot_bindings.py` |
| M | `senior_control/src/vehicle_manager/agent/snapshot_decode.py` |
| M | `senior_control/src/vehicle_manager/agent/snapshot_state.py` |
| M | `senior_control/src/vehicle_manager/agent/snapshots.py` |
| M | `senior_control/src/vehicle_manager/agent/state_ports.py` |
| M | `senior_control/src/vehicle_manager/agent/state_projection.py` |
| M | `senior_control/src/vehicle_manager/agent/supervisor.py` |
| M | `senior_control/src/vehicle_manager/agent/websocket.py` |
| M | `senior_control/src/vehicle_manager/agent/workspace.py` |
| M | `senior_control/src/vehicle_manager/agent/workspace_bindings.py` |
| M | `senior_control/src/vehicle_manager/cli.py` |
| M | `senior_control/src/vehicle_manager/deployment.py` |
| M | `senior_control/src/vehicle_manager/media/camera_demand.py` |
| M | `senior_control/src/vehicle_manager/media/camera_lease.py` |
| M | `senior_control/src/vehicle_manager/media/signaling.py` |
| M | `senior_control/src/vehicle_manager/observability.py` |
| M | `senior_control/src/vehicle_manager/operator_actions.py` |
| N | `senior_control/src/vehicle_manager/operator_messages.py` |
| M | `senior_control/src/vehicle_manager/performance/monitor.py` |
| M | `senior_control/src/vehicle_manager/platform_ports.py` |
| M | `senior_control/src/vehicle_manager/service.py` |
| N | `senior_control/src/vehicle_manager/service_messages.py` |
| M | `senior_control/src/vehicle_manager/settings/models.py` |
| M | `senior_control/src/vehicle_manager/vehicle_logs/models.py` |
| M | `senior_control/src/vehicle_manager/waypoints/direct_navigation.py` |
| M | `senior_control/src/vehicle_manager/waypoints/home_capture.py` |
| M | `senior_control/src/vehicle_manager/waypoints/home_ports.py` |
| M | `senior_control/src/vehicle_manager/waypoints/ports.py` |
| M | `senior_control/tests/test_agent.py` |
| M | `senior_control/tests/test_agent_ports.py` |
| M | `senior_control/tests/test_camera_demand.py` |
| M | `senior_control/tests/test_mapping_catalog_wire.py` |
| M | `senior_control/tests/test_mapping_production.py` |
| M | `senior_control/tests/test_runtime_reporting.py` |
| M | `senior_control/tests/test_shell_cli.py` |
| M | `senior_control/tests/test_websocket_link.py` |
| M | `tests/integration/test_settings_logs_wire.py` |
| M | `tests/integration/test_task_ownership.py` |
| N | `tests/typing/negative_missing_version.py` |
| N | `tests/typing/negative_wrong_field.py` |
| N | `tests/typing/negative_wrong_request_payload.py` |
| N | `tests/typing/negative_wrong_response_data.py` |
| N | `tests/typing/negative_wrong_return.py` |
| N | `tests/typing/positive_producer_consumer.py` |
| M | `tests/unit/test_ipc_frames.py` |
| N | `tests/unit/test_message_typing.py` |
| M | `tests/unit/test_protocol.py` |
| N | `tools/check_message_boundaries.py` |
| N | `tools/check_message_types.py` |
| N | `tools/export_message_contracts.py` |
| N | `tools/export_message_examples.py` |
| M | `tools/verify_batch_one_install.py` |
| N | `vehicle_core/control_messages.py` |
| M | `vehicle_core/diagnostics.py` |
| M | `vehicle_core/ipc.py` |
| N | `vehicle_core/ipc_models.py` |
| M | `vehicle_core/launch_recovery.py` |
| M | `vehicle_core/lifecycle_events.py` |
| N | `vehicle_core/map_messages.py` |
| N | `vehicle_core/navigation_messages.py` |
| M | `vehicle_core/process_resources.py` |
| M | `vehicle_core/runtime_state.py` |
| N | `vehicle_core/state_messages.py` |
| M | `web/package.json` |
| M | `web/src/api/client.test.ts` |
| M | `web/src/api/client.ts` |
| M | `web/src/api/demo.ts` |
| N | `web/src/api/generated/messages.ts` |
| M | `web/src/api/logs.test.ts` |
| M | `web/src/api/logs.ts` |
| M | `web/src/api/mapping.ts` |
| N | `web/src/api/messageContracts.test.ts` |
| N | `web/src/api/messageContracts.typecheck.ts` |
| M | `web/src/api/protocol.ts` |
| M | `web/src/api/vehicleState.test.ts` |
| M | `web/src/api/vehicleState.testUtils.ts` |
| M | `web/src/api/vehicleState.ts` |
| M | `web/src/api/workspace.ts` |
| M | `web/src/features/devices/ControlSurface.tsx` |
| M | `web/src/features/devices/PerformancePanel.test.tsx` |
| M | `web/src/features/devices/devices.test.tsx` |
| M | `web/src/features/drive/drive.test.tsx` |
| M | `web/src/features/map/HomeControls.tsx` |
| M | `web/src/features/map/map.test.tsx` |
| M | `web/src/features/mapping/MapCatalogController.tsx` |
| M | `web/src/features/mapping/MapManager.tsx` |
| M | `web/src/features/mapping/mapping.test.tsx` |
| M | `web/src/features/tasks/TaskList.tsx` |
| M | `web/src/features/tasks/tasks.test.tsx` |


## 2026-12-01 perception 依赖方向闭环（负责人已批准实施）

在固定 feat/message-contracts、2c6a167 基线上整理接口，不改算法、包方向或运行时资格，不修改其他并行测试迁移。本闭环仅16路径：产品7（新增 vehicle_core/pose_history.py、perception/geometry_contracts.py，修改 collision.py、scan_access.py、scan_gap_compensation.py、reference_messages.py、motion_core_output.py）；测试3（native adapter 原链路、typing 正例与 wrong_field 负例）；工具3（check_message_types.py、check_message_boundaries.py、verify_batch_one_install.py）；文档3（本计划、协议、perception README）。不改 package.xml、leaf pyproject、uv.lock、安装布局或 workflow。

- [x] 顺序迁移纯 ReferencePose/history 家族至 vehicle_core，旧 facade 显式同名 re-export，保留类、实例、SampleTime 身份与原字典校验；估计算法及投影留在原 owner。
- [x] 几何输入改为三属性只读 Protocol；SensorAccess 改为两个具名延迟 getter，生产组装同步接线，缓存 key 和学习时序不变。
- [x] 在既有 wheel producer 到 motion/scan 的原场景增强 canonical/facade 身份断言；静态正例引用真实 profile/producer/port，仅新增缺 sensor_error 和 getter 返回 int 两条精确负例。
- [x] 在原工具添加独立安装无服务分支，核对 canonical core 与 perception 导入隔离，并另进程核对旧 facade 同类身份；不运行原 IPC/服务全量模式。
- [x] 显式 strict owner 新增2目标（预期64→66，以实际 BuildSource 核对）；复用 ownership 两项、scan_gap 整文件、startup 缓存三个节点；执行负例、boundary、Ruff 和 diff 检查，保留首次失败与检查时源码版本。
- [x] 更新协议/README，交实际 diff、源码 SHA、命令结果与限制；不 stage/commit/push/SSH/部署或启动开发服务。

类型/组装先顺序完成，再执行互不依赖的定向检查；本任务由同一 worker 实施，不另派并行 Agent。SampleTime 非法值与非有限位姿仅复用原覆盖，不新增矩阵。现有 leaf wheel 依赖声明缺口是历史独立限制，本轮不扩为 packaging 改版；本机检查不代表真实 Humble 或实车验证。


闭环检查记录（2026-12-01，HEAD 2c6a167 + 本节16路径未提交diff）：本机CPython3.10.22的66条实际BuildSource strict零错误（644模块）；五组静态负例8条精确诊断通过，其中本任务仅新增2条；boundary为46文件/42候选/0错误；13份Python文件Ruff及format通过，16路径diff检查通过。复用ownership两项、scan_gap六项、增强wheel链一项、startup缓存三项共12项通过；未重复运行相同回归。轮子从当前源码构建，在/tmp独立CPython3.10.22环境中从源码目录外运行 --perception-history-only 通过，确认安装模块来源、perception无上层/ROS导入以及旧facade同类身份。安装环境Pydantic2.14.4，源码定向检查环境Pydantic2.14.1，分别记录。

首次Ruff失败为3处导入排序，format失败为新增模块末尾空行，已修正；首次离线build缺hatchling、离线安装缺NumPy/Shapely ABI轮子的环境失败日志均保留，随后使用已有构建缓存并解析安装验证依赖完成。全工作区diff检查还看到其他并行Agent的test_home.py CRLF空白，不在本任务范围，未覆盖；本任务16路径已通过。报告、完整actualdiff及源码哈希清单位于派单worker的chat-scratch/pr52-perception-implementation-*，原始命令与日志位于/tmp/pr52-perception-evidence。未改workflow标签，负责人须将64同步为66；未运行真实Humble/ROS/实车、原工具IPC/服务全量模式或stage/commit/push/SSH/部署。
