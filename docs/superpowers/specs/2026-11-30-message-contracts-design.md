# 固定消息与接口静态类型整理

状态：用户已于2026-11-30确认，按实施计划执行；车端暂不部署。

2026-12-01：共享/网页/Python consumer及ROS producer阶段已正常合入固定功能分支，Task6补CI。当前182个manager/core/cloud/contracts源文件及29portable目标通过，完整42owner本轮初次实际执行359诊断/13文件而失败（后续局部bug修复未重跑全量）；真实Linux/Humble SDK首次CI尚未执行，完整功能保持Draft。负责人明确保留strict失败，不采用受控baseline、不修改required或分支保护，不把便携检查称为ROS通过。

Task6真实manual全链路首次发现旧夹具IpcClient缺.state，负责人单独批准tests/integration/test_manual_wire.py迁移、总预算192；socket/typed_handler/LocalClient接线及具名StateReply对齐后，同helper的heartbeat/reconnect单项通过。manual路径进一步暴露MotionRuntimeState嵌套实例重校验的schema别名产品问题，负责人批准该模型局部配置和原已预算report_projection.py唯一构造点同步字段名，实际嵌套/线上schema序列化定向回归通过；未关闭重校验、未改全局StrictModel或线上键。相关22项其余定向回归证据保留；失败与环境限制分别记录，不以便携通过替代完整验收。

## 目标与范围

固定结构的消息、请求参数、响应数据和跨模块返回必须有明确类型。漏必填字段、错字段名、错字段类型、错误 request_type 与 payload/data 配对，应在 mypy/tsc 阶段失败。长度、数值范围、跨消息身份、时效和业务资格仍由运行时检查负责，不能声称静态类型证明了这些条件。

覆盖全部 41 种现行 Frame、额外心跳/连接通知、日志通道、已有 HTTP 接口，以及它们经过的车内 IPC、服务租约和 ROS 消息生产接口。范围是消息与接口，不是给全仓算法、数据库游标或第三方库重新建模。雷达与地图解耦、Nav2、USB、视频恢复、独立学习能力错误均另行处理；本轮不部署车端。

分支固定为 feat/message-contracts，工作区 message-contracts，从 main@678c6ef 正常分叉。地图读取热修复 PR50/7510539 保持独立；实施前正常 merge 该修复分支，或待其合入 main 后正常 merge main，不 cherry-pick，不替换功能主分支。

## 方案与取舍

采用现有 Python/Pydantic/mypy/TypeScript：每种协议的 DTO 有唯一归属；共享规范确定性生成 TS 静态类型、枚举及请求响应关联，现有运行时 decoder 和语义检查保留。不新增运行时依赖。

继续手工维护两份结构并加强字段名对照，无法约束嵌套和返回关联，不满足用户要求。改用 TS 验证库作唯一来源会反转现有依赖并增加迁移，暂不采用。生成全部运行时验证器会引入新的验证器实现，本轮只生成静态结构，运行时规则保留原 owner。

## 类型归属与边界

1. contracts 只放实际跨云车/网页的 DTO、必要嵌套、错误码、方向和 type→payload/result 关联。现有 wire 导入作为标有 //Compatible 的 facade 保留。内部执行策略、数据库对象、ROS Node 不进入该包。
2. vehicle_core 与车内 owner 定义独立 IPC DTO；有版本的 transport envelope 与无版本的业务结果是不同类型。直接函数调用返回业务类型，跨进程 codec 明确包装/解析；不能让业务读取函数依赖 socket 顺便补字段。
3. 每种固定结果由真实生产函数显式构造。不能只标注最外层返回，再用 model_validate(手写字典)、**model_dump、**asdict、宽 kwargs 或 model_copy(update=字典)绕过构造检查。模型本身静态构造能力需以真实 mypy 负例验证。
4. 请求 kind 与参数、response.request_type 与成功 data 保持关联。采用具体请求类/确定方法或精确 overload，不能用所有 kind 的 Literal 搭配所有 payload 的大 union；实际 handler 对确定联合穷尽分支。
5. 未知网络 JSON 属于解析边界，以 object/递归 JsonValue 接收并运行时收窄。真正动态的日志上下文、模块名称键及已有扩展区可使用明确 JSON 类型；数组长度/ID文本值变化不是动态字段结构。固定 settings.values、workspace data、vehicle_ui 不能继续作为 Any 字典。
6. 现有合法未知扩展字段容忍和规范化保持。未知字段、未知枚举和非法已知值分别遵循现有协议规则；不统一放宽，也不因更换模型无意收紧。旧成功回复允许省略 data、settings.result=null、intent 无 response、HTTP 204、日志无 type/v/action 等现有形状保留。

## 静态与运行时闭环

现有 CI 已有 strict mypy。增加官方 pydantic.mypy 插件与明确构造选项，覆盖 contracts 和真正的消息生产/消费模块。禁止固定消息接缝用 Any、cast、type:ignore 或伪造本项目 .pyi 影子让检查通过；三方 SDK 的原始未知数据只在适配边界解析。不能把缺 ROS stubs 的项目 producer 整包跳过。

ROS 自有 .msg/.srv 继续由 senior_interfaces 生成，不重定义 IDL。纯消息投影可在便携环境检查；Node 接线在实际 ROS 环境验证。若 SDK 类型信息不足，补明确 SDK 适配边界并如实报告未覆盖，不能只检查新 DTO 却声称实际 producer 被检查。

TS 生成器只支持当前规范实际使用的结构，不支持的结构明确失败，不退化成 any/unknown。必须区分输入、默认值与实际序列化输出；不能仅凭 JSON Schema 就推断 model_serializer 的条件省略。规范中保留必要输出元数据，真实 Python 生产输出作为跨语言消费样本。现有 transport session/epoch/seq/TTL、坐标、扫描有效期和地图身份校验不变。

## 五个交付阶段

1. 共享 DTO 与构造约束：补齐固定嵌套和请求响应配对，开启构造检查；先取得基线错误清单，按来源处理，不批量忽略。
2. 云车与网页：真实 producer/relay/consumer 使用 DTO；生成 TS 类型，收口调用者随意指定返回 generic，保留现有 decoder 语义。
3. 车内 IPC：明确 state/pose/control/navigation/map 请求返回；直接调用与 socket 使用清楚的业务结果/信封适配，不共用含糊 Requester。
4. ROS 与服务生产接口：把真实运动/定位/建图/学习、服务相机租约与既有固定公开诊断投影接入类型；只改变接口，不改算法或业务行为。
5. 完整接线与 CI：检查源规范与生成产物漂移、负向静态场景、原有运行回归和包独立安装，确认每个消息族从生产到消费完整覆盖。

共享模型命名和接口先顺序确定；之后 Python 跨端接线与 TS 生成/消费可在功能子分支并行；IPC 的 client/owner 以同一组签名顺序对接。子分支正常 merge 回 feat/message-contracts，负责人亲审实际 diff。每阶段仅运行必要检查，已有充分且代码未变的证据不例行重跑。

## 验证要求

Python 静态反例分别检查：漏 v、错字段名、错返回类型、错 kind/payload、错 request_type/data。必须检查预期文件/行和诊断类别，导入失败不能算负例成功。正向样例引用真实 producer/consumer 符号。

TS 静态反例检查：map.home 漏必填字段、调用结果当成错误响应类型、settings.group 与 values 错配；生成物变更未同步时 CI 应失败，重复生成应确定一致。

业务链路覆盖 owned-reference 地图在直接调用和 socket 入口的正确封装、真实 Agent/Hub 对错误 map.catalog data 的拒绝、settings get/apply/result、实际快照序列化到浏览器、实际地图 manifest/tile 到浏览器、日志投影到浏览器、HTTP 返回到浏览器。复用现有身份、代次、安全、扩展兼容和安装闭包回归，不新增假想故障矩阵。

更换接口必须迁移原有效夹具，不能通过 mock 主动补字段隐藏生产错误。真实 ROS、安装态、无服务跨语言和浏览器测试是不同证据，报告分别注明。没有车端部署或实测时不声称实车恢复。

## 文件预算与实施控制

当前批准完整预算192条去重路径，替代初版174–175估算；不删除文件。Task6在原14路径上获准接管原预算内2产品/2测试、额外1测试和runtime_state局部产品修复，并接管原已预算report_projection唯一构造点，最多21路径（web/package.json已有脚本足够则不改）；新增workflow、边界scanner和两份边界文档均原计划已列，不另造fixture或baseline文件。大部分是接口与测试夹具迁移，业务行为不纳入重写。精确布局在实施计划与交接manifest核对；实际触及范围扩大，先汇报新增位置与数量。

优先保留已有文件职责，不能仅为凑“类型化”拆成空壳文件。新 DTO 文件按协议和职责组织；不建立万能 registry 或自造运行时验证框架。阶段完整以真实生产/消费链路闭合为准，未完成部分在 Draft PR 明示，不用阶段 A 通过代替全量完成。
