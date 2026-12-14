# 消息契约与检查入口

Python ≥3.10 / Pydantic 2 的 `contracts/src/senior_contracts` 是跨云车和网页 DTO 的唯一来源。`wire.contract_specs()` 有 60 条记录：原 57 条加 `module.status`、`module.restart`、`module.restart.status` 三个请求，覆盖具体 Frame 及独立 heartbeat、connection、logs 和 HTTP 通道。线上协议仍为 v=1；已继承 PR51 的 snapshot `module_recovery` 和 SDP `service_run_id` 字段，不能称完全没有新增字段。这些字段为 None 时按各自的具名序列化规则省略，其他既有 required-null 字段保持不变。

固定字段由真实 producer 具名构造。请求 kind 与 payload、response.request_type 与成功 data 的配对由具体模型/判别联合约束；不能从调用者指定的泛型推断任意返回类型。数组长度、值范围、身份/代次/TTL、地图资格和权限仍由运行时 owner 检查。

## 雷达预览

车端在 `snapshot.payload.scan_points` 和 `local_observations.lidar.points` 中发送交错的米制坐标数组，如 `[1.25, -2.5, 0.5, 3.0]` 表示两个点。地图预览使用地图坐标，局部预览使用样本的 `frame`。坐标必须有限且成对，每帧最多 180 点。地图层的 `preview_count` 按点对计数。样本身份、截止时间和空帧规则不变。

车端、云端和网页同步更新，刷新已打开的控制页。雷达预览只接受扁平坐标数组。

### 实车地图分批读取

网页通过 `map.manifest` 传入 `raster_read`。首次读取或基准失配时读取全图，后续携带已经完整收到的 `base_grid_id`。车端在同一控制器和地图代次内比较基准与当前图块摘要。尺寸、原点、分辨率或栅格语义变化时重新发全图。续传携带首次回包的 `read_id`、`base_grid_id` 和上一批的结束索引作为 `offset`。读完或中止时发送 `read_id` 和 `release=true`，释放请求按普通 JSON 应答。

二进制 WebSocket 消息以 ASCII `MVG1` 开始，接两个大端 uint32，分别为 JSON 响应头字节数和本批结束图块索引（不含）。UTF-8 响应头内的 `data.raster_batch` 标识读取、地图代次、基准和起始索引。随后按行优先顺序重复大端 uint32 图块索引及 int8 栅格。每块 32×32，边缘按剩余宽高紧密排列。整帧沿用 64 KiB 上限。网页逐批绘制，异常中断时恢复最近完整版本。导航目标和返航使用地图身份、参考修订与地图代次核对，不等待网页收齐图块，也不要求栅格版本相同。图外目标可提交，规划结果由 Nav2 返回。

## 控制页相对转角

`snapshot.payload.vehicle_ui.vehicle_telemetry.imu_yaw` 是可省略、可空的显示字段。对象中的 `rad` 是有符号累计弧度，`stamp_ns` 是最近接纳的陀螺仪采样时刻，以十进制正整数字符串保留纳秒精度。该时间戳独立于四元数姿态和扫描区间。重复上报同一来源与时间戳不会延长读数有效期。

旧消息省略该键，转发时保持省略。新消息用 `null` 表示不可用，数值 0 表示真实零转角。新字段不改变 schema 版本和雷达样本序号。上线次序见[车辆部署](../operations/vehicle-deploy.md)。

## 生成与跨语言消费

`tools/export_message_contracts.py` 仅从规范 registry 确定性生成 `web/src/api/generated/messages.ts`；不支持的 schema 明确失败，不退化成 any/unknown。`npm --prefix web run contracts:check` 检查漂移，`npm --prefix web run typecheck` 检查专用 TS 负例：map.home 漏 revision、task.get 错当 tile、settings.group/values 错配以及调用者 generic 扩宽。

`web/src/api/messageContracts.test.ts` 调用真实 Python exporter，通过实际 RobotClient/API 消费 snapshot、manifest、tile、日志 query/download、HTTP listRobots，并核对 source_root / 实际源位置。当前生成文件来自同主工作区的 canonical60；网页具体请求/结果关联与 module recovery 类型和枚举均从规范 registry/schema 派生。CI 将 `MESSAGE_CONTRACTS_PYTHON` 指向当前 checkout 的 `.venv/bin/python`。

## Python 检查

在已有冻结依赖环境，从仓库根目录运行：

```sh
python tools/check_message_types.py
python tools/check_message_types.py --mode portable
python tools/check_message_boundaries.py
```

默认 typing runner 使用真实 mypy：原五组负例检查漏 v、错字段、错返回、错 request payload、错 response data，另在原 fixture 中检查 `RuntimeReports.publish(object())` 的 arg-type；每条匹配文件/行/code，额外错误和环境错误均失败。正例调用实际 `RuntimeReports.publish` 并返回 `LatestSnapshot[MotionRuntimeState]`。导入模块保留类型签名，不能把这个 fixture 当作 SDK 或 Node 运行证明。

`portable` 只检查具名的 29 个目标。完整 ROS 检查是另一个命令：

```sh
source /opt/ros/humble/setup.bash
source /tmp/contracts-ros-install/local_setup.bash
.venv/bin/python tools/check_message_types.py --mode ros-sdk --ros-install /tmp/contracts-ros-install
.venv/bin/python tools/check_message_types.py --mode ros-owners
```

原 42 个显式 owner 和 29 个便携目标保留在 `tools/check_message_types.py`；当前增加 24 个真实 callee，完整检查合计 42 + 24 = 66 个目标；新增中立历史与几何契约前的22 callee/64目标仅作为历史检查点保留。每次先验证所有显式目标解析到本 checkout，再记录实际 mypy argv 和 verbose BuildSource。`--no-namespace-packages` 避免把 ROS launch 资源目录当成 Python 包；SDK Node 与新增 callee 都仍是显式文件目标。`--follow-imports=silent` 不排除显式目标；导入闭包不等于全部导入模块都被严格检查。scanner 只辅助发现语法逃逸。

## 实际状态与历史证据（2026-12-01）

功能主分支 `feat/message-contracts` 当前 HEAD 为 `2c6a167e5c4de1af9d6328237627edbd017f76f9`，另有本轮未提交闭环与测试迁移。此前已正常合并 PR51，历史 merge 提交 `5c29de865dbe9ad65e7e55bd0e7d2b4e38c38f73`（父提交 `fe539194e309b696849e0bd7f885297fdf567d8f`、`85ab4f93d0b3667ba704625669b8c5acccfb07a5`）。209 个文件是该 5c29de8 历史检查点相对 `origin/main` 的计数；当前工作树相对 `origin/main` 去重为233文件（git diff加untracked，已包含settings测试路径），不需等待其测试完成再计数。下文192条为历史预算，不作为当前文件数或当前预算。

历史 5c29de8 合并接缝验证在同一主工作区完成：本机 64 个显式 strict 目标零错误，管理/契约相关 30 个 source files strict 零错误，原五组负例六条诊断精确匹配；web 两组定向共 17 项通过，typecheck、build、canonical60 生成及漂移检查通过。最终 boundary 辅助审计为 43 个文件、42 个 operation candidates、0 错误。它只补充语法边界检查，不替代 strict 或真实 SDK 验证；这些是合并解析期间报告，不声称在合并提交后重新运行。

真实 wheel→ReferencePose→motion/scan consumers 已接通，历史 history 字典兼容不复制生产 DTO、不补 sequence/receipt。RuntimeReports 具体 DTO 槽、deadline/trace、SCF3 实际 native gate、地图 archive/CAS 等回归保留。PR51 已正常合入，首次 source=None 绑定后新 scan 的授权租约接缝回归已通过；不再列为待合入失败，也不据此声称全部功能通过。

PRE-MERGE `fe539194e309b696849e0bd7f885297fdf567d8f` 已在真实车端完成 SDK 探针与完整 64 显式 strict 目标检查：24 个准确 SDK 模块来源/分发/py.typed 已记录（均无 py.typed），26msg/8srv 源码与安装 share 同源逐字节一致，34 类真实 typesupport 加载通过，真实生成的 DriveExecutionFeedback 序列化/反序列化字段和类型往返通过，64 目标零诊断。项目 strict、24 个精确外部模块及三处 SDK Node 继承 misc 有限例外保持不变，不设 baseline、不自造 SDK stub。该证据只属于 PRE-MERGE SHA，不能替代 `5c29de8` 的 Humble CI 或实车功能验收；没有部署或启动 Node/真实行为。

`5c29de8` 的 Backend run `46596971648` 已在完整 186 source mypy 检查中因可选 Launch SDK 顶层静态导入报两条 attr-defined；Humble run `46596971744` 已在 Prepare 的 rosdep 未初始化处失败，尚未创建 venv 或生成消息，后续缺失为派生错误。本次将顶层类改为原运行边界内的 importlib 加载，并在 rosdep install 前有条件 init 和执行 update，严格失败与 artifact 保留；这是5c29de8的历史失败及当时修复状态；后续2c6a167已经越过这两处阻碍，当前状态见下段。


2c6a167 的 Backend 完整186 source mypy通过，后续pytest有145项失败，主要是旧fixture待固定DTO迁移；不能据此宣称后端全绿。Humble已越过rosdep旧阻碍，但git dubious ownership阻断IDL生成链；该次64目标strict通过不等于同源IDL/真实SDK/typesupport链通过。当前工作树使用局部git -c safe.directory修复该调用；新66目标、本机中立契约验证和fixture迁移仍待新Linux CI，本机未运行真实Humble。

目前已收到的迁移验证应分开记录：218 passed、1 skipped、1 mac peer failure；另11文件118 passed、3 failed，随后只复验其中2个原失败场景并得到2 passed。不能将批次与复验机械相加称为全套通过；设置单文件既有62场景通过，原参数矩阵保留；该结果与其他批次分别记录，未将其相加称全套CI通过。新中立契约本机证据为66条实际BuildSource strict零错误、五组8条精确负例、boundary46文件/42候选/0错误、定向12项及独立安装无服务检查通过，均属于2c6a167加未提交diff；原SDK有限例外未扩大。

真实车端完整报告：`/Users/zhangshunjun/Library/Application Support/orca/chat-scratch/934a62ed7002519486fecffc1bc37b38/pr52-fe539194-car-16e7ba8f/REPORT.md`。合并各组报告与最终 boundary 原始输出位置见 [消息类型边界](../architecture/message-contract-boundaries.md#当前合并检查点与证据2026-12-01)。

以下为较早 Task6/Task5 时点记录，不能当作本轮最终结果或允许错误 baseline。旧车端完整诊断/raw/哈希未恢复，仅原始回包和 64 条 partial 片段可复核；本轮没有重造旧 360 JSON，没有重跑旧 SHA 车端。

Task6 本机定向验证：共享 fixture 六条诊断精确匹配，182 个 manager/core/cloud/contracts 文件通过，29 个 portable 目标通过；完整42目标在本轮初次实际执行仍失败，359条诊断/13文件。后续局部别名bug修复只补查受影响双文件及原精确fixture，不将这个计数冒称最终源码重跑结果；Task5 的同计数、391 诊断和 61pass1fail 是各自历史时点，不能混作当前证据。新增 CI 不忽略历史诊断、不设置 continue-on-error、不采用受控 baseline；该历史检查点的完整功能当时保持 Draft，不据此判断当前 PR 状态。

受影响既有回归先有22项通过。真实manual全链路首次失败于旧夹具把IpcClient直接交给IpcState（原第321/342行），负责人随后单独批准迁移此测试文件、总预算192。真实socket transport现包裹LocalClient，服务端走typed_handler/CommandNode.manual，状态callback具名构造StateReply；同helper影响的heartbeat/reconnect原场景补跑1项通过，原代次/时效/急停/回放/输出断言值不变，仅DTO属性访问替代旧字典索引。

manual全链路进一步暴露并修复真实产品问题：MotionRuntimeState.schema_version使用schema别名，继承的实例重校验不接受内部字段名，具名StateReply嵌入真实motion_runtime实例时报schema缺失/schema_version多余。负责人额外批准vehicle_core/runtime_state.py局部populate_by_name=True配置（兼容声明的Pydantic≥2.8）及既有report_projection.py唯一具名构造同步为schema_version=1，保持全局StrictModel与线上schema键。实际LocalClient/StateReply嵌套实例和序列化仅有schema的回归已通过；没有dump/字典重验证绕过、关闭重校验或宽构造。原失败及官方插件对schema=的call-arg证据保留。

Ubuntu22.04/Humble job 使用系统 Python3.10 的 system-site-packages venv 和真实 ROS SDK，由本 checkout 的 `senior_interfaces` CMake/IDL 生成 26msg/8srv，导入每个生成类的真实 typesupport 并记录路径、源 SHA、IDL 哈希、SDK 包版本。缺 SDK、生成失败或 strict mypy 失败都保留 job 失败；诊断 artifact 总是上传。旧 SHA 的真实车端结果是 360 条诊断，不代表当前源码；后续 PRE-MERGE fe539194 的真实 SDK/64 strict 已通过，但后续2c6a167的IDL链仍受Git ownership阻碍，当前局部修复与新66目标待新Linux CI如上，仍不声称ROS全绿或实车功能通过。

Backend 保留原 `checks (3.10)` 名称、原后端测试、11 个包构建、独立 manager base/agent 和 cloud 安装闭包。`verify_batch_one_install.py` 在原已安装包检查中核对 `senior_contracts` 的 site-packages 来源及发行包的 `py.typed` 文件，不靠源码 editable 导入证明轮子内容。

## 2026-12-01 perception 中立接口闭环

位姿历史的唯一 ReferencePose、PoseHistory 及原历史字典读取函数归 vehicle_core.pose_history；estimation.reference_messages 的显式 Compatible re-export 保持旧导入为同一个类/函数。算法、准入、融合及估计诊断投影继续由 estimation 持有，感知不反向导入 control/estimation（含 TYPE_CHECKING）。ReferencePose 的 strict/finite 配置、原实例与 SampleTime 身份、旧字典的完整时间字段和 SampleTime 校验不变。

collision/scan_gap 只读取 PerceptionGeometry 的 length、width、sensor_error。SensorAccessPorts 只提供 get_body_frame/get_dimensions 两个延迟读取端口，组装仍在 MotionCoreOutput，缓存 key、原始/避障缓存与学习时序不变。未改 ROS IDL、package.xml、Python 包依赖配置或运行算法。

静态显式 owner 从64增至66（新增中立历史与几何契约），原SDK例外不扩；两条新增精确负例检查缺 sensor_error 和 body_frame getter 返回 int。独立安装检查使用 verify_batch_one_install.py --perception-history-only，只检查已安装模块来源、感知导入隔离与旧 facade 身份，不启动 Node/IPC/服务。leaf wheel 的既有依赖声明不完整仍是独立限制，本入口不能证明仅安装单个 leaf 就有完整依赖闭包。验证证据和环境限制见本次计划记录；本机结果不代表真实 Humble 或实车通过。
