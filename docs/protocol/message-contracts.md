# 消息契约与检查入口

Python ≥3.10 / Pydantic 2 的 `contracts/src/senior_contracts` 是跨云车和网页 DTO 的唯一来源。`wire.contract_specs()` 有 57 条记录，覆盖既有 41 种 Frame，以及独立 heartbeat、connection、logs 和 HTTP 通道。线上协议仍为 v=1，没有新增线上字段。

固定字段由真实 producer 具名构造。请求 kind 与 payload、response.request_type 与成功 data 的配对由具体模型/判别联合约束；不能从调用者指定的泛型推断任意返回类型。数组长度、值范围、身份/代次/TTL、地图资格和权限仍由运行时 owner 检查。

## 生成与跨语言消费

`tools/export_message_contracts.py` 仅从规范 registry 确定性生成 `web/src/api/generated/messages.ts`；不支持的 schema 明确失败，不退化成 any/unknown。`npm --prefix web run contracts:check` 检查漂移，`npm --prefix web run typecheck` 检查专用 TS 负例：map.home 漏 revision、task.get 错当 tile、settings.group/values 错配以及调用者 generic 扩宽。

`web/src/api/messageContracts.test.ts` 调用真实 Python exporter，通过实际 RobotClient/API 消费 snapshot、manifest、tile、日志 query/download、HTTP listRobots，并核对 source_root / 实际源位置。最终样本由原网页任务维护；Task6 只接 CI 入口，不复制网页任务的未提交代码。CI 将 `MESSAGE_CONTRACTS_PYTHON` 指向当前 checkout 的 `.venv/bin/python`。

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

完整 42 个显式目标和 29 个便携目标保存在 `tools/check_message_types.py`，每次先验证所有显式目标解析到本 checkout，再记录实际 mypy argv 和 verbose BuildSource。`--follow-imports=silent` 不排除显式目标；导入闭包不等于全部导入模块都被严格检查。scanner 只辅助发现语法逃逸，不能代替这两个 mypy 检查。

## 实际状态（2026-12-01）

Task6 本机定向验证：共享 fixture 六条诊断精确匹配，182 个 manager/core/cloud/contracts 文件通过，29 个 portable 目标通过；完整42目标在本轮初次实际执行仍失败，359条诊断/13文件。后续局部别名bug修复只补查受影响双文件及原精确fixture，不将这个计数冒称最终源码重跑结果；Task5 的同计数、391 诊断和 61pass1fail 是各自历史时点，不能混作当前证据。新增 CI 不忽略历史诊断、不设置 continue-on-error、不采用受控 baseline；完整功能保持 Draft。

受影响既有回归先有22项通过。真实manual全链路首次失败于旧夹具把IpcClient直接交给IpcState（原第321/342行），负责人随后单独批准迁移此测试文件、总预算192。真实socket transport现包裹LocalClient，服务端走typed_handler/CommandNode.manual，状态callback具名构造StateReply；同helper影响的heartbeat/reconnect原场景补跑1项通过，原代次/时效/急停/回放/输出断言值不变，仅DTO属性访问替代旧字典索引。

manual全链路进一步暴露并修复真实产品问题：MotionRuntimeState.schema_version使用schema别名，继承的实例重校验不接受内部字段名，具名StateReply嵌入真实motion_runtime实例时报schema缺失/schema_version多余。负责人额外批准vehicle_core/runtime_state.py局部populate_by_name=True配置（兼容声明的Pydantic≥2.8）及既有report_projection.py唯一具名构造同步为schema_version=1，保持全局StrictModel与线上schema键。实际LocalClient/StateReply嵌套实例和序列化仅有schema的回归已通过；没有dump/字典重验证绕过、关闭重校验或宽构造。原失败及官方插件对schema=的call-arg证据保留。

Ubuntu22.04/Humble job 使用系统 Python3.10 的 system-site-packages venv 和真实 ROS SDK，由本 checkout 的 `senior_interfaces` CMake/IDL 生成 26msg/8srv，导入每个生成类的真实 typesupport 并记录路径、源 SHA、IDL 哈希、SDK 包版本。缺 SDK、生成失败或 strict mypy 失败都保留 job 失败；诊断 artifact 总是上传。该 Linux job 尚未在本机执行，不声称 ROS 全绿或实车通过。

Backend 保留原 `checks (3.10)` 名称、原后端测试、11 个包构建、独立 manager base/agent 和 cloud 安装闭包。`verify_batch_one_install.py` 在原已安装包检查中核对 `senior_contracts` 的 site-packages 来源及发行包的 `py.typed` 文件，不靠源码 editable 导入证明轮子内容。
