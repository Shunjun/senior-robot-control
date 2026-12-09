# Stage 3：当前地图清空

基线为 `feat/vehicle-data-store` / `eee638ba`。保留 Stage 1/2 已有未提交工作和负责人计划；未建分支、提交、推送、联网、SSH、启动开发服务或操作实车。

## 实现与兼容

- 沿用已审阅的 MapCatalog 原位交互：仅当前地图提供独立清空确认，取消不写入，名称和 ID 保留，删除文案明确从列表移除、历史保留。生产代码没有离线预览 fixture、假数据或假延迟。
- 重用已有 `MapClearRequest`、`MapClearSuccess`、relay 路由和 generated types。`MapClearBody` 继承 `OpenBody`，会保留 Web 发送的 `expected_generation`；车端在 Mapping 内要求其为整数且等于当前 selection generation，并校验当前 map ID 与 reference revision。公共合同及旧 dispatcher 均未修改。
- 通过已有 vehicle UI capabilities 声明 `map.clear.v1`。Controller 和 API 均检查车端声明及现有连接/可用状态；旧车不会收到新版清空请求。原有 legacy MapManager 分支保持原行为。未增加时间或运动准入。
- Mapping 在既有锁和 operation ID/完整 body 指纹去重下调用已有 `MapStorage.clear`，在同一事务内推进 map generation 和 selection generation、清除当前 checkpoint 指针、保留历史字节与回执。旧 stock/fixed 写入仍由既有 generation 检查拒绝。
- 事务提交后同步撤销旧 SLAM 发布者、栅格、pose 和 pinned raster reads，然后关闭旧会话，再以 `start(None)` 启动干净会话。旧事件最多唤醒当前会话，不读取旧 session 的 latest 或 checkpoint。
- 清空结果一旦回到 Web，或目录观察到 selection generation 改变，立即使对应 map ID 的显示缓存失效；hook 创建新的读取 scope，因此读取失败也不会回退显示旧栅格。终态 operation query 会再次失效，覆盖异步 accepted/running 回执。snapshot 自身的代次切换继续沿用原有 scope 隔离。
- 确认弹层保留打开时的回调及选图代次，避免目录轮询悄悄改变用户确认的目标。后端始终以当前代次和目标为最终边界。

## 失败边界

清空的持久回执先写 `unavailable`，只有旧会话关闭、全新会话启动后才按 operation ID、指纹、代次 CAS 改为成功。事务提交后的启动失败、关闭异常或进程中断都不会恢复旧 checkpoint，也不会被查询为成功；重发同一 operation ID 返回已有结果，不再次清空。

旧 close 异常时保留待关闭句柄，禁止任何后续 mutation 启动新 owner，退出时尝试释放。新 start 异常时由既有 SlamIO.start 清理候选会话，同时 Mapping 保守封锁后续 mutation，覆盖候选清理也失败且没有返回句柄的情况；恢复操作需要重启车端进程。这里验证了发布撤销与禁止第二次启动，未在真实 ROS 进程中故障注入 kill/close。

新增的两个最窄路径扩展已在修改前向负责人任务记录说明：`minimal_vehicle/map_storage.py` 增加上述回执完成 CAS（否则原子 clear 的成功回执会掩盖后续启动失败），`web/src/api/vehicleState.ts` 增加能力联合与解码白名单（否则新能力无法进入 Controller）。未修改 Stage 2 部署。

## 验证证据

使用已有本地环境，无安装依赖：

```sh
PYTHONPATH=contracts/src:minimal_vehicle/tests /tmp/minimal-ci-check/bin/python -m unittest test_mapping test_database test_telemetry_settings test_agent
```

结果：30 项，29 通过，1 跳过；包含 loopback WebSocket Agent fixture。关闭/启动故障测试的异常日志是预期注入，最终 exit code 为 0。

覆盖真实 SQLite 与 SLAM fixture 的同 ID/名称保留、旧栅格和定位消失、Pinned read 失效、迟到旧样本、重启后无恢复数据的新启动、stock/fixed 陈旧写拒绝、历史 BLOB/软删除保留、并发重复请求、指纹冲突、错误目标/缺失及布尔代次拒绝、持久失败回执及关闭异常隔离。

Web 复用四个现有测试文件 `mapping.test.tsx`、`map.test.tsx`、`tasks.test.tsx`、`vehicleState.test.ts`：118 项全部通过。新增断言覆盖真实 Controller/API 的 `map.clear` body、取消不写入、旧车 API 拒发、原位确认/同 ID、现有 busy 禁用、同 ID 清除旧缓存且读取失败不回退。测试使用 jsdom，不启动 HTTP 服务。

本机临时将已有主仓库 node_modules 链接到 web，因其 Vite 配置临时输出目录不在当前可写树内，采用 `/tmp/vehicle-stage3-vitest.config.mjs`（仅配置当前 web root、jsdom、原测试 include、restoreMocks 和独立 cacheDir）运行相同测试；结束移除临时链接。命令如下：

```sh
MESSAGE_CONTRACTS_PYTHON=/tmp/minimal-ci-check/bin/python PYTHONPATH=contracts/src web/node_modules/.bin/vitest run --config /tmp/vehicle-stage3-vitest.config.mjs src/features/mapping/mapping.test.tsx src/features/map/map.test.tsx src/features/tasks/tasks.test.tsx src/api/vehicleState.test.ts
web/node_modules/.bin/tsc --noEmit -p web/tsconfig.json
PYTHONPATH=contracts/src /tmp/minimal-ci-check/bin/python tools/export_message_contracts.py --check
git diff --check
```

类型检查、62 个合同 source specifications 一致性检查及 diff 检查均通过。原始日志保存在本轮 chat scratch 的 `stage3-backend.log` 和 `stage3-web.log`。

本机无 `/opt/ros/humble`；真实 Humble 集成项按已有条件跳过。未验证实车、真实 ROS SLAM 清空、生产部署或历史恢复 UI；这些没有通过 fixture 冒充完成。

## 负责人后续验证

复用既有 Humble 集成场景，在恢复旧检查点后暂停合成扫描，发出实际
`map.clear`，确认地图引用、名称保留，新代次无当前检查点和定位、旧图仍在
数据库。重新送入扫描后同一地图引用生成新代次栅格，再用正式删除操作验证
列表和当前选图清除。Ubuntu 22.04 / Python 3.10.12 / Humble 实际
`slam_toolbox` 通过 1 项该场景，未接硬件。Linux 同轮运行隔离部署和 control-dir
CLI 两套测试，pytest 报告 102 passed。Parallels 外层命令最终返回 1，未把它作为
实车、生产 systemd 或 Docker 的验证凭据。Humble 日志有启动阶段 DDS 队列和
雷达范围配置警告，不影响本场景的断言通过。

符合项目版本约束的现有 Python 3.10 依赖补齐检查路径后，Backend 同口径
mypy 检查 191 个文件无错误。全仓 Ruff check / format 和 git diff --check 通过。
