# 实车 live 建图启动修复计划

**Goal:** 实车仅配置 `navigation_parameters` 时，网页新建和加载目录地图进入现有 live 建图链，并保留旧图匹配与定位校准。

**Architecture:** 服务监督入口负责启动 composition，生成 planner/global 与 adapter/local 共用的 overlay、nonce、host boot 和各自 permit，直到子进程全部退出才清理。导航参数准备负责将默认 BT/lattice 解析到安装态 package share，保留自定义绝对资源及按配置来源解析自定义相对资源。无导航参数仍走手动路径；显式外部静态 owner 继续要求真实交接句柄。

**Tech Stack:** 现有 Python/asyncio、PyYAML、ament package index、pytest、ROS 2 Humble/Nav2；不新增依赖。

**Design inputs:** [运动设计](../specs/2026-11-12-vehicle-motion-redesign.md)、[共享障碍层设计](../specs/2026-11-25-shared-obstacle-layers-design.md)及用户 2026-11-29 确认。旧 static 仿真和外部 owner 设计不构成目录地图必须 static 的要求。

### Task 1：修复实车启动契约

**Files:** `ros2/src/senior_robot/senior_robot/service_runtime.py`、`tests/unit/test_motion_launch_profile.py`。

- [x] 增强既有 hardware supervision 测试，读取实际 YAML 验证 live、两角色共享身份/overlay、独立 permit 和目录生命周期。
- [x] 将 Linux `/proc` boot-id 读取置于可替代边界，便携测试只替换该读取，不声称 Linux 平台通过。
- [x] 无外部 reference 时生成 live；保留无参数手动路径及显式外部 static owner 保护。

### Task 2：补齐两个参数消费者的资源路径

**Files:** `ros2/src/senior_navigation/senior_navigation/parameters.py`、上述测试及 `tests/unit/test_simulation_reference.py`。

- [x] 默认两类 BT 配置及 planner lattice 从安装态 package share 解析，DedicatedController 直接读取 overlay 时不再依赖 cwd。
- [x] 从非项目 cwd 验证模拟安装树、自定义绝对/相对资源保留及契约不丢失；仿真既有测试显式传入测试资源树。
- [x] 复用现有手动、static 外部 owner、handoff、map runtime/catalog 校准回归；Linux-only 仿真 owner 测试在无 `/proc` 平台明确跳过。

### Task 3：部署与验收

**Files:** `docs/operations/vehicle-deploy.md`、本计划。

- [x] 修正导航两字段同时必需的旧说明，给出 config 合并片段、容器安装路径、重建和重启步骤。
- [ ] 负责人审核实际 diff 后统一提交/推送；本任务不提交、不启动服务或 ROS 驱动。
- [ ] Linux/Humble 安装态插件、DDS 和整车验收：新图首次真实 SLAM 提交/保存，旧图匹配/校准，持续更新与显示。

不修改算法、档格式、运动资格或校准，不编造缺失的 `geometry_profile`。便携 Python 回归不代表上述现场验收通过。

2026-11-29 本地验证：基线 `origin/main@8648b28`，`fix/live-mapping-startup` 未提交；上述两测试文件、`test_mapping_runtime.py`、`test_catalog.py` 与 `test_docker_start_helper.py` 合跑 28 passed / 12 skipped（Linux-only owner/peer 凭据），Ruff check、format check、diff check 通过。临时恢复旧 static 赋值后，真实 overlay 测试以 `static != live` 失败，随后恢复修复并重跑该测试文件 8 passed。未启动 ROS/驱动，安装态和整车仍未验收。
