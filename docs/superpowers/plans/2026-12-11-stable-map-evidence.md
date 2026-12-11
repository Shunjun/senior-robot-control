# 稳定墙面与无回波空闲实现计划

> **For agentic workers:** Use the existing Orca mapping worktree and follow the two tasks in order. The coordinator reviews the patch and the recorded evidence before proceeding.

**Goal.** 静止长墙能提交占据格。新的真实回波能撤销其后方由无回波推定的空闲，保留已确认的空闲和其他有效贡献。

**Architecture.** 在 C++ 固定栅格里维护占据记录索引，用同一事务更新查询索引与栅格。沿用现有锚坐标和提交边界，保存真实回波、推定空闲和旧存档未知来源的区别。

**Tech stack.** C++17、ROS 2 Humble、slam_toolbox 2.6.10、现有 SQLite 地图文件引用和 Python checkpoint 收据。

## 约束

- 使用 `fix/map-geometry-profile` 及现有 PR。保留 main 的连续三帧、5 米无回波规则，以及原有几何判定、发布协议和控制行为。
- 无回波资格与障碍物清除走各自原有规则，后续单次真实回波撤销的范围仅限被遮住的推定空闲。
- 保留 v1 存档及其原始栅格校验能力，旧版已混合的空闲用未分类来源表示。保留真实回波的原有空闲判定。
- 保持锚修正、撤销和保存的原子边界。移动后的光束不能只通过扫描数组下标关联。

## 审查重点

- 大块空白中的首条墙及已有墙查询。
- 移动物体与静墙同时存在时的占据归属。
- 真实回波与无回波重叠时的贡献。
- 平移、转向及图锚重投之后的射线遮挡。
- 新旧 checkpoint 还原，以及失败提交后重试。

## 第一阶段：稳定长墙

- [x] 在 `native/fixed_raster.cpp` 的现有提交内维护稀疏占据索引。保持半开查询边界及超过现有候选上限时的歧义语义。
- [x] 在现有栅格及稳定证据测试复现长框首次建墙，确认已有墙可重新找到，移动物体无法固化。
- [x] 复用 `native/humble/fixture.py` 的隔离 ROS 入口。另用满足现有帧间隔的扫描验证静止长墙像素为 100，移动物体场景保持通过。用固定记录、扩大空白范围的查询做性能对照。

## 第二阶段：区分空闲证据与撤销

- [x] 在 `native/free_evidence.*` 保留两种资格来源，在 `native/stable_evidence.*` 与固定栅格事务内同步维护其贡献。以锚下的射线几何确定遮挡，只撤销新回波之后的受遮推定贡献；其有效贡献为零时恢复未知。
- [x] 在原生 checkpoint 及 `minimal_vehicle/stable_checkpoint.py` 对接来源保存。保留旧版配对校验及兼容导入，将旧聚合记录保留为未分类来源。
- [x] 复用原生稳定证据、存档以及 Humble 测试，验证三帧后前段空闲，受遮尾段恢复未知，真实空闲和其他有效贡献继续存在，重投和重启不复活已撤销贡献。
- [x] 用同一回放输入及构建参数比较查询成本、整帧 CPU、P50/P95 和峰值内存。记录真实 SDK 和实车数据的覆盖区别。

已在隔离 Ubuntu ARM64 和真实 ROS 2 Humble SDK 上完成合成场景回放。实车部署和资源测量待安排。
