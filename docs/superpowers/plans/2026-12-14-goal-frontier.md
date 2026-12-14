# 图外目标前沿导航实施计划

**目标** 在同一次导航任务内用可通行的前沿点逐段接近图外目标。

**架构** 纯几何筛选读取不可变栅格。Nav2 负责规划和控制，Navigation 持有原目标与任务身份。前沿不产生独立用户任务。

**技术栈** Python、NumPy、ROS 2 Humble、Nav2 Smac Lattice 与 NavigateToPose。

**设计** [图外目标的前沿导航](../specs/2026-12-14-goal-frontier.md)

## 1 只读审查与接口

- [ ] 核对 minimal_vehicle/raster.py、mapping.py、navigation.py 和 nav2.py 的地图代次、位姿、坐标系、规划接口与撤权。核查距离索引的数据来源和共享成本，列出候选测试及现有回归位置。
- [ ] 确认候选与路径评分接口，区分地图身份变化、普通地图增长及任务终止。记录每项限制的依据和恢复方式。

## 2 候选与路径

- [ ] 可并行审查纯几何和 ROS 接口。新增 minimal_vehicle/frontier.py 与 tests/test_frontier.py，先复现窄通道及图边界场景，再实现带旋转原点的格心转换、宽度和车身定向检查，按需筛选并量化开销。
- [ ] 在 minimal_vehicle/nav2.py 及 tests/test_nav2.py 中先验证规划请求不授权速度，再接入 ComputePathToPose，复用同一导航会话，核对候选终点、路径和取消语义。不要把规划失败当成成功。

## 3 任务推进与验收

- [ ] 依赖前两项，在 minimal_vehicle/navigation.py 和 tests/test_navigation.py 验证旧代码直发图外目标的缺口，接入最新地图、候选重选、最终目标切换及防重复。先撤权再取消，隔离迟到结果，保持原任务生命周期。
- [ ] 运行 python -m pytest minimal_vehicle/tests/test_frontier.py minimal_vehicle/tests/test_navigation.py minimal_vehicle/tests/test_nav2.py minimal_vehicle/tests/test_drive.py，核查图内导航和安全回归。运行 Ruff 及 git diff --check，记录代码版本、耗时、跳过项。真实 Nav2 规划与实车运动分开报告，未经指令不动车。
