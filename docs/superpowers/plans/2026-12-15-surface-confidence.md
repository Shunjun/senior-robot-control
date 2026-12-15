# 局部表面置信度 Implementation Plan

> **For agentic workers:** Use superpowers:executing-plans to implement this plan task-by-task.

**Spec** [已确认设计](../specs/2026-12-15-surface-confidence.md)，配合 [运动设计](../specs/2026-11-12-vehicle-motion-redesign.md) 和 [原自适应表面计划](2026-12-15-adaptive-surfaces.md)。

基线 07ca6aae，沿用 feat/adaptive-surfaces。C++17，ROS 2 Humble。下列路径相对 minimal_vehicle/native。先只读核对，后续按依赖顺序实施，避免对同一份证据状态并发修改。基准数据整理可与原生回归并行。

- [ ] 1. 在 cell_evidence.cpp 的 observe_surface、邻格关联和 stage_crossings 之间统一同一局部位置的得分。建议用半分整数表示 0 至 10，创建阈值 6、撤销阈值 2。分开当前扫描和之前漏掉的扫描，归零后不能借旧票。复用 tests/grid_surface_test.cpp 的 4.012/4.028 米交替命中，核对第三次确认、墙厚和未命中衰减。
- [ ] 2. 在 free_evidence.cpp/.hpp 分离当前实测穿越与普通空闲推断，墙面撤销不经过旧累计门槛。保留真实端点超出保护范围、同圈命中优先、局部撤销及稳定支撑绑定。复用 tests/cell_evidence_test.cpp、tests/free_evidence_test.cpp 验证连续穿越及重建，不影响其他区域。
- [ ] 3. 核对 cell_evidence.cpp 的运行态、humble/stable_slam.cpp 观测语义和 humble/fixture.py。显式区分新旧写图，兼容代码标 //Compatible。验证恢复下一圈，避免重放已写入的分数，切换地图不带入旧候选。
- [ ] 4. 按 CMakeLists.txt 源集运行相关原生测试及 ASan/UBSan，检查 git diff --check。在仓库根用 python3 minimal_vehicle/native/tests/run_adaptive_benchmark.py --help 核对参数后以 07ca6aae 为基线交错比较，报告 CPU、墙厚、覆盖和提交数。明确区分合成基准与实车。
