# 深度地形与二维导航 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在不向 Nav2 传点云的前提下补充地形感知，离线验证规则和复杂度。

**Architecture:** C++ 局部高程窗口供逐束雷达判断与地形观测共用。持久图层分离，导航消费融合二维结果。

**Tech Stack:** C++17、ROS 2 Humble、Python、Nav2。

**Spec:** docs/superpowers/specs/2026-12-21-depth-terrain.md

## Global Constraints

3 cm 栅格、5 m 局部半径、共用 0.03 m 落差参数、双层各 4 bit。车端暂不可用。先审查候选用例与限制，冻结接口后 A、B 分工作区并行，C 依赖 A，D 依赖 A/B/C，E 合版复核。文件位置按 7b14c590 预查，细分实施范围待只读审查。

## Review Focus

核对长坡弱观测、跌落边界背面、旧锚错位、地面回波误清及瞬时动态物体残留。每项在所属阶段验证。

### A 局部地形

- [ ] 在 minimal_vehicle/native/tests 下以选定离线场景复现坡面、突变和缺测。先记录基线。
- [ ] 在 minimal_vehicle/native 下实现滚动高程窗口和局部表面估计，由 humble/vehicle_telemetry_node.cpp 核对采集时间和安装 TF，构建入口为 humble/CMakeLists.txt。以时间戳和局部坐标查询支撑面、净空、误差及观测有效性。
- [ ] 比较固定邻域拟合与跨边界误差，核对真正落差只标边缘。以原生回放确认并提交。

### B 双层编码

- [ ] 从 minimal_vehicle/tests/test_raster.py 和 test_observation_checkpoint.py 核实旧五态、边块、恢复及校验语义。先验证原读方对高位的处理。
- [ ] 在 minimal_vehicle/raster.py、stable_checkpoint.py 及 native/stable_checkpoint.cpp 区分逻辑图层和序列化。合成 (depth << 4) | lidar，恢复时分别掩码。检查哈希、快照绑定和网页解码，不把打包字节直接当占用值。
- [ ] 运行 python -m pytest minimal_vehicle/tests/test_{raster,observation_checkpoint}.py，核对回读和换图后提交。

### C 逐束姿态与证据

- [ ] 复用 minimal_vehicle/native/humble/lidar_ekf_test.cpp 和 native/tests/cell_evidence_test.cpp，先记录长坡及坡顶输入的行为。
- [ ] 核对 humble/sweep_fusion.hpp、sweep_geometry.hpp、humble/stable_slam.cpp 的匹配和回放顺序。用 A 的面信息生成逐束用途与有效区间，按采集时刻转换，确保无效命中不会转成空闲。验证重放能复用当时的判定。
- [ ] 跑两组原生回归，比较跨帧历史和失效后结果并提交。

### D 合并与导航

- [ ] 在 minimal_vehicle/tests/test_{cell_pipeline,nav2,navigation}.py 中核对危险边界、同面纠正及真实障碍优先。
- [ ] 沿 minimal_vehicle/nav2_map.py、frontier.py、ros2/src/senior_navigation/senior_navigation/parameters.py 和 src/current_scan_layer.cpp 核对持久和实时二维输入。同步修订，移除旧临时贡献，确保禁行边界不成为定位特征。
- [ ] 运行对应 pytest，记录缺失的 ROS 验证，提交并正常合回功能分支。

### E 复杂度与验收

- [ ] 对实际 diff 按函数列出各项输入规模、循环、临时分配、最坏路径和恢复方式。报告新增开销与原有开销。用离线计数器改变一个维度观察访问次数，不以大 O 推算 CPU 百分比。
- [ ] 帧采样 P 点、更新 U 格、每格邻域 K、重置 R 格，目标 O(P + UK + R)。整图读深度的带宽按原图像素算。固定半径与分辨率下 K 有界。窗口跳变最坏重置全部 W 格。
- [ ] 每圈 B 束，路径共穿越 S 格，目标 O(B + S)。逐束最坏 L 格时为 O(BL)，禁止无依据把 L 忽略。三维射线清除若按深度点执行，另计 O(P Ld)。轨迹 T 条、每条 H 采样、每姿态 F 个轮廓格，直接复核 O(THF)。
- [ ] 合并变更格 D 时目标 O(D)，若全图大小 M 的拷贝、哈希或发布仍在则另列 O(M)。完整保存至少扫描需写出的数据。窗口空间 O(W)，双层栅格状态 O(M)，证据和历史另计。
- [ ] 记录离线覆盖、未验证项及硬件测量清单。车端可用后另行验证，无运行数据时不承诺固定 CPU 或通行能力。
