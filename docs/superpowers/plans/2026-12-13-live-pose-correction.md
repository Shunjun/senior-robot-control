# 运行中定位纠偏实施计划

基线为 fix/mapping-journal 的 22c759f4，目标为 PR #71。按 2026-11-12 运动设计修订及 2026-12-13 重定位计划实施，以下规则覆盖旧的运行冲突判定。

正常运行用连续里程计预测和当前局部墙面修正位置与朝向。启动、切图、手动校准、确认失锁后才调用重定位搜索。三个步骤有数据依赖，顺序执行。

## 1. 预测附近的局部纠偏

- [ ] 在 minimal_vehicle/native/tests/cell_evidence_test.cpp 用非对称墙面构造微小位移和偏航，检查修正前后的定位误差。单墙上不允许沿不可观测方向跳变。
- [ ] 在 native/tracking_consistency.hpp 和必要的同目录头文件处理以车体为中心的局部残差。使用已补偿的真实命中和稳定墙，限制点数、邻域、迭代和修正量。验证分布、残差改善和歧义，记录阈值依据和性能。禁止全图枚举、重复融合、改写物理里程计。
- [ ] 在 native/humble/stable_slam.cpp 保持正常帧原有 SDK 建图路径。对旧锚不安全的冲突圈在 SDK 和日志前隔离。可信局部估计经现有时戳及切面校验同步车辆位置和 Nav2；不能直接让偏移圈写图。若 SDK 未注册，使用绑定当前会话和图切面的临时修正，不累加，不冒充持久锚。新锚、切图、失锁和恢复清除临时量。

## 2. 区分遮挡和真正失锁

- [ ] 在同一跟踪器中区分短时遮挡、局部可修正偏差、持续严重的多方向不一致。独立命中圈才计票，长间隔不拼接。可疑期间避免双零误擦墙。未知新区允许正常拓图。确认失锁保留撤权和原有重定位，真实预测代次重置保留原处理。
- [ ] 在 minimal_vehicle/slam_io.py 和必要时 nav2_map.py 保持同源变换、拒绝过期及错代结果。保持手动、急停和导航控制约束。正常局部修正不能发起 begin_match 或替换地图代次。

## 3. 验证

- [ ] 新增或改写六个场景，分别为运动小偏差、静止远墙偏航、单墙退化、遮挡间隔、持续多方向矛盾、临时锚被正式锚接替。用原生 C++17 单测检查误差、更新次数和错误写图，用 tests/test_cell_pipeline.py 验证时戳、位姿和 TF 同步。
- [ ] 复用现有 cell_evidence_test、grid_surface_test、relocalization_test 和 Python 的 test_cell_pipeline、test_mapping、test_navigation、test_drive、test_observation_journal。运行 Ruff 及 git diff --check。Humble 实际 SDK 注册、恢复和实车运动验收需待车端上线。
