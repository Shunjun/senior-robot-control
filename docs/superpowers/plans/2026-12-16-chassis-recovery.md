# 底盘与监督器恢复 Implementation Plan

**目标** 让串口掉线和进程退出只影响相应功能。见 [确认的需求](../specs/2026-12-16-chassis-recovery.md)。

**架构** ROS 2 Humble C++ 驱动负责串口和反馈，Python Agent 负责授权及暂停，监督器负责进程生命周期，React 控制页显示车端事实。保留真实帧校验、250 ms 命令有效期、急停、停机互斥和单一进程所有权。无新增联网、地图、固定帧数或重试次数门槛。

## 1. 串口与运动边界

- [ ] 在 wheeltec_robot.cpp 和 wheeltec_robot.h 统一开读写和异常关闭。检验长度，清除跨连接状态，按单调钟重试。参考雷达 PTY 测试，验证缺设备后接入、运行中半帧拔插与首帧积分、写入失败后的恢复。
- [ ] 在 minimal_vehicle/ros_io.py、drive.py、navigation.py 和必要的 Agent 接线中传递连接变化。断开时先撤旧输出再暂停任务。用 test_drive.py 验证手动会话仍在、旧命令不复活、新输入立即生效。用 test_navigation.py 验证暂停、重连保持暂停、同任务显式继续。运行对应 pytest 及底盘独立测试。

## 2. 监督器

- [ ] 在 deploy/vehicle-supervise.py 中替换任一退出后整组停止的路径。复用现有回收机制，处理凭据重读、独立 Nav2 和就绪代次。只在确认旧资源退出后替换。显式停止不重启。与第一阶段共用连接边界，串行接线。
- [ ] 在 tests/deploy/test_minimal_vehicle_runtime.py 迁移预期整组退出用例，覆盖局部退出与启动失败、旧收据、独立后裔和清理时停机。运行该文件 pytest，检查健康组 PID 和退出回执。

## 3. 控制页与集成

- [ ] 状态接口确定后控制页可与监督器并行。优先复用 minimal_vehicle/protocol.py 的现有状态，必要时增加独立字段并同步契约。先在 ControlSurface.tsx 原位预览再替换为真实快照。用 devices.test.tsx 验证断开、恢复和继续按钮。运行 npm test -- --run devices.test.tsx 和 npm run typecheck。
- [ ] 复核各阶段实际 diff 和限制，覆盖信号迟到、急停并发、重连积分、显式停机和控制页离线。现有断网自主任务测试必须保留。汇报离线与硬件验证的区别，未实测不能声称固件能停车。
