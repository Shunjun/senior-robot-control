# 阶段 A 离线交付

分支 `feat/lidar-beam-timing`，起点 e2cbbd38（576e709d 加本次计划文档）。未提交、推送或合并；负责人审核后正常合回 feat/lidar-grid-optimization。

## 合流后修订（2026-12-13）

现场 32 圈中，5126 组双未知有 790 组的两路距离和强度全零。仅把这种组合视作 N10Plus 无回波的经验信号，厂商未保证 5 米内无障碍。以下阶段 A 的“从不产生 clear”仅描述当时版本。

只有完整、校验通过的包内同组两路六字节全零，角度和时序有效、量程包含 5 米且未屏蔽，才发布一对 CLEAR。保留两路原始零值。补偿要求完整历史，按 5 米传播端点误差。在线与 v3 重放共用成对校验，每组最多一条射线，连续三帧才可推断空闲。命中优先，旧 UNKNOWN、缺包、未填桶、过滤和禁区不产生推断。投影仍只使用真实命中。

## 接口

- `/scan` 保留原 ScanBuilder 路径、距离筛选、最近回波角度桶和时间字段。
- 新增 `/lidar/timed_sweep`（参数 `timed_sweep_topic`），类型 `lslidar_msgs/TimedSweep`。source 为进程启动身份，circle、packet 在重连时继续递增；首次半圈丢弃，回零所在组进入下一圈，圈末参考时刻取含下一次回零的包接收时刻。beams 保持包、组、双回波顺序，包含原始毫米距离、强度、原始包起止角（0.01°）、接收时间、估计束时间与估计不确定性。angle 为与现有 scan 一致的负向弧度。
- `deskew/beam_timing.hpp` 不依赖 ROS，可从现有 LslidarPacket.data 调用 `BeamTiming::accept`。时刻按相邻包接收时间插值，同组双回波同刻；首包参考配置转速和角跨度。批量接收同刻不反转束时间。uncertainty 为已观测包接收间隔、角时长和 108 字节 460800baud 8N1 线时长的最大值，表示名义束时刻之前的延迟估计；完整采集区间为 [time-uncertainty, received_at]，接收时刻是因果上界，不再虚设对称未来范围。未知设备/主机缓冲延迟仍无法由协议证明上界，此估计不是硬件时间误差保证。
- 无回波设备语义尚无证据，零、超量程、近点过滤和角度禁区均 unknown；原始数据仍保留。缺包没有伪造束，未填角度桶没有对应 clear；本阶段驱动从不产生 clear。
- `deskew/deskew.hpp` 的 `compensate(Sweep, Prediction, body_from_sensor)` 返回 `shared_ptr<const Result>`，以 source、circle、prediction_version 绑定。Prediction 是测量更新前冻结的世界系车体轨迹，Pose 单位为米和弧度，外参为 sensor 到 body。输出为圈末车体系逐束原点与端点，原始束元数据保留。位置/yaw 不确定性包含预测两端输入与时间区间内运动的传播估计，非确定性安全界。
- 预测必须严格递增且有限；线性位置和最短角插值，不外推。参考时刻或完整束时间不确定区间缺历史时返回 geometry_valid=false、unknown。默认坐标在 geometry_valid=false 时无效，消费者不得据此射线清空。
- 合流时由 vehicle_telemetry_node 唯一持有测量更新前预测，按绑定键只计算并分发一次；本库是无状态函数，不在独立消费者内各自调用。EKF、Nav2、matcher、建图和持久格式本次均未接线。

## 实际验证

本机 Apple clang 21.0.0 (clang-2100.0.123.102)，arm64-apple-darwin25.4.0；Python 3.14.4；Git 2.50.1；Orca 1.4.304。

```sh
clang++ -std=c++17 -Wall -Wextra -Wpedantic -Werror -fsanitize=address,undefined -I driver/lidar/lslidar_driver/include driver/lidar/lslidar_driver/test/beam_timing_test.cpp -o /tmp/lidar-beam-timing-test
python3 driver/lidar/lslidar_driver/test/run_beam_fixture.py /tmp/lidar-beam-timing-test
clang++ -std=c++17 -Wall -Wextra -Wpedantic -ffp-contract=off -I minimal_vehicle/native minimal_vehicle/native/geometry_tracker.cpp minimal_vehicle/native/tests/geometry_tracker_test.cpp -o /tmp/lidar-native-geometry-test
/tmp/lidar-native-geometry-test /dev/null
git diff --check
```

以上通过。五场景覆盖跨零双回波及近点、缺包不补空桶、带杆臂圆弧、静止等价、轨迹缺失；另检查批量包同接收时刻、版本绑定和旧结果不变。fixture 复用现有 n10plus_fixture.packet；CMake 注册纯 C++ 与 fixture 两项测试。

原生 geometry_test 执行其内置几何断言，通过；使用空重放输入，未执行历史 oracle 对照。首次 Python 几何回归尝试 `PYTHONPATH=ros2/src/senior_mapping:ros2/src/senior_perception:contracts/src:. python3 -m pytest -q -c /dev/null ros2/src/senior_mapping/test/test_scan_geometry.py`，因本机缺 pytest 未运行。cmake 命令不存在，ROS/ament 消息生成、驱动链接、安装类型支持与串口重连集成未验证；未联网安装依赖。没有启动服务、接车、VM 或 Docker；实车时间精度、同车重放性能和跨消费者唯一性留合流验收。


## 负责人返修：8Hz 串联时序

移除了整圈周期的无依据附加误差和对称未来历史要求；保留单向接收延迟模型的完整区间，超出已有预测历史仍 unknown，不裁剪误差。传播使用该完整区间内位置路径长度与最短角路径长度，包含内部往返运动，安装杆臂及测距旋转误差一起传播；预测不确定性取已观测轨迹的最大值，避免伪造精度。一次 O(N) 轨迹验证和路径前缀预计算后，各束二分采样与路径查询 O(log N)，不再逐束扫描全部历史。

原始 scan 的构建、发布先执行，随后才处理时序圈；新增话题使用 SensorDataQoS（best effort），避免可靠发布等待阻塞原始通道。新增离线构造每圈 36 包、起角 j%36*1000、终角 +950、32 回波 1024mm、接收时间 1+j/288 的真实 BeamTiming→compensate 串联回归，静止预测截止圈末，1152/1152 束有效。运动回归为 2m/s 平移、0.7rad/s 转动、0.5m/0.2m 安装杆臂，对整个因果区间两个端点的几何误差逐束检查，最大偏差 0.0082342m，均不超过传播输出；输入位置误差 0.01m、航向误差 0.002rad 同时保留。另检查内部往返运动不会因区间端点相同而漏计误差。

返修重新运行上述 clang C++17 ASan/UBSan 和 fixture，通过；另运行 `PYTHONPATH=ros2/src/senior_mapping:ros2/src/senior_perception:contracts/src:. ../../../.venv/bin/python -m pytest -q -c /dev/null ros2/src/senior_mapping/test/test_scan_geometry.py`，4 passed（因 /dev 缓存路径不可写出现一项 pytest 缓存警告，复验禁用 cacheprovider 消除）。该虚拟环境 Python 3.10.22、pytest 8.4.2；不再存在这 4 项 Python 几何回归缺证，ROS/ament 实际构建和实车时间精度仍待验证。
