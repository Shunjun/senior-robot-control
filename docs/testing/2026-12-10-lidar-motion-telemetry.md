# 雷达速度与姿态遥测实施及验证

2026-12-10，`feat/lidar-motion-telemetry`。起点 HEAD `280e201f` 与 `2bf8b0ee` 的文件差异为空。
未提交、推送、操作云端/实车或启动开发服务；没有修改 IMU 启动、校准及应用路径。

先交付的[原位数字/不可用预览](lidar-motion-telemetry-preview.html)是静态 HTML，可直接打开，
数字标注为示例。Orca Browser Use 被设置关闭，未截取浏览器截图，未启动临时 HTTP 服务。

## 实现与固定语义

- 唯一算法：CMake 共源编译原 `scan_matcher.cpp`、`match_diagnostics.cpp`，继续包含原
  `point_index.hpp` 和 header；原文件零改动。不链接旧 ingress/IDL/控制节点。
  每个进程只有一个 persistent `LocalMatcher`，保留其所有默认参数、拒绝行为和 anchor/grid/KD 缓存。
- `vehicle_telemetry_node` 直接订阅原完整 scan 与 raw IMU，订阅槽 depth=1，单扫描执行线程，
  不用轮速、cmd_vel、地图 pose 或 IMU 积分构造速度。沿用原 matcher 的 relative-double 时钟，
  发布 identity 和速度分母保留整数 ns；没有使用配置 Hz、`scan_time` 或 receipt wall time。
- 只有一条显示话题 `/senior/vehicle_telemetry`，使用已有 `std_msgs/String`。
  JSON schema=1，source_id 为进程启动 UUID，sequence 为每条 scan 发布序号。
  `linear_unit=m/s`、`angular_unit=rad/s`、`attitude_unit=rad`，
  `interval_start_ns`/`interval_end_ns` 为十进制字符串，避免 JS 丢失 epoch 纳秒。
  `vx_mps/vy_mps/wz_rad_s` 来自同一匹配帧、同一区间、同一条发布。
- 车体固定 `base_footprint`，安装外参来自现有 TF 的输入 frame，分别查 scan 首尾时刻：
  `T_body_laser_start * delta_laser * inverse(T_body_laser_end)`，再作 SE(2) log/dt。
  小角连续公式分支不是质量阈值。没有默认安装坐标或单位 TF 替代缺失外参。
- raw IMU 到来只更新一个姿态缓存。`R_world_body=R_world_imu*inverse(R_body_imu)`，
  `pitch_rad/roll_rad` 保留独立 `imu_stamp_ns/imu_frame`，不改成 scan 时间、不插值、不等待同步。
  只在 scan 到来时发一次消息，因此 IMU 更新不会新增雷达图表样本。
  ROS 定义的 `orientation_covariance[0]==-1` 表示公式输入缺席；不从该样本生成平面姿态。
- `valid/reason` 原样表示 matcher 结果。外参没有到达时，matcher 仍更新、reason 不改，rates=null。
  initializing/invalid 的速度为空；只有真正计算的零输出 0。JSON 不可表示的 NaN/Inf 编码为 null，
  不拒绝整帧、不改 reason、不清缓存。无新增超时、质量阈值、序列拒绝、冻结检测或控制联动。
- Agent 仅 strict DTO 解码、保存最新对象和桥接，不做姿态/速度数学、不更新源序号或时标。
  `VehicleUI.vehicle_telemetry` 是可省略扩展，生成 TS 和 wire omission 同步。
  字段存在但缺值时，主显雷达不可用；轮速单列。旧字段省略时保留既有 body/轮速路径。
- 浏览器只显示 SI 数字及速度/角度单位转换。图表用 source_id+sequence 入队，
  snapshot 心跳不会给同一源样本补点，原 60 点窗口/单位切换/断线缺值行为保留。
  沿用原连接报告的 5 s 显示期限，没有新增传感器超时。单路停流时仍保留最后一次值与源 identity，
  不宣称新快照等于新传感器观测；图表不前进。
- supervisor 固定发现程序资产，独立进程，无操作员选项、不依赖 mapping；
  该进程失败不会关闭其他控制进程。部署路径见[部署文档](../operations/vehicle-deploy.md)。

## 已执行与尚未执行

本机 macOS arm64，Apple clang 21.0.0，`-std=c++17 -O3 -Wall -Wextra -Werror`。
本机缺少 `cmake` 和 `/opt/ros/humble`/Karto，因此没有完成原 matcher 或 ROS node 的编译，
也没有运行完整 node 的 A/B CPU/RSS。此前缺 Eigen/rclcpp 的问题通过 CMake 显式
`Eigen3::Eigen`、`ament_target_dependencies(vehicle_scan_matcher rclcpp slam_toolbox)` 落实，
是否在目标 SDK 真正编译通过仍须下面 Ubuntu 命令验证。

| 候选 | 本轮证据与边界 |
|---|---|
| C1 原算法等价 | 原 matcher 文件零修改，共源静态 target；原 matcher/diagnostics/point-index/CLI 测试已接入 CMake；A/B 逐帧比较工具已提供，但尚未运行 matcher |
| C2/C3 同窗及外参 | portable C++ 实际编译运行：独立 SE(2) 指数 oracle、反向平移+转向、偏置/yaw 外参纯转、变化安装端点、零值；ROS synthetic fixture 已编写，尚未运行 |
| C4 原始时标 | C++ 测试含 .127000003 s 分母和大 epoch ns JSON；真实原始 N10Plus 录制缺席，不能声称真实 8 Hz |
| C5 缺值/零 | native 编码 initializing→signed qualified→qualified zero→invalid，经过真实 shared DTO/snapshot 验证；原 matcher 退化回归待 Humble |
| C6 姿态 | C++ 非零 RPY 与非单位安装旋转独立 quaternion oracle；独立 IMU stamp 经 DTO 与实际 Agent 传输保留 |
| C7/C8 兼容/显示 | 新增 native→shared DTO→真实 Agent WebSocket 三项；前端定向 35 项含 numeric/null、legacy、单位切换、图表源去重；原 IMU runtime 4 项通过 |
| C9 生命周期 | 独立假进程组覆盖新资产启动、反向停止、telemetry 异常退出不影响既有控制、无 mapping；最终合跑结果见交付摘要 |
| C10 基准 | 工具已提供；CPU/RSS/匹配 p50/p95/ROS 全链路均未运行，不把旧历史数字当本次数据 |

最终本机结果：上述 Python 定向合跑 **24 passed**；原 replay 准备器 **3 passed**，
原 IMU runtime **4 passed**；Web 定向 **35 passed**、`tsc --noEmit` 通过，
生成契约 `--check`（62 source specifications）、Ruff 和 `git diff --check` 通过。
随后对遥测退出及时 reap 的调整，两个独立进程用例再次通过；契约 alias 元数据更新后再次核验生成产物。
native replay adapter 也已通过本机 `c++ -fsyntax-only -Wall -Wextra -Werror`。
portable C++ 的公式/编码运行由那 3 项 native→Agent 测试实际编译执行，不是 Python 重写算法。
尝试 C10 基准命令后，工具明确返回“CPU affinity and peak RSS measurement require the Ubuntu/Linux host”；
没有输出任何本次 matcher 运行时性能数字。

可重跑的本机定向命令（Python 环境需项目依赖，`$PY` 为该环境）：

```sh
"$PY" -m pytest minimal_vehicle/tests/test_vehicle_telemetry.py minimal_vehicle/tests/test_telemetry_settings.py minimal_vehicle/tests/test_agent.py tests/deploy/test_minimal_vehicle_runtime.py -q
"$PY" -m pytest tests/unit/test_scan_matcher_replay.py minimal_vehicle/tests/test_imu_runtime.py -q
PYTHONPATH=contracts/src "$PY" tools/export_message_contracts.py --check
cd web
MESSAGE_CONTRACTS_PYTHON="$PY" node_modules/.bin/vitest run --configLoader runner --no-cache src/features/devices/StatusOverlay.test.tsx src/features/devices/workspace.test.tsx src/api/vehicleState.test.ts src/api/messageContracts.test.ts
node_modules/.bin/tsc --noEmit
```

测试 WebSocket 是有界 loopback fixture；未启动产品开发服务器。sandbox 默认禁止 loopback bind，
需要在允许该测试端口和假进程组检查的环境运行。前端共享契约测试须设置 Python 环境，
否则系统 python 缺 Pydantic/httpx 会使测试启动失败。

## Ubuntu/Humble 编译、安装和固定资产 A/B 命令

以下命令本轮**未执行**。负责人在隔离离线环境执行；真实部署保持停止且不连硬件。
`SRC` 是本 worktree 的绝对路径，`RUN` 为新建证据目录；安装前先完成验证。

```sh
source /opt/ros/humble/setup.bash
cmake -S "$SRC/minimal_vehicle/native/humble" -B "$RUN/build" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_INSTALL_PREFIX="$SRC/native-install"
cmake --build "$RUN/build" --parallel 2 --target vehicle_telemetry_node scan_matcher_replay vehicle_telemetry_replay vehicle_telemetry_test telemetry_original_matcher_tests telemetry_original_diagnostics_tests telemetry_point_index_tests
ctest --test-dir "$RUN/build" --output-on-failure
ROS_DOMAIN_ID=217 python3 "$SRC/minimal_vehicle/native/humble/telemetry_fixture.py" --node "$RUN/build/vehicle_telemetry_node" --output "$RUN/synthetic-topic.jsonl"
```

该 fixture 在专用 domain 中只启动新的 telemetry node、测试发布者和 TF，不启动底盘/雷达驱动或旧 ingress。
测试退出收回自己创建的进程组。不要在已经有车辆节点的 domain 跑它。

历史固定输入：
`/Users/zhangshunjun/Library/Application Support/orca/chat-scratch/32583a56faed28ac0328929612a923c8/t1-matcher-diagnostics/replay-inputs/observable-1/input.txt`。
SHA256=`c14b9d3ed15498bc4bc42d96487451626fd9e83dbfdd44252bc3f435ca135c65`。
这是 **Gazebo filtered scan**，不是原始 N10Plus。382 帧，R reset=0，重复/倒退间隔=0，
间隔 nearest-rank p50/p95/max 均 100000000 ns；全部正间隔平均采样率 10.00052496194026 Hz。
历史数据尚未搬到 Ubuntu，不推断它带有真实安装外参或 raw IMU。

原历史头行是 `L 0.4 8.0 0.3 0.09 0.55 0.04 0.05 0.01 0.05 0.12 0.1 100`，
其中 max_interval_ms=0.4、max_variance=0.05，与节点原 matcher 默认值 300/0.1 不同，
不可直接作为默认节点基准。原资产没有修改；另存的
`/Users/zhangshunjun/Library/Application Support/orca/chat-scratch/d9cbc328fcf9444ef03daf34f8300b27/observable-1-node-default-input.txt`
只将 L 行换为原默认 `L 300 8 0.3 0.09 0.55 0.04 0.05 0.01 0.1 0.12 0.1 100`。
有效输入 SHA256=`4ccf1d7215309afc3f2c38550ac07649d594373e8c1a3bbd1dd10efcdb291471`，
两者相同的剩余 scan/reset 字节 SHA256=`d6f64db4b5a6cd5e6b5bc8dccfb47d30690b07cee52e01b1debff549445436f5`。
工具在 report.json 额外记录实际 L 头，避免把不同参数混为节点开销。

将这份派生固定字节输入复制到受控离线 Ubuntu，A/B 同用该文件，下面是仅 scan glue 的仿真开销测量。
`0 0 0` 是此历史 scan 基准明确采用的**合成安装输入**，不是实车安装结论。

```sh
python3 "$SRC/tools/vehicle_telemetry_benchmark.py" --build "$RUN/build" --input "$DATA/observable-1-node-default-input.txt" --output "$RUN/gazebo-ab" --asset-kind gazebo_filtered --extrinsics 0 0 0 --cpu 2
```

工具运行一次独立预热+5 轮交错 AB/BA，每次新进程/reset，同一静态 matcher target、同编译器与 Release flags。
每帧比较 stamp/start/valid/reason/sensor_delta；保留各轮原始 JSON 与 stderr。
report.json 记录输入/原源码/编译缓存/flags/二进制/ldd 库 SHA、compiler version、machine、governor/quota、
实际源采样间隔，CPU user/sys/单核占比/每帧 CPU、吞吐、进程峰值 RSS、20 ms 采样中段 RSS。
分别给全部输入帧、完成匹配帧（含完成后未 qualified 的帧）和 qualified 帧的 core p50/p95/max。
B 的 `total_seconds` 含解析/姿态 sidecar 消费/公式/telemetry 编码，明确不含 stdout 写入与 DDS；
进程 CPU 含完整解析和输出。A 原 replay 输出 diagnostics、B 输出 telemetry，输出差异是该离线适配开销的一部分。

真实 N10Plus 仍须关闭的原始 bag、raw scan 文本、raw IMU 和真实 TF/配置的 SHA manifest。
不得用上面 filtered 仿真替代。真实静态安装 raw 输入可运行 `--asset-kind n10plus_raw --extrinsics X Y YAW --imu "$DATA/imu.txt"`。
IMU sidecar 每行 `stamp_ns frame qx qy qz qw body_from_imu_qx qy qz qw`，按记录源顺序；
不插入假 IMU、不重戳、不合成缺帧。动态安装 TF 的基准须走实际 ROS 节点，离线 sidecar 只支持静态雷达安装。

最快离线 A/B 不代表输入节奏下的完整节点开销。完整 C10 还需在同一专用 domain 对同 bag 原节奏回放，
用实际 node→Agent→snapshot 接收端与固定浏览器负载，分别采 node/Agent/player/browser 的 CPU/RSS、
输出源 identity、source→收到→snapshot 交付的本机 elapsed p50/p95。
可用 `pidstat -h -u -r -p <node,agent,player pids> 1` 留证，另保留每条源 interval 与每阶段 steady receipt 日志；
没有 steady receipt 采样工具或固定真实录制时，保持该项未完成，不能从源 ROS epoch 与 wall now 相减伪造时延。

验证通过后的受控资产安装（仍需负责人发布流程，本轮不执行）：

```sh
cmake --install "$RUN/build"
ldd "$SRC/native-install/libexec/minimal_vehicle/vehicle_telemetry_node"
sha256sum "$SRC/native-install/libexec/minimal_vehicle/vehicle_telemetry_node" "$RUN/build/compile_commands.json"
```

不将二进制写入 vehicle.db、地图目录或临时目录；CLI 不隐式构建，不修改操作员设置。

## 负责人验证

Ubuntu 22.04 aarch64、Humble、GCC 11.4 Release。实际构建通过，5 个 CTest
目标全部通过，隔离 ROS fixture 验证了原始 scan/IMU、非零安装外参、单话题与缺值。
第一次 fixture 运行在 Humble 的 `Vector3` 严格浮点赋值处失败，修正测试常量类型后通过。

另从运行中的 N10Plus 做了被动订阅采集，未发布速度命令。采到 145 帧原始扫描和
373 帧原始 IMU。激光相对车体外参为 x=.15699 m、y=.00201 m、yaw=0。扫描实测
7.983 Hz，周期 P50/P95 为 125.23/125.58 ms。保持原扫描字节顺序与时间戳，
五轮交错 A/B 的每帧 matcher 输出一致。表中数字是各轮指标的中位数。

| 输入 | 路径 | 匹配核心 P50/P95 (ms) | 适配含解析与编码 P95 (ms) | CPU ms/帧 | 峰值 RSS (MiB) |
|---|---|---:|---:|---:|---:|
| N10Plus 原始扫描 | 原匹配器回放 | 1.438 / 1.576 | — | 1.676 | 21.04 |
| N10Plus 原始扫描和 IMU | 新适配回放 | 1.439 / 1.585 | 1.754 | 1.629 | 21.04 |
| Gazebo 扫描 | 原匹配器回放 | 1.643 / 1.866 | — | 1.453 | 26.43 |
| Gazebo 扫描 | 新适配回放 | 1.655 / 1.873 | 2.066 | 1.416 | 26.43 |

N10Plus 两边均合格 144/145 帧，Gazebo 均合格 240/382 帧。离线 CPU 包含程序
各自的输出，原工具输出诊断，新工具输出遥测，两者的差值不能解释为纯算法提速。
新版本未部署到车端。完整 ROS/DDS、Agent 和浏览器链路的在线 CPU 与延迟仍未测量。
