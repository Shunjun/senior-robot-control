# 自由证据核心本地回放

## 当前新地图接入

`MappingEvidence` 只分派一个原生证据 owner：新建及明确 clear 后使用3cm `CellEvidence`；加载 v1/v2 的5cm图继续使用 `StableEvidence`，不重采样或重标记历史证据。下方原5cm回放和CPU记录保留其历史口径。

原生 checkpoint v3 明确写0.03m，只保存锚、M/I分层mask和已确认S格及profile元数据，不保存候选、视角窗口或逐条推定射线。v1/v2仍要求0.05m。图文件、原生证据和持久分类栅格在同一SDK序列化切面签发原proof，通过原SQLite文件引用事务安装；公共SDK `OccupancyGrid` 不写五类显示值。

私有 `stable_cells_v1` 使用 `std_msgs/UInt8MultiArray`。数据头为小端 `<8sIQQIIdddd`（68字节）：`MVCELLS\0`、schema1、graph_sequence、display_revision、width、height、resolution、origin_x、origin_y、yaw；后接从最低y行起的五类字节。Python专用解码后输出现有瓦片接口的 `raster_version=2`：0未知、1实测空闲、2推定空闲、3候选障碍、4稳定障碍。缺省或v1仍为旧occupancy语义，分页/read_id/geometry字段不变；v2栅格身份使用独立hash域。

显示版本独立于三值图版本和持久水位：只有C变化也可发新显示，保存不冻结较新的预览。fresh native在owner回执前不让stock `/map` 触发保存；cell owner没有原生收据时直接失败，历史stock分支保留原先等待地图的流程。SDK序列化锁与Pause开关未绕过。实际SDK暂停时长和“96帧仅1次应用”的根因仍需隔离环境计数验证。

第一阶段提供独立的 C++17 静态库和命令行回放。库的唯一计算入口 `FreeEvidence::update` 一次接收一帧，返回本帧达到旧门槛的自由格。调用方串行拥有窗口。每幅地图会话使用独立实例。

### 3 cm 局部墙段与资源对照

每个轮廓按首次命中时的 odom 格索引，在同格及八邻格查找上一帧已有的代表点。每个代表点每帧最多记一次。不同轨迹分别积累，轮廓多义或运动换身份时舍弃旧票。一个格的真实命中达到既有 5 帧和 0.5 秒要求后，完整轮廓合格或相邻两束各自在固定代表点完成观测，都能证明该局部墙段。显示按原始命中位置保留已证 C。仅整轮廓暂时不合格时，已证墙段仍可显示；彻底失去匹配的身份最多保留 8 个应用帧供显示，新轨迹重新计票。

同一局部墙段的 S 需要第二组真实命中。两组雷达原点须有超过误差之和的间距，两条视线须绕同一个固定代表点产生超过角误差之和的夹角。有限回波穿过候选原锚格内部、远端越过格出口及误差余量、同帧没有近邻命中解释时，撤销该 C。Inf 和近距离遮挡可保留短时墙面。I 仍按有效命中端点到 5 m 的相交尾段撤销，已有 M 保留。

2026-12-11 本机 arm64 Apple Clang 21，C++17 Release `-O3 -DNDEBUG -ffp-contract=off`。同一静止矩形房间每帧 360 束，以 ±1.3 cm 确定性测距扰动和间歇移动前景生成 150 帧，前 20 帧预热。三对交替次序独立进程，时间包含 `consume` 与 `display_grid`。下表为三次进程指标的中位数，RSS 取三次最大值。输入预生成也计入进程峰值 RSS。

| 版本 | CPU ms/帧 | P50 ms | P95 ms | 峰 RSS MiB | C=0 帧/130 | 最少 C 格 | 最多 S 格 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 本次修复前的 3 cm 工作树 | 8.57 | 8.52 | 9.55 | 47.92 | 130 | 0 | 0 |
| 局部墙段 | 8.77 | 8.66 | 9.62 | 49.52 | 0 | 150 | 0 |

此表测量宿主核心。实车扫描转发、SDK 保存暂停、队列满和车辆 CPU 需要分别测量。不同来源或图代际仍重置瞬态证据；一次视点跳跃若使旧轮廓分裂为新身份，后续观测可重新建立 C，无法凭旧身份的视角确认 S。

## 输入与状态

- `ros_stamp_ns` 是原始 ROS 时间，用于同一作用域内剔除重复与逆序帧。`sample_steady_ns` 是旧入口首次接收时映射出的采样时刻，用于自由跨度。空帧也推进原始 stamp。
- `AnchorScope` 来自同批旧 `ScanKey.source` 和 `VerifiedBasis`，包括后端启动 ID、桥启动 ID、采集代数、时钟代数、reference generation、anchor digest、触发 anchor ID。任一字段变更时，成功应用的下一帧开始新窗口。仅图序号推进且这些字段相同，继续累计。第二阶段需从同一切面取得真实 basis。
- `RaySegment` 接收投影到触发锚局部的命中束和空闲束。有效命中按原算法累积沿途空闲证据。Humble 建图入口把 `+Inf` 投影为 5 m 空闲束，沿途与端点均累积空闲证据。两端沿用旧版的变换顺序，先变换到地图系，再用同一锚的逆变换转回局部坐标。
- `InitialBelief` 只查询窗口中首次出现的格。回调绑定到本帧的同一不可变 cut，按旧 `FixedEvidenceConsumer._prepare_free_tiles` 投影局部格中心到当前栅格。当前格为占据时，取匹配的 legacy original binding belief，否则使用恢复几何的先验 5。当前格未知或自由时取 0。回放由旧方法直接导出这三类先验。
- 同帧直接命中优先。命中重置实测空闲计数和首次时间，置信加 1 并上限 5。实测空闲的置信减 1 并下限 -5，清除要求至少 3 次、steady 跨度至少 1 秒、belief 至多 -1。无回波用独立的连续帧计数，同一个格子在连续 3 帧里都被无回波覆盖即可确认空闲；某帧没有覆盖或存在直接命中就重新累计。无回波的连续确认不受实测空闲的计时和置信门槛影响。格距为 0.05 m。
- 旧边界为每条射线端点格曼哈顿差至多 8190，DDA 路径至多 8192 格，帧内去重的穿越集合和窗口各至多 100000 格。窗口更新与 stamp 同时提交，容量失败或先验查询失败保留前一完整窗口。坐标需要能量化到绝对值小于 2⁵² 的整数格，非有限或越界的命中坐标会使整帧失败。

### 精确角点

底层 DDA 回放保留了旧版的 floor、严格比较、同刻双轴步和旧循环上限。旧 DDA 在混合方向遇到精确边界时可能没到达量化命中格。例如 `(.025, .125) → (.1, .05)` 的原始序列末尾为 `(3, -1)`，实际命中格为 `(2, 1)`。若把原始序列末格作为命中，就会把命中点后面的格计作自由。

自由证据入口遇到这种路径时重走该束，到达端点格坐标的轴停止跨界，实际端点格仍作为命中。这个边界的证据结果与旧 Python 累加器有意不同。回放逐格比较旧原始 DDA 序列，另检查 C++ 入口在这一例只确认 `(0, 1)`、`(0, 2)`、`(1, 1)`。定位到同一问题的初次 300 帧圆形回放使用未偏移的半径 5 m 端点，Python 与 C++ 从第 11 帧开始输出有差异。下方配对 CPU 采用固定偏移的端点，先验证全段输出一致。

## 复现

在仓库根目录运行。旧 checkout 使用完整修订 `46e36e93fdd5047193ca7bcf738ca0569772e8b8`。脚本校验所导入的旧项目模块与修订中的字节一致，直接构造旧 `QualifiedScan` 和 `VerifiedBasis`，调用旧 `_segment_cells`、`FreeSpaceAccumulator.update` 和先验选择逻辑。测试切面取单位变换，让两端使用相同的锚局部射线坐标。溢出工况按旧 `FixedEvidenceConsumer` 深拷贝暂存窗口。

```sh
old=../fix-motion-intentional-exit
n=minimal_vehicle/native
s=$(mktemp -d "${ORCA_CHAT_SCRATCH_DIR:?}/free-replay.XXXXXX")
oracle="$n/tests/free_evidence_oracle.py"

python3 -B "$oracle" "$old" parameters
python3 -B "$oracle" "$old" generate "$s/conformance.trace"
python3 -B "$oracle" "$old" replay "$s/conformance.trace" > "$s/conformance.expected"
shasum -a 256 "$s/conformance.trace" "$s/conformance.expected"

c++ -std=c++17 -O3 -DNDEBUG -ffp-contract=off -Wall -Wextra -Wpedantic -Werror \
  -I "$n" "$n/free_evidence.cpp" "$n/tests/free_evidence_test.cpp" -o "$s/free_evidence_test"
"$s/free_evidence_test" "$s/conformance.trace" > "$s/conformance.actual"
cmp "$s/conformance.expected" "$s/conformance.actual"

c++ -std=c++17 -O1 -g -ffp-contract=off -fsanitize=address,undefined \
  -fno-omit-frame-pointer -Wall -Wextra -Wpedantic -Werror \
  -I "$n" "$n/free_evidence.cpp" "$n/tests/free_evidence_test.cpp" -o "$s/free_evidence_sanitized"
"$s/free_evidence_sanitized" "$s/conformance.trace" > "$s/conformance.sanitized"
cmp "$s/conformance.expected" "$s/conformance.sanitized"
```

装有 CMake 时可用独立配置 `cmake -S "$n" -B "$s/build" -DCMAKE_BUILD_TYPE=Release`，然后运行 `cmake --build "$s/build"`，执行文件为 `$s/build/free_evidence_test`。本机无 CMake，两种构建模式均以编译器直编验证。

固定的生产参数来自旧版 `native_session.py`，依 `OccupancyThresholds` 字段顺序为 `0.05, 3, 1.0, 3, 1.0, 0.1, 1.0, 1.0, 2.0, -1.0, -5.0, 5.0, 2.0, 0.5`。其中 confirm、distance tolerance、occupied belief、age 与 quality 不参与本核心的自由判定。

对齐回放有 7 条 DDA 轨迹和 64 帧。覆盖同帧换序与去重、独立静止帧、重复和逆序、锚切面与 source 代数改变、命中恢复、steady 跨度、无证据束、射线及 100000 格容量边界、同 stamp 重试和失败的锚切换。发布构建和 ASan/UBSan 构建的输出均与冻结结果逐字节相同。

| 内容 | SHA-256 |
| --- | --- |
| 输入 | `d82b97f9cffd020c189f5a4a5d4054a06dbdb8b940d6cd36d3a780db267c6` |
| 冻结输出 | `032a84e3231301c4ae68bf88a97b41c0c1f891fd521d407a81e7d7e11b5cf612` |

## 本机 CPU 对照

macOS 26.4（25E246），Darwin 25.4.0 arm64，CPython 3.14.4，Pydantic 2.13.0，Apple Clang 21.0.0（clang-2100.0.123.102），C++17 `-O3 -DNDEBUG -ffp-contract=off`。合成输入共有 300 帧，每帧 720 条半径约 5 m 的有效命中，steady 间隔 100 ms。两端在各自进程中从同一文本文件读取全部输入，排序并写出同格式的逐帧结果。每帧 P50/P95 计一次累加调用的墙钟时间。旧 Python 的单次调用仍执行单位位姿变换，C++ 接收已是锚局部坐标的射线。进程 CPU 为 `time -p` 报告的 user + sys，包含解析、输入对象构造、排序、输出与启动，Python 启动还包含固定修订校验。这个无溢出性能批次直接调用累加器，排除旧消费者的深拷贝、地图投影与持久化成本。

```sh
python3 -B "$oracle" "$old" generate "$s/paired.trace" --profile
/usr/bin/time -p python3 -B "$oracle" "$old" replay "$s/paired.trace" --profile \
  > "$s/paired.expected"
/usr/bin/time -p "$s/free_evidence_test" "$s/paired.trace" --profile > "$s/paired.actual"
cmp "$s/paired.expected" "$s/paired.actual"
```

本机顺序为 Python → C++、C++ → Python、Python → C++，每轮的标准输出均写入同一 scratch 文件系统，三轮 `cmp` 均通过。输入 SHA-256 为 `d08efa95e783f397720cff866180d83fd1313dca172728ecc1441474e1f9f6c0`，输出 SHA-256 为 `c12bfb35bb427b8ebd6290700282103417e0723bb83842ae4412756391bdc91b`。

| 轮次 | 进程 | wall 秒 | user + sys 秒 | 单帧 P50 毫秒 | P95 毫秒 | 最大毫秒 |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 1 | Python | 26.00 | 23.89 + 0.75 | 47.24 | 55.60 | 119.47 |
| 1 | C++ | 3.18 | 2.78 + 0.14 | 2.50 | 3.03 | 26.93 |
| 2 | Python | 31.69 | 27.23 + 0.97 | 55.79 | 74.03 | 190.71 |
| 2 | C++ | 3.02 | 2.76 + 0.11 | 2.44 | 3.03 | 9.20 |
| 3 | Python | 29.47 | 25.84 + 0.88 | 50.68 | 71.81 | 298.76 |
| 3 | C++ | 3.22 | 2.83 + 0.12 | 2.59 | 3.35 | 31.18 |

测试完成后可删除本次的 `"$s"` 临时目录。

## 下一阶段的切面

旧适配器的最小定位是 `ros2/src/senior_mapping/src/slam/slam_graph_node.cpp` 的 `addScan` override 和 `record_graph_commit`。前者用基类返回值识别已提交的关键帧并保存原始扫描关联，后者持 `smapper_mutex_` 复制校正后的 keyframes。旧 CMake 要求 `slam_toolbox 2.6.10 EXACT`，旧运行文档记录了 Humble VM 上的构建和原生测试。本机未找到可独立核实的该版本 SDK 头/库。本阶段没有重跑 Humble 构建、接入原生 hook 或取得真实车辆的成对输入。下一阶段应在锁定 SDK 上核实图切面的原子边界及未成为关键帧的独立扫描如何关联最新 cut。

几何标定、稳定墙面、回环重投影、持久化与产品构建均在此回放范围之外。实车增量 CPU 尚未测量。

## 第二阶段空间投影

`FixedProjection` 使用固定的 lattice 原点及栅格分辨率。调用方为每项 support 或 free tile 传入同一图切面下的锚姿态，并按原成员身份保存结果。换锚姿态时用原局部几何重新调用，投影本身没有扫描、计数或证据 revision。扩大稠密地图范围时继续使用同一 lattice，显示索引由调用方用当前范围左下角平移。

- `support_projection` 返回局部格四边形经裁剪后面积大于 `r² × 1e-12` 的目标格，以及全部原始端点量化落入的目标格，包含只被端点命中的边界格。运算保留旧版 floor、ties-to-even 原点拆分、裁剪顺序及先平移后算鞋带面积。
- `free_projection` 读取旧版 32×32、低位优先的 128 字节 active mask。负 tile 坐标按 `32 × tile_index + bit_offset` 解码。确认自由同时需要面积接近整个目标格，并且四角轻微向内采样后都落在该 tile 的 active bits 内。输出另保留部分覆盖的目标格与局部 bit 对，供后续切面更新使用。
- 独立成员可以投影到同一目标格。`raster_value` 按占据 100、完整自由 0、未知 255 的优先顺序合成该格。成员撤销、遮挡导致的 free bit 失效、反向索引及持久化继续由后续调用方处理。
- 保留旧的候选区域及 support 聚合各至多 1,048,576 格的门槛。投影为值返回，异常时调用方不会得到部分成员输出。本地几何须为有效实数，tile 索引须为 int32，量化过程的缩放坐标绝对值须小于 2⁵²。

### 投影回放和验证

同一旧工作区与修订 `46e36e93fdd5047193ca7bcf738ca0569772e8b8`。脚本复用第一阶段源码校验，直接执行旧 `FixedRaster._cell`、`support_projection`、`free_projection` 与 `prepare/publish`。回放的 support 使用合成局部几何和旧模型的 `legacy-derived` 元数据。回放没有加载生产标定 profile。

41 条输入指令产生 44 条逐格结果。用例复用旧 `test_fixed_three_state_lifecycle_episode` 的旋转边界与范围扩张意图，另覆盖负 tile 首末 bit、旋转墙面与第 41 个端点的点接触、面积容差内的窄缝仍被角点校验拦下、两个独立锚覆盖同格后分别修正及用旧姿态重投、已发布范围扩张前后的 ±ULP、ties-to-even 与大世界平移、超容量区域。两锚修正的探针输出依次为 `100 255 255 255`、`100 100 255 255`、`0 100 100 255`、`100 255 255 255`。探针仅合成当时仍存在的成员，尚未纳入旧 store 对重叠自由 bits 的失效处理。

```sh
old=../fix-motion-intentional-exit
n=minimal_vehicle/native
s=$(mktemp -d "${ORCA_CHAT_SCRATCH_DIR:?}/fixed-projection.XXXXXX")
oracle="$n/tests/fixed_projection_oracle.py"
python3 -B "$oracle" "$old" generate "$s/projection.trace"
python3 -B "$oracle" "$old" replay "$s/projection.trace" > "$s/projection.expected"

c++ -std=c++17 -O3 -DNDEBUG -ffp-contract=off -Wall -Wextra -Wpedantic -Werror \
  -I "$n" "$n/fixed_projection.cpp" "$n/tests/fixed_projection_test.cpp" -o "$s/fixed_projection_test"
"$s/fixed_projection_test" "$s/projection.trace" > "$s/projection.actual"
cmp "$s/projection.expected" "$s/projection.actual"

c++ -std=c++17 -O1 -g -ffp-contract=off -fsanitize=address,undefined \
  -fno-omit-frame-pointer -Wall -Wextra -Wpedantic -Werror \
  -I "$n" "$n/fixed_projection.cpp" "$n/tests/fixed_projection_test.cpp" -o "$s/fixed_projection_sanitized"
"$s/fixed_projection_sanitized" "$s/projection.trace" > "$s/projection.sanitized"
cmp "$s/projection.expected" "$s/projection.sanitized"
shasum -a 256 "$s/projection.trace" "$s/projection.expected" "$s/projection.actual" "$s/projection.sanitized"
```

| 内容 | SHA-256 |
| --- | --- |
| 投影输入 | `063f295b9d1a90a86a52266106ec1c17f705438b13ddcd91efb6ce21e8873dcc` |
| Python 冻结输出与 C++ 输出 | `461ac8f2a20a1f15766f2fdeda7fdd43b73633d3a6a6e2554278e1cdf6514fb1` |

macOS 26.4（25E246）arm64、Apple Clang 21.0.0、CPython 3.14.4、Pydantic 2.13.0。原始堆缓冲版先通过对齐，再将四次裁剪的临时多边形改成两个有界栈缓冲。优化前后的 Release 输出、优化后 ASan/UBSan 输出均与冻结结果字节一致。另用原命令重跑第一阶段，摘要仍为 `032a84e3231301c4ae68bf88a97b41c0c1f891fd521d407a81e7d7e11b5cf612`，其精确角点修正仍由原用例单独检查。CMake 新增独立的 `fixed_projection` 和 `fixed_projection_test` 目标。本机仍无 CMake，使用直编验证。本次浮点结果使用上述 Python 环境核对，Humble 运行环境和编译链尚未复验。

这组边界输入用于逐格检查，未用来报告 CPU 收益。本机仍未找到 Humble 2.6.10 的对应 SDK 头文件，旧适配器的 `addScan` 与 `record_graph_commit` 仍是只读定位。真实图切面、非关键帧扫描关联和实车增量 CPU 尚未验证。第二阶段交付范围为上述投影库、回放及本地构建配置和说明，实际建图入口未接入。

## 第三段原子增量栅格

`FixedRaster::commit` 在单一所有者下按 `expected_revision` 接受同一切面的批次。批次包含锚姿态、按 support ID 的完整局部几何替换或删除、按 anchor ID 和 tile 坐标的完整 mask 替换或删除，以及可选的半开 lattice 范围。地图分辨率固定。首次提交公布栅格。之后每次成功提交递增切面 revision，像素和 extent 都相同时复用不可变栅格对象和栅格 version。栅格 version 是本实例内的序号，旧版的内容哈希 `grid_id` 继续由外层处理。

锚到成员的索引用于重投影。目标格索引分别计数各 O/F 成员，反向 bit 索引保存目标格与各 anchor-local bit 的关系，包括只部分覆盖的 bit。图修正发现占据相交时撤销这些 bit，再投影保留下来的 mask。在之后的删除或图修正中只能使用已经裁过的 mask。恢复自由需要调用方提交新的已资格化自由证据。过期切面批次被拒绝，同一切面内的扫描独立性由上游判定。

提交暂存受影响的成员、索引项、mask 和栅格，然后一起发布。脏 tile 包含旧或新成员完整贡献的格，使用对负坐标向下取整的 32×32 tile 坐标。脏 tile 可以变化而像素保持不变。只有像素或 extent 变化才复制不可变稠密栅格。范围只能扩大，发布 origin 由固定 lattice 原点和当前下界算出。旧限制为边长至多 65,536、总面积至多 1,048,576 格。超范围或过期切面保留上一完整结果。

### 第三段的范围

已对照旧 `workspace.py` 的 projection、`prepare/publish`，以及 `store.py` 的 `_prepare_fixed_graph`、`_invalidate_fixed_free` 和 `_finalize_fixed_tiles` 的 support 与 free tile 分支。旧版绑定 legacy 四边形、未绑定 legacy 底图、legacy live-mask 失效与显式 legacy 编辑均留在原有路径。旧 store 的扫描所有权、瞬时命中触发失效、support 撤销资格判断、provenance/revision 记录、归档／传输容量检查、导航及图切面持久化属于外层。新车端已有 stock 图继续使用其原有生成与读取路径。C++ 回放未接入旧 Python legacy 导入、现有地图保存读取或 ROS。

### 第三段回放

脚本校验实际导入的旧源码修订 `46e36e93fdd5047193ca7bcf738ca0569772e8b8`。以合成的已资格化输入进入实际 `MapReferenceStore._prepare_fixed_delta` / `_publish_fixed` 与 `_prepare_fixed_graph` / `_publish_fixed_graph`，由原始 `FixedRaster` 生成结果。回放 profile 只提供旧 admission 边界所需的标识，无生产标定参数。

20 次提交尝试中，18 次成功，另有一次超范围和一次过期切面。对照每次的全图像素、extent、对象是否复用、脏 tile 和保留的 free bits。用例包括独立锚重叠后撤除一项、移动墙导致部分自由失效、移动自由 tile 与旧墙相交、撤墙保持失效及新证据重确认、跨两个 tile 的单 tile 更新、脏 tile 与对象复用、无完整覆盖的 mask 更改、负向扩展、同批 support 与 free tile 写入，以及失败后用原 revision 重试。

```sh
old=../fix-motion-intentional-exit
n=minimal_vehicle/native
s=$(mktemp -d "${ORCA_CHAT_SCRATCH_DIR:?}/fixed-raster.XXXXXX")
oracle="$n/tests/fixed_raster_oracle.py"
python3 -B "$oracle" "$old" generate "$s/raster.trace"
python3 -B "$oracle" "$old" replay "$s/raster.trace" > "$s/raster.expected"

c++ -std=c++17 -O3 -DNDEBUG -ffp-contract=off -Wall -Wextra -Wpedantic -Werror \
  -I "$n" "$n/fixed_projection.cpp" "$n/fixed_raster.cpp" "$n/tests/fixed_raster_test.cpp" \
  -o "$s/fixed_raster_test"
"$s/fixed_raster_test" "$s/raster.trace" > "$s/raster.actual"
cmp "$s/raster.expected" "$s/raster.actual"

c++ -std=c++17 -O1 -g -ffp-contract=off -Wall -Wextra -Wpedantic -Werror \
  -fsanitize=address,undefined -fno-omit-frame-pointer \
  -I "$n" "$n/fixed_projection.cpp" "$n/fixed_raster.cpp" "$n/tests/fixed_raster_test.cpp" \
  -o "$s/fixed_raster_sanitized"
"$s/fixed_raster_sanitized" "$s/raster.trace" > "$s/raster.sanitized"
cmp "$s/raster.expected" "$s/raster.sanitized"
shasum -a 256 "$s/raster.trace" "$s/raster.expected" "$s/raster.actual" "$s/raster.sanitized"
```

| 内容 | SHA-256 |
| --- | --- |
| 栅格回放输入 | `f1c0b703f84f1f5f95b7d99a42d0464d2d4c4d3faefe18a2194175e9e3b493b6` |
| Python 冻结输出、C++ Release 及 ASan/UBSan 输出 | `335733bb97feeb23cf0d747711cc30a73252f8d8f8e8ea0ee7b1470c3efd5fc8` |

macOS 26.4（25E246）arm64、Apple Clang 21.0.0、CPython 3.14.4、Pydantic 2.13.0。本机无 CMake，新增 `fixed_raster` 和 `fixed_raster_test` 目标的源文件已用直编验证。前两段按各自命令重新生成，并重跑 Release 与 ASan/UBSan，原断言、输出摘要及第一段的角点例外均保持。SDK hook 验证在另一路进行。本轮无实车 CPU 结论。

## 第四段墙面关联与撤销

`GeometryTracker::update` 一次接收整帧已分类 beam。调用方传入原始 ROS stamp、steady 采样与接收时刻、旧语义的有效截止、源与几何标识，以及已经由原始 odom 补偿的 origin 和 endpoint。图锚和地图校正由调用方处理。参考或生命周期切换调用 `reset()`，track ID 和证据 revision 保持单调。缺少显式 `GeometryProfile` 时清空瞬态窗口并返回 `profile_missing`。

- 沿原束序，非 hit 或跨过按距离放宽的簇间隙时断开。关联样本最多 32 点，稳定输出保留所有当前端点与原 beam 序号。近邻关联需要双向唯一，覆盖同时检查方向、点数与轮廓尺度。候选超限会丢掉本帧关联，保持输入束完整。分裂、合并、丢失或竞争不直接撤销已发布 support。
- 稳定和运动窗口使用原始独立帧，保留采样与接收时刻的去重、观察数量、最短跨度与有效截止判定。墙面识别不再因扫描交付间隔超过 250 ms 清窗，也没有替代超时；同一源身份下停顿前后的真实等价观测可继续累计。局部平移只用于形状关联，稳定与运动残差取原始 odom 并结合误差包络。缺失或无效状态不会借用地图姿态补齐，无回波仍独立要求连续三帧。
- 调用方提交固定 support 后用 `bind_support` 绑定 ID。首次绑定表面保持固定，重绑和部分替换保留该参考。运动达到原窗口条件后报告需撤销的 support ID，换新 track ID 并重新累计稳定。空绑定结束该局部轨迹。绑定集合只反映当前 tracker 持有的归属。

### 第四段回放

从只读修订 `46e36e93fdd5047193ca7bcf738ca0569772e8b8` 导入实际 `scan_geometry.py` 和 `test_scan_geometry.py`，并逐文件校验与 Git 对象一致。记录器在调用原 `GeometryTracker` 和原断言时记录输入、绑定、reset 和逐帧输出。4 个原用例产生 124 帧和 127 个稳定轮廓，共含 9 帧无 profile 对照。对齐内容包括结果状态、证据 revision、track ID、首末原始 key、撤销 ID、当前绑定、beam 序号和全端点。端点按 17 位小数的科学计数法往返比较，覆盖比例和残差显示到小数后 12 位以吸收 libm 末位差异。绑定集合排序，稳定及撤销列表保持原顺序。

短位移停稳与持续移动均在原序列第 8 帧撤销，缓慢累计移动在第 70 帧撤销。独立墙面在同帧仍保留。容量用例完整输出 2,048 个端点，候选饱和时无稳定或撤销。回放中未发现需改变旧算法判定的异常。C++ 防御性边界要求 duration 可表示为 uint64 纳秒，关联 bin 坐标绝对值小于 2⁶²，hit 坐标有限；这些超出输入契约的情况未纳入这组对齐用例。

```sh
old=../fix-motion-intentional-exit
n=minimal_vehicle/native
s=$(mktemp -d "${ORCA_CHAT_SCRATCH_DIR:?}/geometry-tracker.XXXXXX")
oracle="$n/tests/geometry_tracker_oracle.py"
python3 -B "$oracle" "$old" "$s/geometry.trace" "$s/geometry.expected"

c++ -std=c++17 -O3 -DNDEBUG -ffp-contract=off -Wall -Wextra -Wpedantic -Werror \
  -I "$n" "$n/geometry_tracker.cpp" "$n/tests/geometry_tracker_test.cpp" -o "$s/geometry_tracker_test"
"$s/geometry_tracker_test" "$s/geometry.trace" > "$s/geometry.actual"
cmp "$s/geometry.expected" "$s/geometry.actual"

c++ -std=c++17 -O1 -g -ffp-contract=off -Wall -Wextra -Wpedantic -Werror \
  -fsanitize=address,undefined -fno-omit-frame-pointer \
  -I "$n" "$n/geometry_tracker.cpp" "$n/tests/geometry_tracker_test.cpp" \
  -o "$s/geometry_tracker_sanitized"
"$s/geometry_tracker_sanitized" "$s/geometry.trace" > "$s/geometry.sanitized"
cmp "$s/geometry.expected" "$s/geometry.sanitized"
shasum -a 256 "$s/geometry.trace" "$s/geometry.expected" "$s/geometry.actual" "$s/geometry.sanitized"
```

本机 Python 的默认路径缺少 pytest，实际冻结命令使用本机已有缓存的 pytest 9.1.1，保留 Python 自己的 Pydantic 依赖。

```sh
pytest_site="$HOME/.cache/uv/archive-v0/VkZLsb8xIoxfWAvL/lib/python3.12/site-packages"
python3 -B -c 'import runpy,sys; sys.path.append(sys.argv.pop(1)); sys.path.insert(0, "minimal_vehicle/native/tests"); runpy.run_path(sys.argv.pop(1), run_name="__main__")' \
  "$pytest_site" "$oracle" "$old" "$s/geometry.trace" "$s/geometry.expected"
```

| 内容 | SHA-256 |
| --- | --- |
| 几何回放输入 | `548b702c35316fbe2139803539931940c6e662b30c5b730e4a95cea1f4e0a999` |
| Python 冻结输出、C++ Release 及 ASan/UBSan 输出 | `28b1361fe68157d86c1d14e1861af3f31e6b60219275b9603781c3adff659b2f` |

macOS 26.4（25E246）arm64、Apple Clang 21.0.0、CPython 3.14.4、Pydantic 2.13.0。两种直编模式均通过，新 CMake 目标为 `geometry_tracker` 和 `geometry_tracker_test`，本机无 CMake。前三段也按原断言重跑 Release 和 ASan/UBSan，摘要一致。旧测试注入的合成 profile 只用于回放。本段仍缺 `FixedEvidenceConsumer` 的完整暂存、资格与提交编排，实际建图接入和整机 CPU 尚未验证。

## 第五段整帧证据提交

`StableEvidence` 接收已验证的完整图切面及与其匹配的整帧扫描。图切面用来选择当前 anchor poses，扫描提供触发 anchor、原始 odom basis 和采样。调用方用当前固定切面 revision 提交，并负责上游扫描与来源资格化。公开入口默认不读取旧截止时间，回放可显式开启几何窗口的历史截止。原始 stamp、独立采样、跨度和 max-gap 仍参与原窗口判断。无 profile 的帧只计算合格自由证据。

- 几何窗口产出稳定轮廓和运动撤销。归属从上一已提交切面的局部投影索引查询。唯一重合的完整关联可复用 support，歧义和疑似位移保持未决。新 support 保存触发锚局部的全部点和格，摘要只服务后续关联。
- 自由窗口从上一切面稠密格中心查先验，当前占据格为 5，其他为 0。合格格写入 32×32 mask。清墙只使用本帧新增观测的完整自由覆盖，逐个局部 support cell 检查其四边形及关联端点投影。瞬时 hit 可失效旧自由 bit，但自身只参与失效。第一段在混合方向精确角点终止于真正命中的修正继续生效。
- 几何窗口、自由窗口、support 版本及归属先暂存，通过一次 `FixedRaster` 提交后发布。失败保留上一已提交状态。整帧只尝试一次，旧服务的容量退化分支、pending motion-only 批次和旧服务已接收失败 scan 的前沿属于外层。重复或逆序的已提交 stamp 保持原结果。图修正使已遮挡自由 bit 保持失效，reference generation 改变时重置瞬态窗口。

本段验证前提为明确的空初态及回放期间产生的几何支持。legacy 底图与恢复认领、旧 store 的归档／传输容量计费、全套来源或辅助传感器资格校验、tile provenance 和归档内容哈希仍由外层处理。ROS/SDK 桥接、产品绑定、现有地图保存兼容和整机 CPU 在后续阶段验证。

### 第五段回放

通过实际旧 `ActiveMap.accept_scan`、`FixedEvidenceConsumer.consume`、`Store` 提交和真实图切面修正生成冻结结果。旧 `test_scan_geometry.py` 的原始 `episode_frame` 提供有效扫描，组合了既有生产用例的稳定、短暂遮挡、移动、另一锚水平自由射线等已批准输入。旧 profile 的合成值仅用于回放。三个场景依次检查稳定→遮挡→重绑→移除→重建→合格自由局部清墙，已明确种入一份墙面后的无 profile 自由层与回环失效，以及重复＋真实超限回滚。失败帧中单独加入一条未见自由射线，随后两条同位置有效观测仍不足以产生自由，检验被拒绝的置信窗口未泄漏。

62 个扫描提交、7 个图切面、一次重复和一次超限共逐项对照 71 个状态。逐项比较全图 O/F/U、extent、栅格对象是否复用、切面与证据 revision、support anchor/首末 key 序号/创建更新 revision/全部局部端点和格、保留的自由 mask、脏 tile 和绑定。随机旧 support UUID 与 graph reference generation 只在回放文本中按出现顺序命名，真实旧 store 仍使用原值。

```sh
old=../fix-motion-intentional-exit
n=minimal_vehicle/native
s=$(mktemp -d "${ORCA_CHAT_SCRATCH_DIR:?}/stable-evidence.XXXXXX")
oracle="$n/tests/stable_evidence_oracle.py"
python3 -B "$oracle" "$old" "$s/stable.trace" "$s/stable.expected"

c++ -std=c++17 -O3 -DNDEBUG -ffp-contract=off -Wall -Wextra -Wpedantic -Werror \
  -I "$n" "$n"/{free_evidence,fixed_projection,fixed_raster,geometry_tracker,stable_evidence,stable_checkpoint}.cpp \
  "$n/tests/stable_evidence_test.cpp" -o "$s/stable_evidence_test"
"$s/stable_evidence_test" "$s/stable.trace" > "$s/stable.actual"
cmp "$s/stable.expected" "$s/stable.actual"

c++ -std=c++17 -O1 -g -ffp-contract=off -Wall -Wextra -Wpedantic -Werror \
  -fsanitize=address,undefined -fno-omit-frame-pointer -I "$n" \
  "$n"/{free_evidence,fixed_projection,fixed_raster,geometry_tracker,stable_evidence,stable_checkpoint}.cpp \
  "$n/tests/stable_evidence_test.cpp" -o "$s/stable_evidence_sanitized"
"$s/stable_evidence_sanitized" "$s/stable.trace" > "$s/stable.sanitized"
cmp "$s/stable.expected" "$s/stable.sanitized"
shasum -a 256 "$s/stable.trace" "$s/stable.expected" "$s/stable.actual" "$s/stable.sanitized"
```

本机的旧用例依赖仍用第四段记录的 pytest 缓存。实际冻结命令为 `python3 -B -c 'import runpy,sys; sys.path.append(sys.argv.pop(1)); sys.path.insert(0, "minimal_vehicle/native/tests"); runpy.run_path(sys.argv.pop(1), run_name="__main__")' "$pytest_site" "$oracle" "$old" "$s/stable.trace" "$s/stable.expected"`。macOS 26.4 arm64，Apple Clang 21.0.0，CPython 3.14.4，Pydantic 2.13.0，pytest 9.1.1。本机无 CMake，两个模式均直编通过。前四段原回放在 Release 和 ASan/UBSan 重跑通过，保持原摘要。

| 内容 | SHA-256 |
| --- | --- |
| 两次独立生成的回放输入 | `3d55f5915ba51505e195f2b403c79b4061d0aa6de751f2f6da577fdd26069904` |
| Python 冻结输出、Release、ASan/UBSan 与差分候选 | `bab7d99a9eca56db8fbf3961cdfb21806e89158d86294d44f95655b7437f1c6d` |

### 自由窗口差分候选

本轮提交代码复制整份自由置信窗口。几何暂存复制轨迹元数据并共享不可变表面。实测的自由窗口候选保留原射线与置信算法，只暂存被本帧触及的已有格及新增节点。栅格提交成功之后覆盖已有值并合并节点，失败丢弃差分。候选需要另改 `free_evidence.hpp/.cpp`，超出本轮四个旧核心文件的改动范围，因此仅提供在 `$ORCA_CHAT_SCRATCH_DIR/stable-evidence-sparse-candidate.patch`。补丁 SHA-256 为 `32cf2a9f30ad74886d1ac9c8d67ac030cd079a767224ad10c869107d7412b4bb`。

候选使用同一 Release 参数和完整回放，通过 `cmp "$s/stable.expected" "$s/sparse.actual"` 后计时。每个进程从同一文本解析并重放三个场景 120 遍，计时轮关闭诊断打印。只对比整窗暂存与自由差分暂存，进程 CPU 为 user 加 sys。

```sh
experiment="$s/candidate"
mkdir -p "$experiment/$n/tests"
cp "$n"/*.hpp "$n"/*.cpp "$experiment/$n"
cp "$n/tests/stable_evidence_test.cpp" "$experiment/$n/tests"
(cd "$experiment" && git apply "$ORCA_CHAT_SCRATCH_DIR/stable-evidence-sparse-candidate.patch")
c++ -std=c++17 -O3 -DNDEBUG -ffp-contract=off -Wall -Wextra -Wpedantic -Werror \
  -I "$experiment/$n" \
  "$experiment/$n"/{free_evidence,fixed_projection,fixed_raster,geometry_tracker,stable_evidence,stable_checkpoint}.cpp \
  "$experiment/$n/tests/stable_evidence_test.cpp" -o "$s/stable_sparse"
"$s/stable_sparse" "$s/stable.trace" > "$s/sparse.actual"
cmp "$s/stable.expected" "$s/sparse.actual"
/usr/bin/time -p "$s/stable_evidence_test" "$s/stable.trace" 120
/usr/bin/time -p "$s/stable_sparse" "$s/stable.trace" 120
```

| 轮次 | 运行顺序 | 整窗 CPU 秒 | 差分 CPU 秒 |
| --- | --- | ---: | ---: |
| 1 | 整窗 → 差分 | 2.02 | 1.91 |
| 2 | 差分 → 整窗 | 1.96 | 1.83 |
| 3 | 整窗 → 差分 | 1.95 | 1.83 |

这批等输出合成回放中，候选 CPU 低约 5.4%–6.6%。旧 Python 回放还包含已接收扫描的资格、归档编码容量和测试夹具成本，本轮没有同工作量的 Python 与 C++ CPU 数字。以上为本地核心实测，整机和实车增量 CPU 尚未测量。

## 本地固定 checkpoint

`StableEvidence::capture_checkpoint()` 导出一次提交后的成员、原 lattice 与半开 extent、完整锚表、证据 revision 和 support ID 高水位。`encode_checkpoint()` 写入版本 1 的小端二进制，保留 binary64 坐标；`decode_checkpoint()` 检查版本、长度和成员边界。恢复入口接收调用方已核验的 loaded graph，逐一核对锚 ID、位姿与 digest，再在独立实例中重建栅格。若重建尺寸、行优先 O/F/U 校验值或最终自由 mask 不一致，拒绝该存档。栅格内容校验使用 FNV-1a 64，SQLite 对整个 payload 与图文件使用 SHA-256 做配对校验。

局部格删除、撤销的 support 和失效的自由 bit 由当前成员及最终 mask 的缺席表达。恢复重建索引时不重放射线。绑定、几何稳定与运动窗口、自由计数及上一帧时间都重新起步。evidence revision 与 support ID 高水位持续，旧 graph 序号和 cut revision 留在历史记录中，新 owner 使用 loaded graph 的 live 身份和本地 cut revision。

`MapStorage.save_fixed()` 接收 native payload 及调用方提供的图切面元数据、两份图文件和 payload 的 SHA-256。在同一 SQLite 事务中写 stock 行与可选扩展，通过选图 generation 和先前 checkpoint ID 拒绝过期提交。存储层检查编码头和摘要，完整成员与加载后锚表由 C++ 解码、重建和未来的 SDK 调用方核验。读取以 map ID 和 checkpoint ID 联合匹配扩展。较新 stock 写者留下的旧扩展自动忽略；没有匹配扩展时原 stock 提取与恢复照常。现有匹配扩展受到保护，缺少固定切面的保存不能覆盖上一组。现有 `mapping.py` 与 `slam_io.py` 仍使用 stock 路径，本轮不签发 SDK 收据。

### 验证

用第五段的旧 (46e36e9) oracle 和相同冻结输入，按上节命令以 Release 及 ASan/UBSan 构建包含 `stable_checkpoint.cpp` 的原测试。另打开保存重建分支。

```sh
"$s/stable_evidence_test" "$s/stable.trace" --checkpoint "$s/checkpoint.bin" > "$s/roundtrip.actual"
"$s/stable_evidence_sanitized" "$s/stable.trace" --checkpoint "$s/checkpoint.sanitized.bin" \
  > "$s/roundtrip.sanitized"
cmp "$s/stable.expected" "$s/roundtrip.actual"
cmp "$s/stable.expected" "$s/roundtrip.sanitized"
cmp "$s/checkpoint.bin" "$s/checkpoint.sanitized.bin"

PYTHONPATH=.:contracts/src:minimal_vehicle/tests python3 -B -m unittest -v \
  test_mapping.CheckpointStorageTests \
  test_mapping.MappingTests.test_create_switch_stale_callback_replay_and_delete \
  test_mapping.MappingTests.test_save_failure_switch_failure_and_restart \
  test_mapping.MappingTests.test_snapshot_reuses_fixed_map_scan_deadline_until_switch \
  test_raster.RasterTests
```

macOS arm64，Apple Clang 21.0.0，CPython 3.14.4，SQLite 3.51.0。本机无 CMake，以上 C++ 使用直编。第五段 71 个原始状态及保存重建分支均保持旧输出 SHA-256 `bab7d99a9eca56db8fbf3961cdfb21806e89158d86294d44f95655b7437f1c6d`，最终二进制两种构建一致，SHA-256 为 `88ad578c78f10fdc32bc8aa731ea5dd9bffc423953d2bab4cc44a19850569409`。回放比较三态格、最终 mask、锚、support IDs 与完整成员字段，覆盖加载锚不符、负向范围扩大会保留原 lattice、失效 bit 重启后再移开障碍不复活，以及重启不能促成未完成的墙面和自由窗口。用真实 C++ 输出配合模拟图文件与来源摘要，实测 SQLite 写入和读回的 payload 逐字节一致。

9 项定向 Python 测试通过。SQLite 触发器在扩展更新处拒绝写入，上一图文件、栅格身份、checkpoint ID 和扩展仍成对保留。另验证较新 stock 行、CAS 失配、摘要不符和 stock 覆盖保护。扩大到全部 `MappingTests` 时，其中的 WebSocket 心跳用例因本机沙箱拒绝绑定 loopback 而未完成。真实 SDK 同切面收据、已加载锚表及上车存档恢复待后续验证，整窗暂存保持，差分补丁仍为候选。
