# 当前实车项目自有 Launch Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. 原Agent顺序实施、负责人review；不派子Agent，不并行改共享helper/测试文件。Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 当前实车由项目显式装配motion与Astra Node，根除重复camera TF动作触发的motion 3/3退出，保留原控制与恢复边界。

**Architecture:** 使用已安装驱动/SDK/车型资源和厂家参数数据，替换厂家launch include；新helper仅负责ROS动作装配。manager、vehicle_core、vendor_ros_setup及underlay不改，相机仍默认off、仅当前run显式开启。

**Tech Stack:** Python 3.10、ROS 2 Humble launch/launch_ros、现有Pydantic/PyYAML、pytest、Ruff、mypy；不安装新依赖。

**Spec:** [已获用户“可以”批准的方案A](../specs/2026-12-02-project-owned-hardware-design.md)。设计状态已更新为已批准；本派单已批准方案A与包含计划的10路径，不能因此重复询问执行方式。负责人已亲审本计划并发出准确实施指令；按本计划顺序实施，不重复询问批准。

## Global Constraints

- 原分支 `fix/motion-intentional-exit`，基线 `496683c26f89f3b78aec01d1093be41450cd6d15`；不改名、不cherry-pick、不提交推送。
- 当前窄支持 `senior_4wd_dl + stm32 + ls_N10Plus_uart + astra`，ultrasonic_avoid=false；不新增全车型/双雷达/外置IMU平台。
- 不复制driver/消息/SDK/URDF/mesh，不执行或运行期解析厂家Python/XML launch，不创建description包；169＋L搬迁方案已作废。
- 保留标准 `/cmd_vel` 唯一owner、`/odom`、`/imu/data_raw`、`/scan`、原TF/标定和既有launch参数覆盖；无占位进程、无exit0通用豁免、无第二套respawn/重试。
- 保留initial+3预算、权限/身份/source/epoch/deadline、owned cleanup与串口deleted观察。兼容代码明确标 `//Compatible`，不以宽dict/Any/cast穿透配置或SDK边界。
- 原三文件未绿补丁在实施前保持冻结；实施获准后按任务1/3替换不再需要的特例，不恢复整个文件而误删有效逻辑。worker scratch中已有独立patch与SHA清单。

## 文件与接口边界（合计10：新增4、修改6、删除0）

| 分类 | Create | Modify |
| --- | --- | --- |
| 产品 | `ros2/src/senior_robot/senior_robot/hardware_launch.py` | `ros2/src/senior_robot/launch/safety_motion.launch.py`、`ros2/src/senior_robot/launch/camera_demand.launch.py`、`ros2/src/senior_robot/senior_robot/vendor_launch.py` |
| 测试 | 无 | `ros2/tests/test_launch_recovery.py` |
| 配置/构建 | `ros2/src/senior_robot/config/astra_capture.yaml` | `ros2/src/senior_robot/setup.py`、`ros2/src/senior_robot/package.xml` |
| 文档 | 既有未提交设计文档、本文，各1 | 无 |

新helper只提供 `motion_hardware_nodes(context: LaunchContext) -> list[Node]` 和 `astra_capture_node(context: LaunchContext) -> Node` 两个装配入口。真实ROS类型直接导入，不引入自制成功action/protocol来隐藏SDK问题；manager不导入该helper。内部可用小型Pydantic模型解码选择/六元组，模型外的SDK参数出口限定 `RosScalar = str | bool | int | float`、`RosParameter = RosScalar | list[str] | list[bool] | list[int] | list[float]`。

共用内部边界 `_ros_parameters(path: Path, node_path: tuple[str, ...]) -> dict[str, RosParameter]`：`yaml.safe_load`结果先视作object，逐层验证所需节点结构，再严格解码ROS标量/同类数组与有限浮点；不能把任意嵌套YAML映射交给Node。读取配置错误带文件/字段路径，禁止输出整份运行环境或秘密。车型选择/TF模型的未知厂家字段可忽略，但必要字段不得默认成其它车型。

## Review Focus

1. 启动参数覆盖/不同YAML来源被丢失：任务1的同一正向装配测试使用自定义路径与显式选择覆盖，确认override优先、EKF选择与state publisher开关保留。
2. 雷达模板默认M10P或namespace层级错位：任务1同一场景用M10P模板，断言实际Node最终为N10Plus、x10与UART配置，不能依赖driver静默默认。
3. 图像流默认false或camera TF归属丢失：任务2检查自有参数映射和capture/remap，不能仅成功构造Node就算图像配置正确。
4. 错误配置半启动或camera未启用却阻止motion：任务1错误用例清楚拒绝不支持车型/缺关键TF；同一正向fixture的未用camera配置不参与motion资格，任务2仅capture时验证astra。
5. 去掉skip时误删lidar health或放宽常驻退出：任务3将原特例负例改为真实report_ros_exit的exit0/7保护，并执行既有路由/deletedserial/预算/身份回归。

---

## Task 1：当前实车motion显式装配，消除重复TF

**Files:** Create `hardware_launch.py`；Modify `safety_motion.launch.py`、`vendor_launch.py`、`package.xml`；Test仅 `ros2/tests/test_launch_recovery.py`。

**Interfaces:** 产出 `motion_hardware_nodes(context: LaunchContext) -> list[Node]`；safety的 `_nodes(context)` 调用它，原项目节点/导航include保持。底盘/雷达及标准长期硬件动作显式 `prefix=vendor_launch.restart_prefix()`，继续走原run_node/provider身份；不改prefix模块路径。

- [ ] **1. 先写失败回归 `test_current_vehicle_motion_actions` 与 `test_current_vehicle_configuration_error`。** 复用本文件临时目录/monkeypatch；参考既有 `ros2/tests/test_mapping.py::mapping_launch` 的构造器记录方式，但只在本文件放最小局部fixture，不复制整个测试框架、不执行动作。调用真实helper和safety装配函数，assert返回的硬件动作均为Node且无厂家Include；断言下表内容、4个静态TF、无base_to_camera、无外置IMU。fixture路径与默认部署前缀不同，设置M10P模板，最终值仍应来自实际选择/覆盖；同时确认safety原项目节点仍在，navigation非空时只保留项目include。
- [ ] **2. 运行红测并记录真正失败原因。** 用下文既有venv/当前源码环境执行 `"$MOTION_PY" -m pytest ros2/tests/test_launch_recovery.py -k 'current_vehicle_motion_actions or current_vehicle_configuration_error' -q`。应因尚无新装配入口/未移除vendor include失败；不能把收集错误或缺依赖当症状复现。
- [ ] **3. 实现helper与safety接线。** 用ament share定位安装数据；必要配置先解码验证再返回actions，原launch覆盖按下表处理，读取数据不启动Node。移除原vendor GroupAction/两份厂家include，恢复真实 `vehicle_core.lifecycle_events.report_ros_exit` 的导入。原scan/safety节点的prefix、参数和导航参数不变。
- [ ] **4. 退役未绿skip特例。** vendor_launch删除 `_duplicate_camera_transform`、main中的skip return0和未绿 `report_motion_exit`；保留restart_prefix、run_node、module_id/chassis/lidar判定、_deleted_serial、原异常返回码。main执行真正命令，不新增常驻占位或日志识别分支。
- [ ] **5. 只补本任务实际runtime依赖并重跑任务1测试。** package.xml声明launch/launch_ros、标准robot_localization/robot_state_publisher/joint_state_publisher与已安装turn_on_wheeltec_robot/lslidar_driver/wheeltec_robot_urdf依赖，已有声明不重复。该步骤不运行rosdep安装，不强行用系统包覆盖厂家underlay。定向回归PASS后保存actual diff交负责人阶段审阅，不commit。

### motion字段/动作的确定行为

| 输入/动作 | 实施值及覆盖 |
| --- | --- |
| 选择来源 | `wheeltec_param_yaml`、`imu_mode_yaml`、`lidar_type_yaml`默认各为安装turn_on_wheeltec_robot/config/wheeltec_param.yaml，仍可独立指定；`robot_model_yaml`默认同包robot_model.yaml。`car_mode`/`imu_mode`/`lidar_type`显式非空launch值优先于对应文件，否则读文件。只支持当前组合，不支持的值ValueError，不静默回落 |
| state / EKF参数 | 保留`start_state_publisher`默认true；`carto_slam`/`robot_nav`默认false，按原lower()==true解释，carto优先nav；对应 `carto_ekf_filter_node`/`nav_ekf_filter_node`/`ekf_filter_node`与安装ekf_carto/ekf_nav/ekf.yaml。保留原参数声明/默认及CLI覆盖，不把同一文件路径替换成常量 |
| 底盘 | package=turn_on_wheeltec_robot，executable=wheeltec_robot_node，output=screen；usart_port_name=/dev/wheeltec_controller、serial_baud_rate=115200、robot_frame_id=base_footprint、odom_frame_id=odom_combined、cmd_vel=cmd_vel、akm_cmd_vel=none、product_number=0、odom_x/y_scale与odom_z_scale_positive/negative均1.0；car_mode来自选择，ultrasonic_avoid=false。保持已安装实际base_serial中的对应有效覆盖，ranger_avoid_flag是installed base_serial真实driver参数，保留非空launch bool覆盖优先，否则car_cfg值（当前false） |
| STM32 / EKF | 底盘remappings=[]；不启动H30/N300pro/imu_container。标准robot_localization/ekf_node读取选定参数文件，remappings=[('/odometry/filtered','odom_combined')]；不改/odom输入或增加第二odom TF发布者 |
| URDF | start_state_publisher=true时标准robot_state_publisher读取安装wheeltec_robot_urdf/urdf/senior_4wd_dl_robot.urdf；robot_description使用已安装plain URDF的原UTF-8文本，经 `ParameterValue(urdf.read_text(encoding='utf-8'), value_type=str)`传入，不执行外部展开进程；同启joint_state_publisher。false时不启动这两个节点，不创造camera替代TF；URDF存在性明确校验 |
| 4个静态TF | parent=base_footprint，name/child依次base_to_link/base_link、base_to_gyro/gyro_link、base_to_laser/laser、base_to_radar/radar；六元组按x,y,z,yaw,pitch,roll分别为 `[0,0,0.0593,0,0,0]`、全0、`[0.15699,0.00201,0.14652,0,0,0]`、`[0,0,0.3,0,0,0]`，运行时读robot_model当前车型字段。不存在camera动作；URDF的camera_joint仍唯一拥有camera_link |
| 雷达 | Node(package='lslidar_driver', executable='lslidar_driver_node', name='lslidar_driver_node', namespace='x10')；读安装lslidar_driver/config/lslidar_x10.yaml的('x10','lslidar_driver_node','ros__parameters')，保留原有效参数，覆盖lidar_model='N10Plus'、serial_port为x10.lidar_port、angle_disable_min/max为配置数组[0]。模板lidar_type=X10、frame_id=laser、laserscan_topic=/scan保持；460800由真实N10Plus驱动分支选择，不发明新baud参数。不能漏掉vendor include此前的覆盖 |

正向主场景中再用显式选择覆盖含不同选择值的fixture文件，并检查state=false与carto/nav优先关系，沿同一fixture复用断言。错误用例仅参数化 `unsupported_car_mode` 与 `missing_base_to_laser`：assert ValueError指出字段，未返回任何可执行actions。当前ultrasonic_avoid=true同属不支持的装配条件，清楚失败，不启动未知超声波include；不另铺硬件矩阵。

## Task 2：Astra直接capture，保留已有按需/压缩边界

**Files:** Modify同一 `hardware_launch.py`、`camera_demand.launch.py`、`test_launch_recovery.py`、`package.xml`；Create `config/astra_capture.yaml`；Modify `setup.py`。

**Interfaces:** 产出 `astra_capture_node(context: LaunchContext) -> Node`；camera_actions(context)仅在component=capture返回此Node。复用 `_ros_parameters` 解码 `astra_capture.yaml` 的('/**','ros__parameters')；参数出口为 `dict[str, RosParameter]`，本相机参数限定已知标量，不转交整个未解码YAML。

- [ ] **1. 写失败回归 `test_astra_capture_and_compression_actions`。** 沿任务1局部构造fixture，调用真实camera_actions：capture仅一个Astra Node，无厂家include；参数、namespace/name、内部TF开关和点云remap如下面。沿同一用例分别构造jpeg/depth_compressed分支，断言原rate limiter/republish输入输出与JPEG85保持；这些分支不调用capture helper、不读取camera配置。红测用 `"$MOTION_PY" -m pytest ros2/tests/test_launch_recovery.py::test_astra_capture_and_compression_actions -q`，预期旧include或缺新参数失败。
- [ ] **2. 对照已安装Astra参数后写有限项目YAML。** 只读负责人提供的安装astra.launch.xml文本/有效参数，不执行/加载厂家launch；与现有资料/源码默认逐值比对并记录来源。若尚缺安装的有效校准URL/QoS/设备选择材料，向负责人索取该具体只读信息，不worker SSH、不按空值猜测；不会回退去搬driver。数据齐备后按下面映射写项目参数，不复制整份XML。正常值与launch覆盖有差异时保留明确覆盖优先，不用driver默认enable=false。
- [ ] **3. 实现入口并安装配置。** capture读取安装wheeltec_param的camera_mode，只接受astra；unsupported时ValueError，仅capture请求触发该校验。Node(package='astra_camera', executable='astra_camera_node', name='camera', namespace=camera_name)，参数camera_name默认camera；保留('/camera/depth/color/points','/camera/depth_registered/points')的等价camera_name展开。setup.py的share/senior_robot/config加入astra_capture.yaml；package.xml加入实际astra_camera依赖。其它两个压缩分支及外层服务命令/prefix完全不改。
- [ ] **4. 复用launch参数覆盖并绿测。** 自有YAML是参数默认值；原capture XML公开的camera_name、设备/流/QoS/TF/校准等标量launch覆盖继续有效，按已知键的原类型转换（明确bool/int/float/str），不能把字符串'false'当真。不新增任意参数透传接口。重跑新场景以及下文既有CameraDemand/current-run回归，保存diff供负责人review，不commit。

### 自有camera参数映射

`astra_capture.yaml`使用标准 `/**: {ros__parameters: ...}`；节点作用域仍为/camera/camera，YAML只用于此capture Node。所需默认值：camera_name=camera、use_uvc_camera=false；color/depth/ir的width=640、height=480、fps=30、enable=true；enable_point_cloud=true、enable_colored_point_cloud=false；publish_tf=true、tf_publish_rate=10.0；depth_registration=false、color_depth_synchronization=false。保留原flip=false、*_qos/*_camera_info_qos='default'、设备选择serial_number/product_id/vendor_id/device_num、connection_delay和校准URL、点云QoS/日志/原viewer开关的实际有效值；XML未显式覆盖的driver参数不凭空扩成另一套配置。

camera_link_frame_id与各流/optical frame沿既有camera_name派生和实际覆盖；publish_tf保留相机内部TF，绝不新增base_to_camera。camera_name显式覆盖时同步改变namespace/点云remap，参数值按原公开arg类型解码；校准URL仅配置引用，不复制标定文件、不改SDK内参。YAML大小由实际必要参数决定，不加入全型号Astra分支。

## Task 3：定向验证、安装来源与负责人实车正常启动验收

**Files:** Modify仅 `ros2/tests/test_launch_recovery.py` 的旧未绿测试迁移；不为验证新增repo工具/测试文件。日志、零执行SDK检查脚本及报告放worker持久scratch，不进Git。

- [ ] **1. 改写原未绿测试为 `test_motion_member_exit_still_shuts_down`（code=0/7）。** 删除仅针对已退役report_motion_exit的skip测试/负例；使用真实 `vehicle_core.lifecycle_events.report_ros_exit`、LifecycleEvents管道与context事件收集模式，motion_stack且未shutdown时两种退出都记录pid/code并发Shutdown。复用 `tests/integration/test_runtime_fault_isolation.py::test_launch_exit_only_reports_lifecycle` 的模式，不修改该文件；其原测试无motion boundary，不能替代本断言。原vendor lidar/chassis路由、deletedserial测试保留。
- [ ] **2. 完成以下定向命令并保留红绿日志、版本与当前源码来源。** 本机无ROS时可用局部SDK构造替身核查动作参数，明确标替身；缺SDK/能力skip单列，不安装依赖、不把未执行标绿。新增场景做一次移除对应装配修复的红测或已保存原红测对照，确认断言能抓住真实回归，恢复后再绿测。

```sh
# 从本任务checkout根运行；复用现有解释器，不重新创建环境。
MOTION_PY='/Users/zhangshunjun/Wheel 机器人/senior-robot-control/.venv/bin/python'
export PYTHONPATH="$PWD:$PWD/contracts/src:$PWD/senior_control/src:$PWD/ros2/src/senior_robot"
"$MOTION_PY" -c 'import sys, importlib.metadata as m; import senior_robot.vendor_launch as v; print(sys.version); print(v.__file__); print({n:m.version(n) for n in ("pytest","ruff","mypy","pydantic","PyYAML")})'
"$MOTION_PY" -m pytest ros2/tests/test_launch_recovery.py -q
"$MOTION_PY" -m pytest tests/unit/test_hardware_reconnect_ownership.py -k 'budget_survives_owner_rebuild or cleanup_unproven or owned_registry_never_signals or managed_leaf_has_no_second' -q
"$MOTION_PY" -m pytest senior_control/tests/test_camera_demand.py tests/integration/test_runtime_fault_isolation.py -k 'camera_shared_until_last or compression_consumer_does_not_restart or video_offer_is_bound_to_service_run' -q
"$MOTION_PY" -m pytest senior_control/tests/test_docker_start_helper.py::test_camera_leaf_recovers_without_restarting_helper_owners tests/unit/test_motion_core_exit_deadline.py tests/unit/test_motion_core_handoff.py -q
"$MOTION_PY" -m ruff check ros2/src/senior_robot/senior_robot/hardware_launch.py ros2/src/senior_robot/senior_robot/vendor_launch.py ros2/src/senior_robot/launch/safety_motion.launch.py ros2/src/senior_robot/launch/camera_demand.launch.py ros2/src/senior_robot/setup.py ros2/tests/test_launch_recovery.py
"$MOTION_PY" -m ruff format --check ros2/src/senior_robot/senior_robot/hardware_launch.py ros2/src/senior_robot/senior_robot/vendor_launch.py ros2/src/senior_robot/launch/safety_motion.launch.py ros2/src/senior_robot/launch/camera_demand.launch.py ros2/src/senior_robot/setup.py ros2/tests/test_launch_recovery.py
"$MOTION_PY" -m mypy --follow-imports=silent ros2/src/senior_robot/senior_robot/hardware_launch.py ros2/src/senior_robot/senior_robot/vendor_launch.py
git diff --check
```

沿用项目pytest当前源码pythonpath配置。mypy如报本机缺launch_ros/Humble类型，单列环境缺项与项目错误，不扩大ignore/Any/cast，也不改pyproject逃避；在负责人提供的真实SDK环境补该边界验证。新文件需另做no-index diff --check，返回1且无诊断表示新增差异，不误判为已通过类型检查。

| 实际新增/改写场景，均在test_launch_recovery.py | 对应结果 |
| --- | --- |
| 新test_current_vehicle_motion_actions | 本次BUG主回归，合并当前硬件选择/模板覆盖/车型URDF/4TF/原启动覆盖与无厂家include断言 |
| 新test_current_vehicle_configuration_error | 不支持车型、缺base_to_laser两种明确错误，不返回可执行动作 |
| 新test_astra_capture_and_compression_actions | 直接capture、原参数/内部TF/remap、压缩分支及覆盖类型 |
| 改写test_motion_member_exit_still_shuts_down | 取代原未绿skip场景，真实exit0/7保护 |

复用不改的nodeid：`ros2/tests/test_launch_recovery.py::test_vendor_observer_is_lidar_only`、`::test_vendor_deleted_serial_observation_requires_exact_device_and_readable_fd`、`::test_deleted_serial_owner_cleans_before_retry_even_after_exit_zero`；`tests/unit/test_hardware_reconnect_ownership.py::test_budget_survives_owner_rebuild_and_only_fresh_health_clears`、`::test_cleanup_unproven_never_grants_replacement_or_manual_reset`、`::test_owned_registry_never_signals_reused_or_foreign_pid`、`::test_managed_leaf_has_no_second_retry_budget`。CameraDemand默认无子进程/共享capture/当前run隔离由上面已核对名称的既有回归覆盖，不重写其管理逻辑；deadline和handoff文件保留原source/epoch保护断言。

- [ ] **3. 提供真实Humble零执行Action检查脚本。** 写scratch `hardware-actions-humble-check.py`，由负责人在现有Humble解释器/underlay+项目overlay下运行。只构造LaunchContext、调用两个新入口、检查返回值是实际launch_ros.actions.Node，公开node_package/node_executable显示必要成员且static_transform_publisher为4；不调用Node.execute/visit/Command.perform/LaunchService/rclpy.init，不读取私有参数属性。构造真实ProcessExited(action=上述长期Node, name=诊断名, cmd=诊断argv, cwd=None, env=None, pid=虚拟正整数, returncode=0/7)，用真实report_ros_exit与记录emit_event_sync的LaunchContext验证Shutdown事件；无进程spawn或控制命令。参数值详细断言留在构造器边界测试，不能为了SDK脚本访问私有字段/绕过类型。记录真实模块路径与构造结果，不能将其称硬件运行通过。
- [ ] **4. 负责人亲审actual diff后执行安装来源/正常启动验证，开发Agent不执行。** 现有环境中依次source /opt/ros/humble/setup.bash、原vendor_ros_setup、项目环境；用现有解释器在ros2目录执行 `../.venv/bin/python -m colcon build --packages-up-to senior_robot --cmake-args -DBUILD_TESTING=OFF`，再source install/setup.bash。不自行rosdep安装/升级；先核对helper、astra_capture.yaml、两个项目launch安装内容及来源，驱动/SDK/URDF仍来自原underlay；核对package依赖/配置资源随安装存在。然后由负责人在获准窗口正常启动service，确认无base_to_camera/skip短进程、无其引发的Shutdown/3次重试、scan/odom与TF单一owner正常；相机默认off，当前run开启后核对流和内部TF/点云remap，关闭回收原owner。此步不自动故障注入真实底盘，不以日志静默替代话题与资源证据。
- [ ] **5. 交付而不提交。** 持久scratch保存10路径actual diff/各文件SHA、命令版本/红绿与skip日志、真实SDK和实车证据或未验范围，负责人逐段审阅。配置/参数/路径如需超10范围，先准确报路径与原因；不顺带网页或manager/vehicle_core改动。

## 自审与交接

已对照批准设计自审：任务1覆盖安装数据/CLI覆盖、当前硬件和单TF owner、根因去除；任务2覆盖显式capture和有限参数、默认off/current-run与压缩保留；任务3覆盖真实常驻退出、原owner/预算/串口/source时效、安装/SDK/实车证据边界。两个新入口与窄参数解码签名全篇一致，无源码/SDK搬迁和去underlay步骤，共享文件顺序修改。

本计划已获负责人实施授权；执行结果按实际本地日志与待负责人验证边界分别记录，缺SDK或未执行不标通过。原Agent实施、负责人review的方式已确定，不再向用户重复询问。**开发Agent不得提交、推送、创建/合并PR、部署或开启服务；负责人亲阅actual diff后统一提交PR与实车部署。**

实施取证修正（2026-12-02）：负责人新保存的成功回包SHA256为563c2be77d27e39d678565088ca78d831e42478b27a2c0ad781712f67a0410cc，installed base_serial明确包含ranger_avoid_flag参数及launch覆盖；Astra XML的queue_size/use_sim_time未显式声明，项目不新增覆盖，保留driver默认。最初同路径EPERM错误JSON无效，未作为参数证据。

### 实施冻结检查点（用户最新验收顺序）

任务1/2的产品装配和定向红绿已执行；任务3的退出保护断言与零执行真实SDK脚本已准备，现有已启动回归命令正常结束，未启动服务。用户要求先由负责人亲审冻结actual diff、提交feature并在既有车端正常启动验收，再另行运行受影响回归和提PR；因此不再开新一轮广泛测试。真实Humble检查/安装构建/实车启动本机均未执行，缺SDK和历史环境失败单列，不标绿；原计划中的这些步骤由负责人按新顺序安排。

### 实车plain URDF最小修正（a50f0ee后）

新启动失败为缺少xacro命令，已由负责人确认当前安装模型本来就是展开URDF，不能将既有零执行Action检查当成startup通过。原test_current_vehicle_motion_actions先改成assert机器人描述参数等于输入URDF原文本（含XML头与package资源URI），在旧Command对象上保存失败证据，再直接读取文本并移除xacro依赖。仅helper、既有测试、package.xml及本设计/计划5路径，仍在原10范围；只运行变化场景、Ruff/format/类型检查，不开全套，不修改预算/网页，由负责人亲审增量diff后提交推送并在实车部署。
