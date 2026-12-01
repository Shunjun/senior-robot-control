# 当前实车的项目自有 launch 设计（已批准）

日期：2026-12-02。状态：用户已回复“可以”，批准方案A及含实施计划的10路径；负责人已亲审计划并授权原Agent顺序实施。本文不是ROS/实车验收结论；不复制第三方文件。

## 目标与最新范围

为当前 `senior_4wd_dl + stm32 + ls_N10Plus_uart + astra` 实车，由项目显式创建必要 ROS Node actions，替换运动与相机链路中的全部厂家 launch include。使用车端已安装的驱动 executable、SDK、车型 URDF/mesh、有效参数与标定数据；标准 EKF、state publisher、TF 使用现有标准 ROS 组件。

本次直接解决已确认的启动故障：厂家重复 `base_to_camera` 动作经 prefix 主动成功退出，motion 边界将其当长期成员丢失而发 Shutdown，继而清理其它成员并耗尽 3 次重试。新装配不创建该动作，也不创建用于 skip 的短进程或常驻占位。真实长期成员 exit0 / 非零的退出保护保持原样。

用户最新要求覆盖先前搬迁讨论：**驱动源码、消息包、SDK、URDF/mesh 搬入以及去厂家 underlay 全部取消，旧 169＋L 文件方案作废。** 不创建 description 包，不复制厂家 launch，不依赖读取厂家 Python/XML launch 来生成项目动作。现有 `vendor_ros_setup` 配置、underlay 及环境加载顺序保留，不改 manager / vehicle_core 的职责和接口，不做全车型平台。

网页、控制算法、消息协议、标定算法、Nav2/SLAM业务、原相机崩溃原因不在本轮。相机默认关闭，只沿当前 run 已有显式开启机制启动；不持久化恢复开关、不因本次迁移自动开启。

## 基线与来源

功能分支保持 `fix/motion-intentional-exit`，从 `c5ab50bab44f80fad7fd0ec8225ecd28a2000095` 正常合入 origin/main，当前基线 `496683c26f89f3b78aec01d1093be41450cd6d15`（PR #52 merge），未 cherry-pick。

负责人在 2026-12-02 通过既有实车终端只读确认以下实际配置；本 worker 没有 SSH、启动服务或读取凭据：

| 项目 | 实际值 |
| --- | --- |
| 厂家配置根 | `/home/wheeltec/wheeltec_ros2/install/turn_on_wheeltec_robot/share/turn_on_wheeltec_robot/config/`，实现应通过 ament package share 定位，不硬编码此部署前缀 |
| 车型与避让开关 | car_mode=`senior_4wd_dl`；ranger_avoid_flag=false；ultrasonic_avoid=false |
| IMU | imu_mode=`stm32`，由同一个底盘驱动发布，不另启动外置 IMU |
| 雷达 | lidar_type=`ls_N10Plus_uart`，x10.lidar_port=`/dev/wheeltec_lidar`，angle_disable_min/max 均为 `[0]` |
| 相机 | camera_mode=`astra`；此前现场参数记录为非 UVC，彩色/深度/红外 640×480、30 fps，publish_tf=true/10 Hz，queue_size=5，depth_registration=false，color_depth_synchronization=false，点云开启、彩色点云关闭 |
| 模型 | robot_state_publisher 的实际 argv 曾指向 `senior_4wd_dl_robot.urdf`；继续使用安装的该资源和其 mesh，不复制或改几何 |
| 安装包版本 | 底盘 0.0.0（license TODO）、lslidar_driver 5.1.1（Apache-2.0）、astra_camera 1.1.0（license TODO） |

版本号不证明本地资料源码与车端二进制字节一致；本轮也不依赖该证明来搬迁源码。已安装参数、URDF和驱动才是实际运行来源。保留现有原始版权/许可记录，不为 TODO 包推断新的许可，也不把已取消搬迁的许可问题变成本轮额外阻塞。

## 方案比较

**方案 A，建议采用：显式 Node 装配，继续读取安装的物理/驱动配置。** 项目只拥有装配规则和小量相机启动参数；车型、外参、EKF、雷达模板从现有安装数据读取，按当前选择做明确覆盖。优点是迁移范围小，配置/标定不出现第二份，能直接消除重复动作；代价是继续依赖已安装厂家数据与 underlay 的可用性，这符合最新要求。

**方案 B：同样显式 Node，但将当前车型的少量标量参数转成项目配置。** 驱动/SDK/URDF仍用安装件，不搬文件树；优点是参数所有权更集中，代价是需额外迁移和逐值比对底盘/雷达/EKF配置，容易与实车现有标定分叉，文件范围也扩大。本轮优先启动稳定，建议不采用；不在实现时暗中切换。

两案都不 include 厂家 launch，不展开执行厂家 Python函数，不解析 XML launch 作为运行期配置，不改成通用动态图过滤器。以下路径和数量按已批准方案A执行。

## 装配责任与固定接口

组合根继续是项目的 `safety_motion.launch.py` 与 `camera_demand.launch.py`。建议新建 `senior_robot/hardware_launch.py`，提供运动硬件 actions 和相机 capture action 的构造函数；它只属于 ROS 执行侧，读取已知配置字段并创建 Node，不拥有服务启停、IPC、授权、重试预算或任务恢复。

`safety_motion` 保留自己的 scan receipt / adapter / ingress / scan motion / safety 节点与项目 navigation include；将原 vendor GroupAction 两个 include 替换为显式硬件/标准 actions。`camera_demand` 保留 capture / jpeg / depth_compressed 分支和现有压缩器，只把 capture 厂家 include 改为显式 Astra Node。

manager 的 ROS-free 管理边界不变：仍通过已有 ports/命令接口调项目 launch，仍独立于 motion/camera 进程；不往 `vehicle_manager` 塞入车型配置读取、Node构造或 ROS SDK import。`platform_runtime`、`VehicleProfile`、`RuntimeProfile`、`vendor_ros_setup` 和 service 命令接口无需为本轮修改。

配置读取使用明确的小类型和逐字段验证，ROS参数只在边界组装；不以宽 dict / Any / cast、全局 monkeypatch 或任意 getattr 逃逸。不让“不支持的配置”静默选回资料默认车型；当前车型/IMU/雷达选择不符时清楚报错，不增加全车型分支。相机模式仅在 capture 被请求时验证，不因未使用的相机配置阻止 laser-only motion。

## 继续读取的数据与项目自有小量配置

| 来源 | 本轮用途与读取规则 |
| --- | --- |
| 安装 `turn_on_wheeltec_robot/config/wheeltec_param.yaml` | 读取 car_mode、imu_mode、lidar_type、x10串口与角度裁剪、ultrasonic_avoid；capture分支单独读取 camera_mode。负责人新核对的installed base_serial明确将ranger_avoid_flag传给driver；保留该bool参数，非空launch覆盖优先，否则读取文件的false。只取真实消费者需要的值 |
| 同包 `robot_model.yaml` | 只取 senior_4wd_dl 的 link/gyro/laser/radar 六元组；camera记录只用于审阅说明，不创建对应TF动作。保留现有值，缺项明确报错，不写回安装文件 |
| 同包 `ekf.yaml`（及已有选择时的 ekf_carto.yaml / ekf_nav.yaml） | 传给标准 robot_localization Node。保留原默认、carto_slam 优先于 robot_nav 的选择规则、对应节点名及输出 remap，不重新造一套滤波参数。只读取配置文件，不 include wheeltec_ekf.launch.py |
| 安装 `lslidar_driver/config/lslidar_x10.yaml` | 读取 x10/lslidar_driver_node/ros__parameters，再按实际选择覆盖 lidar_model=N10Plus、串口和角度裁剪；保留其它有效驱动参数。不能直接用模板默认M10P，不把参数层级/namespace错配后回落到驱动默认 |
| 安装 `wheeltec_robot_urdf/urdf/senior_4wd_dl_robot.urdf` | 该现车型安装文件已经是展开的普通URDF；直接按UTF-8读取原文本，以ParameterValue(..., value_type=str)传给robot_description，保留原资源URI与几何；不调用xacro或其它外部展开进程，mesh仍从安装包解析 |
| 已有SDK内部校准与有效 CameraInfo URL | 原样由相机驱动消费；不把本地示例 camera_info.yaml 当成车端标定，不写假内参或重新标定 |
| 建议新增项目 `senior_robot/config/astra_capture.yaml` | 仅保存当前显式 Astra Node 所需的有限启动参数，替代原XML的装配默认值；不复制XML或整套厂家配置。安装到项目share，由现有capture分支使用 |

底盘 Node 参数显式保持原 `base_serial` 的实际语义：`/dev/wheeltec_controller`、115200、robot_frame_id=base_footprint、odom_frame_id=odom_combined、car_mode、odom各轴scale、ranger_avoid_flag（默认false且保留bool覆盖）、ultrasonic_avoid=false，保留既有命令/回充相关参数。固定软件装配值在 helper集中定义，现场已有显式覆盖不应被省略。stm32时不 remap `/imu/data_raw` 到板载旁路，不启动 H30/N300pro、imu_container 或其它未实际运行节点。

相机小量参数包括 camera_name=camera、非UVC、三个图像流的使能/尺寸/帧率、点云选择、publish_tf/频率、同步/配准及有效校准URL，并保持当前有效QoS/设备选择。实施已核对负责人提供的成功安装XML回包（2026-12-02），按其41个公开参数逐值写入自有有限参数配置；queue_size/use_sim_time未在该XML显式设置，保留驱动原有默认；不能仅依赖驱动默认值，因为已有源码中的图像流enable默认false。name=camera、namespace=camera及原depth_registered点云remap由项目action明确给出。保留640×480/30的配置不宣称硬件或订阅链路已达到30 fps。

## 单一 TF owner 与话题

六元组顺序与原命令保持：x、y、z、yaw、pitch、roll。以下是负责人此次确认的安装模型值，不是新标定：

| TF边 | 唯一 owner | 数据/约束 |
| --- | --- | --- |
| odom_combined -> base_footprint | 标准 robot_localization/ekf_node | 保留原EKF frame及publish_tf配置；底盘继续发布 `/odom` 测量，不新增另一份同边TF |
| base_footprint -> base_link | 项目创建的标准 static_transform_publisher | `[0, 0, 0.0593, 0, 0, 0]`，来源robot_model |
| base_footprint -> gyro_link | 同上，独立必要动作 | `[0, 0, 0, 0, 0, 0]` |
| base_footprint -> laser | 同上，独立必要动作 | `[0.15699, 0.00201, 0.14652, 0, 0, 0]`；雷达 `/scan` frame仍为laser |
| base_footprint -> radar | 同上，独立必要动作 | `[0, 0, 0.3, 0, 0, 0]`；本轮不顺手删除原必要TF |
| base_link -> camera_link | robot_state_publisher，来自安装URDF的camera_joint | 不创建厂家base_to_camera；模型中camera六元组虽仍存在，不再生成动作 |
| base_link -> laser_link / controller_link，以及轮关节 | robot_state_publisher + joint_state_publisher | 来自原车型URDF；laser_link与驱动使用的laser是不同frame，不擅自合并或重命名 |
| camera_link -> camera各流frame / optical frame | 已安装Astra驱动 | 保留其内部TF与publish_tf参数；去掉重复车体安装TF不等于关闭全部相机TF |
| map -> odom_combined（若已有定位/建图run） | 原项目定位/建图 owner | 不由新硬件helper创建，不新增第二个map owner |

厂家模型里未使用的camera值为 `[0.2316, 0.00224, 0.1282, 0, 0, 0]`，本轮不拿它覆写URDF camera_joint。实施验收应确认安装URDF的实际frame图与上表吻合；不以本地资料与包版本号代替安装检查。

标准 `/cmd_vel` 唯一输出、底盘 `/odom`、板载 `/imu/data_raw`、雷达 `/scan`、EKF `/odometry/filtered -> odom_combined` remap继续沿用。项目MotionCore、消息source/epoch/deadline、Nav2私有命令路径不改。

## 退出、恢复与原窄补丁的处置

- 硬件/标准长期成员仍接现有prefix，底盘与雷达明确使用现有 `senior_robot.vendor_launch` wrapper，保留 module_id 与串口deleted观察。标准TF/state/EKF等沿用现有单次leaf包装语义，不加respawn或第二套预算。
- 保留 wrapper 模块路径与原driver executable名，因为 provider_entry_allowed 用它们鉴别真实底盘/雷达owner；不为名称清理修改 recovery_transport 或其它vehicle_core代码。
- `vendor_launch` 去掉重复TF skip判定/return0及尚未完成的 report_motion_exit特例。项目不再创建该动作，故不需要成功退出豁免。
- `safety_motion` 直接继续使用真实 `vehicle_core.lifecycle_events.report_ros_exit`。真实长期成员exit0/非零都触发原motion边界Shutdown和owned清理，随后由原service/ledger处理initial+3；不忽略全部exit0，不清洗预算。
- 相机仍有独立capture/jpeg/depth_compressed管理边界；默认off，仅当前run显式开启。不因相机迁移重建Agent/motion，原权限/身份/cleanup证明与停止时回收保持。

原3文件未绿补丁冻结在工作区，独立patch/hash已保存在worker持久scratch；本设计阶段不回滚、不续写、不合并它。后续获准实施时以新设计替换其不再需要的skip特例，保留已有底盘/雷达路由和有效测试。暂停补丁没有绿测、Ruff/format或mypy证据，不能称完成。

## 构建、安装与配置迁移边界

本轮没有去厂家underlay步骤。继续由现有platform代码先source `vendor_ros_setup`，再source项目 `ros_setup`，保留服务使用的解释器/PATH、ROS_DOMAIN_ID及现有SDK动态库环境。

项目构建只安装新helper和一份自有相机参数文件，并更新senior_robot runtime依赖声明；不构建厂家驱动、不更改package名、不创建重复ROS包、不重链接SDK。标准ROS组件从当前发行版依赖取得。实际是否可由系统包管理解析厂家包名，实施计划应按现有安装方式处理，不能让rosdep强行覆盖厂商已安装包。

启动时通过ament定位既有share/executable/data；缺包、文件或不支持的当前配置明确报错，不自动include旧厂家launch兜底。厂家数据文件保持原样，不自动写回、复制或迁移`wheeltec_param`/模型/标定。当前项目旧配置与`vendor_ros_setup`继续有效，无需把硬件字段迁入manager配置。

安装验收需同时检查新helper、自有camera YAML和两个项目launch确实来自新项目install；驱动、SDK、URDF/mesh仍来自既有install，避免把“项目源码改好、车端仍用旧launch”误认为修复已部署。

## 准确候选文件范围

本轮实际仅新增本文1个文档。以下是方案A待批准实施范围，共 **9路径：新增3、修改6、删除0**，不是已经改好的产品清单：

| 分类 | 新增 | 修改 | 准确路径 |
| --- | --- | --- | --- |
| 产品 | 1 | 3 | 新 `ros2/src/senior_robot/senior_robot/hardware_launch.py`；改 `ros2/src/senior_robot/launch/safety_motion.launch.py`、`ros2/src/senior_robot/launch/camera_demand.launch.py`、`ros2/src/senior_robot/senior_robot/vendor_launch.py` |
| 测试 | 0 | 1 | `ros2/tests/test_launch_recovery.py`，复用既有fixture/有效回归，替换原未绿skip用例，不新增测试文件 |
| 配置/构建 | 1 | 2 | 新 `ros2/src/senior_robot/config/astra_capture.yaml`；改同包 `setup.py`、`package.xml`，安装有限参数并声明实际runtime依赖 |
| 设计文档 | 1 | 0 | 本文 `docs/superpowers/specs/2026-12-02-project-owned-hardware-design.md`，替代旧搬迁方案的设计交付，不另新增盘点文档 |

这里的1份camera YAML是项目有限启动参数，不是第三方文件搬入。driver源码/消息/SDK/URDF/mesh新增数均为0；manager/profile/platform/vehicle_core修改数均为0。原169＋L及163＋L等搬迁计数全部不再适用，也不再等待新增许可证文本L。

后续若设计批准后新增独立实施计划 `docs/superpowers/plans/2026-12-02-project-owned-hardware.md`，需单列文档+1，总计 **10路径：新增4、修改6、删除0**；本轮不创建。任何发现必须新增其它路径或改变来源/配置所有权，应先准确预报路径与原因。

## 候选验证（本轮不编测试代码、不运行服务）

| 实际问题/主要运行链 | 候选断言与复用位置 |
| --- | --- |
| 本次重复TF成功退出引起motion 3/3耗尽 | 在既有test_launch_recovery文件中检查真实项目装配返回的Node actions：没有base_to_camera动作/skip wrapper；其它必要节点及4个静态TF保留。随后正常启动不再出现该skip退出->Shutdown链，不通过日志字符串决定豁免 |
| 常驻退出保护 | 复用真实report_ros_exit的既有管道/context测试模式，对真实长期成员exit0/非零仍观察Shutdown；不再维护特例输入全矩阵。不改lifecycle_events/service/ledger |
| 当前硬件与TF数据 | 同一装配fixture给当前选择和已知外参，核对底盘参数/STM32无额外IMU、N10Plus UART覆盖/namespace、URDF路径、必要静态TF值与唯一camera_link owner；以实际动作与参数断言，不grep源码 |
| 相机默认off及当前run开启 | 复用现有CameraDemand/helper测试；未请求时不创建capture，开启时只有自有Astra Node与当前有限参数、内部TF/话题保留，jpeg/depth分支维持原行为，不增加全型号矩阵 |
| 唯一owner、串口及initial+3 | 复用test_vendor_observer_is_lidar_only相关路由、test_deleted_serial_owner_cleans_before_retry_even_after_exit_zero，以及test_hardware_reconnect_ownership中的预算、foreign/reused PID、cleanup_unproven、managed_leaf无第二预算测试，不复制这些场景到新文件 |
| 已有source/epoch/deadline链 | 选取与原有输入/输出保护直接相关的既有回归；新launch不改其生产owner或消息字段，不通过移除断言处理失败 |
| 安装/真实Humble边界 | 使用现有venv和当前源码定向pytest、Ruff/format/diff/类型检查；无ROS时替身测试明确标注，不能声称真实Node API或实车通过。负责人亲阅diff后，在既有实车终端验证安装来源、正常启动、TF唯一性及实际scan/odom/可选相机，不由worker SSH/启停服务 |

本地装配检查可使用真实launch Node action而不执行动作；不创建rclpy Node、不打开串口、不发送控制。运行期TF/驱动验证另由负责人安排，不将“构造actions成功”冒充硬件通过。

## 已批准建议与验收风险

方案A、含本设计与计划共10路径及原Agent顺序实施方式已获批准。hardware_launch.py公共装配位置与有限astra_capture.yaml按批准计划实施，负责人仍须亲阅actual diff与验证证据。

继续依赖厂家已安装数据是有意保留的边界：安装配置被外部更新会影响下一次启动，当前窄支持需明确验证选择；缺失配置不回落到别的型号。相机SDK与驱动原有崩溃、真实帧率、URDF/相机内部TF实际一致性仍需现场证据，本轮不宣称修复这些问题。

负责人已亲审设计/计划并授权实施；按用户最新顺序先冻结代码交负责人亲审并车端启动验收，正常后再做受影响回归及PR。本文与原运动设计冲突时，以用户最新“只重写launch”的明确范围为准，其余控制/恢复保护沿用既有设计。

### 2026-12-02 实车启动纠正：直接使用plain URDF

负责人实车确认当前模型为SolidWorks导出的完整senior_4wd_dl_robot URDF，无xacro标签；Humble/厂家underlay/venv中均无xacro可执行。先前沿本地资料引入的Command(xacro)在真实启动求值时于02:53:50/55发生file-not-found并消耗预算，这是新的启动依赖缺陷，不能与旧重复TF skip混同。零执行SDK构造通过没有覆盖Command.perform。现按原范围直接读取安装URDF原文本，不复制模型、不重写XML、不改geometry/URI/TF、不安装xacro；移除本轮新增xacro依赖，保留严格车型选择、start_state_publisher开关和原真实成员退出保护。预算持久锁定不在本修正中重置，由负责人按既有显式恢复路径安排。
