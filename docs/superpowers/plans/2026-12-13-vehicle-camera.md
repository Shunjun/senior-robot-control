# ASTRA S 彩色与深度采集、控制页视频实施计划

功能主分支 feat/vehicle-camera 从 origin/main 建立，目标 main。以 2026-11-12 运动设计和本次用户指示为准。相机随车启动，网页只控制观看。深度和相机内参留在车端，后续接避障，本次不影响行驶决策。

## 1 车端采集
- [ ] 在 tests/deploy/test_minimal_vehicle_runtime.py 覆盖启动顺序和独立退出。在 deploy/vehicle-supervise.py 的核心启动之后管理唯一可选采集进程，沿用进程组归属、日志与停机回收，驱动不接触 Agent 令牌。缺设备或崩溃不影响核心组，核对重新插入能恢复采集。
- [ ] 复用 ros2/src/senior_robot/config/astra_capture.yaml 和 astra_camera_node 的参数映射，在独立车端配置彩色、深度和对应 camera_info，关闭红外、点云与无用转码，核对静态 TF 无重复。640×480 以实际支持的帧率为准，硬件采集与网页编码分别设定。检查有无订阅时的真实采集行为。

## 2 网页视频
- [ ] 可与采集并行。复用现有 VideoPanel、云端信令和 vehicle_manager.media.signaling，在 minimal_vehicle/agent.py 及独立媒体模块接入 RosCameraSource、AiortcPeerFactory，补齐可选安装依赖。仅接受已认证的当前机器人与会话，按需订阅彩色，独立编码，保留最新帧，关闭或断线回收。视频失败不阻塞控制和发零。不上传深度，不录像。
- [ ] 复用 minimal_vehicle/tests/test_agent.py、tests/integration/test_video.py、web/src/features/video/video.test.tsx，核对开关、迟到信令、断线重开及未授权拒绝。检查浏览器实际解码帧递增和选中 ICE 路径，区分直连与需要中继的网络。

## 3 联验及资源测算
- [ ] 合版后检查部署依赖和本地回归。车端同配置静止配对测量无相机、仅 RGB、RGB 加深度、网页观看、关闭后五阶段。记录实际分辨率、订阅、帧率，区分驱动空闲和真正出帧。采集 CPU、内存、上行码率、编解码耗时、丢帧、建图吞吐和控制周期，记录探针开销。仅在具备时钟或外部参照时报告端到端延时。不得为测试发出运动命令。
- [ ] 报告新增与保留的限制、依据、触发和恢复，附版本及命令。真实设备、浏览器和跨网未完成的部分明确列出。
