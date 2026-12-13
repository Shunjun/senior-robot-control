# 车端视频：已认证的 WebRTC 与 TURN

本文说明视频会话的边界、TURN 凭据、状态含义，以及跨 NAT 的 relay-only 验收步骤。这台 macOS 没有启动 coturn、浏览器、ROS 或云端服务。`deploy/coturn/turnserver.conf.template` 是模板，不是运行中的服务。验收步骤需要 Linux 上的 coturn 和两个不同 NAT 后的真实客户端，目前都没有执行。

## 边界

- 信令复用已认证的 `/ws/agent` 和 `/ws/control`。不开独立的视频端口，也没有未认证入口。
- `VideoSession` 在车端按单个观看者创建，构造时带上云端已验证的连接身份（`role` 和所选 `robot_id`）。每次 `offer`、`add_ice_candidate`、`turn_credentials` 都会重新核对：连接必须是 `control` 角色，请求的机器人必须等于所选机器人，也必须等于本车。
- 视频帧与手动意图使用独立的有界队列；视频协商与传输使用独立任务。帧的路径是：相机 → 一个只保留最新帧的槽 → 对端。对端拥塞时丢帧并计数，心跳和停止不受影响。
- 独立实车 Agent 在观看期间订阅 `/camera/color/image_raw`。可选依赖缺失时回复 `video.close`。关闭、离开页面或连接退役会释放观看资源，ASTRA 的常驻采集由实车 supervisor 单独持有。
- `aiortc` 在可选依赖 `video` 里。`import senior_control` 不会导入它。只有 `AiortcPeerFactory.open` 才导入，缺少时报告 `aiortc_not_installed`。安装：`uv sync --group dev --extra video`。

### ASTRA S 与控制页视频

1. 在待部署的 release 保留 `ros2/src/senior_robot/config/astra_capture.yaml`。用同一套
   ROS、厂商 underlay 和选定 overlay 检查 `ros2 pkg prefix astra_camera`、
   `ros2 pkg executables astra_camera` 和 `ros2 pkg prefix senior_sensor_ingress`。确认
   `astra_camera_node` 的 SDK、USB 权限及服务账号，使用 Agent 的解释器检查
   `from senior_sensor_ingress.ros_video import RosCameraSource` 和 `import aiortc, av`。
   视频依赖来自 `senior-vehicle[video]`。离线 wheelhouse 安装时以同一解释器调用
   `python -m pip install --no-index --find-links /absolute/wheelhouse 'senior-vehicle[video]==0.1.0'`，
   wheelhouse 须含同版项目套件和目标架构的依赖。
2. 按[实车部署命令](vehicle-deploy.md#原命令)执行 dry-run、部署与启动。默认启动常驻 RGB 和深度采集及相应内参。
   只为对照实验或维护在同一 `config.json` 中设置 `"camera_enabled": false` 跳过整组，
   或设置 `"camera_depth_enabled": false` 运行 RGB 单流。停止后调整采集配置并重新启动。
   相机异常退出由 supervisor 独立清理及重试，日志可用现有 `logs` 命令查看。
3. 先保持网页地图并确认实车实际出帧及 TF 发布者，再从原入口打开视频并确认解码及呈现
   计数持续递增。关闭后核对 RGB 订阅和编码线程释放，采集组按配置继续运行。
   用同一控制页检查断线重开和实际选中 ICE candidate pair。
   跨 NAT 需要中继时，现有 TURN 模板与工具需另行装配后实测。

## 信令消息

下面是会话方法对应的消息，信令载体由已认证的 WebSocket 提供：

| 方向 | 内容 | 会话方法 |
| --- | --- | --- |
| 控制端 → 车端 | 请求 ICE 服务器 | `turn_credentials(now)` |
| 控制端 → 车端 | SDP offer | `offer(robot_id, SessionDescription)`，返回 answer |
| 控制端 → 车端 | 追加的 ICE candidate（trickle） | `add_ice_candidate(candidate)` |
| 车端 → 控制端 | 状态 | `status()` |
| 任一端 | 结束 | `close()` |

`/ws/control` 与 `/ws/agent` 已转发 `video.offer`、`video.answer`、`video.candidate` 和 `video.close`。车端为当前连接代次管理一个观看会话，并在连接关闭时释放它。独立实车已接入 ROS 彩色帧源。目标网络需要 TURN 时，须装配两端 ICE 服务器和临时凭据签发。

`aiortc` 的限制：它在 `setLocalDescription` 返回前收集完本地 candidate，并放进 answer，所以车端本地 candidate 随 answer 一次给出，不再逐条 trickle。控制端到车端的 candidate 可以逐条追加。

## TURN 凭据

`senior_control.vision.turn` 使用 coturn 的 REST 临时凭据方案：

```text
username   = "<过期时间戳>:<session_id>"
credential = base64(HMAC-SHA1(共享密钥, username))
```

- `TurnConfig` 要求至少一个 `turn:` 或 `turns:` 地址、至少 32 字节共享密钥、有效期不超过 3600 秒。默认 600 秒。
- `session_id` 是 `VideoSession` 生成的随机不透明值，不含登录会话令牌。coturn 日志里只会出现它。
- `verify_turn_credentials` 复现 coturn 的检查：格式正确、`now` 小于过期时间、HMAC 一致。到点即失效，篡改过期时间或换密钥都失败。
- 共享密钥只存在于云端（或签发方）和 coturn 主机。模板里是占位符 `__TURN_SHARED_SECRET__`，部署时替换，不提交真实值。
- 签发的凭据对象不在 `repr` 中显示 `credential`。

## 状态

`VideoSession.status()` 返回真实测得的值，不伪造视频。

| 状态 | 含义 |
| --- | --- |
| `idle` | 有相机，还没有协商 |
| `unavailable` | 没有相机（`reason=no_camera`） |
| `connecting` | 已协商，连接还没建立 |
| `live` | 连接已建立，最近一帧在 `max_frame_age_s` 内，并且最近一次推送也在该时间内 |
| `stalled` | 连接已建立，但没有新鲜帧或推送卡住（`reason=no_fresh_frames`） |
| `relay_failed` | relay-only 模式下 ICE 失败，TURN 不通或凭据无效 |
| `ice_failed` | 非 relay-only 模式下 ICE 失败 |
| `closed` | 会话已关闭 |

字段 `frame_age_s` 是当前时间减去最近一帧的时间戳，没有收到过帧时为空。另有 `frames_sent`、`frames_dropped`、`buffered_frames`（最多 1）、`bitrate_bps` 和 `codec`。超过 `max_frame_age_s` 的陈旧帧丢弃并计数，不当作实时画面推送。

## 限制

`VideoLimits` 的每个界限都是命名字段：

- `max_bitrate_bps`：默认 1 500 000。`AiortcPeerFactory` 通过调低 `aiortc.codecs.vpx` 和 `aiortc.codecs.h264` 的 `MAX_BITRATE` 实现，这是进程级设置，只降不升。
- `max_sdp_bytes`（16 KiB）、`max_candidates`（64），单条 candidate 最长 512 字符。
- `ViewerBudget(maximum)`：多个会话共享的观看者上限。每个会话同一时间只能有一个对端，重复 `offer` 返回 `VideoBusy`。
- 编解码：从客户端 offer 的视频段里取它实际声明的 codec，按车端偏好 `VP8`、`H264` 选第一个。没有交集时返回 `NoCommonCodec`，不开编码器。answer 只保留选中的 codec。
- `close()` 幂等，会取消泵任务、关闭对端释放编码器、归还观看者名额。协商失败也会释放这些资源。

## relay-only 跨 NAT 验收

这些步骤需要 Linux 主机上的 coturn 和两个不同 NAT 后的真实端点，还没有执行。

1. 在 Linux 公网主机上用模板生成 `turnserver.conf`，替换所有 `__NAME__` 占位符。共享密钥用 `head -c 48 /dev/urandom | base64` 之类的随机数据，不要写进仓库。开放 UDP/TCP 3478、TCP 5349 和 UDP 49160-49200。启动 coturn，确认 `turns:` 证书有效。
2. 云端和车端用同一个密钥构造 `TurnConfig`，会话以 `relay_only=True` 创建。
3. 车端在家庭 NAT 后，控制端浏览器在另一个 NAT（例如手机热点）后。浏览器的 `RTCPeerConnection` 配置 `iceTransportPolicy: "relay"`，`iceServers` 用 `turn_credentials` 返回的值。
4. 完成 offer、answer 和 candidate 交换。通过标准：
   - `status().state == "live"`，`frame_age_s` 小于 1 秒，`frames_sent` 持续增加；
   - 浏览器 `getStats()` 中被选中的 candidate pair，本地和远端 candidate 的 `candidateType` 都是 `relay`（`chrome://webrtc-internals` 也能看到）；
   - 抓包或 coturn 日志里没有两端之间的直连 UDP。
5. 过期：把系统时间推进到凭据过期之后（或等待 TTL），新建分配被 coturn 拒绝，状态进入 `relay_failed`。重新调用 `turn_credentials` 得到的新凭据可恢复。
6. 故障：停掉 coturn，`status().state` 变为 `relay_failed`，页面显示“中继不可用”，不显示旧画面。
7. 带宽：分别记录媒体字节和物理接口字节，观察压力下的实际码率、丢帧与延迟。`VideoLimits.max_bitrate_bps` 是编码器配置值，接口流量需按实测统计。
8. 拥塞：用 `tc netem` 限制上行带宽，确认心跳不中断，`drive.stop` 在一个心跳周期内到达车端。
9. 吊销：在云端撤销机器人或登出，确认控制连接关闭会释放会话，`frames_sent` 不再增加，coturn 上对应分配在 TTL 内释放。

模板里的 `denied-peer-ip` 禁止中继到私有地址。如果验收时车端和 coturn 在同一个内网，需要按实际网络临时放开对应网段，并在验收后恢复。
