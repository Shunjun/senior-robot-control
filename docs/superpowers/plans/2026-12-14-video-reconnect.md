# 视频重连实施计划

目标为恢复控制页摄像头预览，保持视频与控制通道相互隔离。沿用 TypeScript React、WebRTC、Python asyncio 及现有 v1 信令。

1. 先用 tests/integration/test_video.py 和 minimal_vehicle/tests/test_agent.py 的阻塞清理夹具复现问题。修改 senior_control/src/vehicle_manager/media/signaling.py 与 minimal_vehicle/agent.py，检查 stream.py 的资源归属。新协商不等待旧清理，旧任务可跟踪、最终可回收。用事件验证旧清理放行前新 answer 到达，放行后无重复释放，跨 epoch 不影响控制。
2. 在 cloud/src/cloud/relay.py 校验同登录接管、旧路由失效和入队顺序。核对 web/src/api/client.ts 的 request_id 绑定，复用既有字段。以 Hub 或 cloud/tests/test_cloud.py 验证刷新、异登录拒绝、旧信令与排队失败。先保证这两端的身份语义一致，再接网页重试。
3. 在 web/src/features/video/VideoPanel.tsx 沿用原位状态和首帧回调。将失败、无应答、无首帧及持续断流汇入可取消的重试，旧异步回调先核对本次尝试。定时依据需说明，禁止热循环。以 web/src/features/video/video.test.tsx 的假时钟验证恢复、主动关闭、迟到事件。无新布局。
4. 按实际修改运行 python -m pytest 对应文件、npm test -- --run video.test.tsx client.test.ts、npm run typecheck、Ruff 及 git diff --check。记录版本、基线复现、差异与未验收项。真实浏览器公网解码和断流恢复由负责人另验。
