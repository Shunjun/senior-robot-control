# 建图直接接收补偿扫描

目标为移除 Python 对整圈雷达的常驻解码、排队和再次发布。保留控制页预览、历史恢复、重定位、原始驾驶雷达和现有地图格式。

1. 修改 minimal_vehicle/native/humble/stable_slam.cpp，使用会话私有的输入开关，启动时关闭。原生进程直接订阅补偿圈，回放期间不写实时帧，匹配期间只保存当前尝试的最新样本。复用现有命令和结果确认，命令只带尝试身份。清除切换前等待 TF 的输入。
2. 修改 minimal_vehicle/slam_io.py，完成恢复且会话被选中后才打开实时写入。匹配确认后仍需校验显示版本才开放。预览订阅 body_scan，按圈末 TF 投影。保留历史校验使用的短时见证和非原生 SDK 的 LaserScan 入口。
3. 在 tests/test_cell_pipeline.py 和 tests/test_mapping.py 迁移现有转发、恢复、快照及预览场景。在 native/humble/fixture.py 用隔离话题运行 journal-sweep 和 journal-reanchor，检查恢复水位与匹配前禁止写图。先验证本机 Python 回归，再用真实 Humble 验证原生链路。

直接输入与控制协议需要配套升级。沿用原有重放、TF 和观测身份检查，不增加地图期限、运动条件或扫描频率限制。
