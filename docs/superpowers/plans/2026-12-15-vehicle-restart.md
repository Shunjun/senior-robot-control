# 车端重启修复计划

基线 main 377f3046，功能修复分支 fix/vehicle-restart，经 PR 回 main。按同日设计及用户决定执行。三步共用监督器、测试夹具和现场数据，顺序实施，独立测试套件可并行。先复现再修复，每步运行相关测试。

## 1 监督器

在 deploy/vehicle-supervise.py 以 shared helper live_main_pids(current: dict) -> list[int] 统一检查记录中直接子进程。用已有运行标识或启动身份确认归属，兼容现场旧 groups，不按过期 PID 发信号。锁内复查，保持运行期互斥。去掉退出凭据，stop 仍按 run_id 通信并实时核对本轮实际清理结果，不能将锁释放当成停止成功。

tests/deploy/test_minimal_vehicle_runtime.py 复用相机正常停、相机替换、启动等待时停、必需角色提前退出、leader 先退出留后代、杀监督器仍有主进程六个场景。改凭据断言为实际清理、没有退出写入、旧文件不变、活主进程拦截替换并保留原记录。补同号无关进程不阻塞且不收信号。复用已有连续启停及旧请求隔离。

## 2 CLI 与升级

在 senior_control/src/vehicle_manager/vehicle_runtime.py 预检及 status 复用监督器判定。去掉三条上限、普通重启旧账本和 IPC 文件门。deployment_upgrade.py 移除外部版目录存在要求。保留原联合版确需的迁移检查。检查 native 和 Docker 实际执行路径，容器内查 PID。

senior_control/tests/test_control_directory_cli.py 复用外部升级用例，将缺凭据拒绝改为成功且原数据完整，复用 held_lock 拒绝和回滚。复现现场五个死 PID 无停止记录，经 Docker start-check 及监督器启动成功，status 不因五项失效。复用 native 生命周期，旧 IPC/账本单独存在不挡。保留 shell stop 失败不继续 start、独立 stop 不要求容器在线。

## 3 说明与验证

更新 deploy/vehicle-deploy.md 和 docs/operations/vehicle-deploy.md。运行 python -m pytest tests/deploy/test_minimal_vehicle_runtime.py senior_control/tests/test_control_directory_cli.py senior_control/tests/test_shell_cli.py，按仓库环境调整入口。要求相关回归通过并核对跳过项，git diff --check 无错误。用真实子进程验证，列明 Linux、Docker、实车未覆盖路径。

重点审阅锁竞争、旧记录 PID 复用、主动停止清理失败、五项状态和升级时旧运行目录。无新增重启条件。
