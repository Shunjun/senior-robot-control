# 部署资产索引

| 目标 | 操作指南 | 本目录资产 |
| --- | --- | --- |
| 云端 | [云端部署](../docs/operations/deploy.md) | `Dockerfile.cloud`、`compose.yaml`、`compose.sh`、`env.example`、`Caddyfile`、`coturn/` |
| Jenkins 云端发布 | [云端部署：Jenkins](../docs/operations/deploy.md#jenkins-本机部署) | `compose.jenkins.yaml`、`jenkins-deploy.sh`、`validate-jenkins-env.py`、`redact-logs.py`；流水线入口在根目录 `Jenkinsfile` |
| 实车 native / 已有 ROS 容器 | [实车部署](../docs/operations/vehicle-deploy.md) | `vehicle-runtime.sh`、`vehicle-supervise.py`、`vehicle-stop.sh`；由现有 CLI 生成 unit，迁移见 `vehicle-deploy.md` |
| Linux 仿真 | [仿真部署](../docs/operations/simulation.md) | 使用 ROS 仿真包和 systemd 用户服务，不使用云 Compose 或实车 system service 模板 |

实车部署沿原 senior-robot deploy/start 命令，统一调用版本化 minimal-vehicle runtime；参见 [实车部署](../docs/operations/vehicle-deploy.md)。云端 Compose/Jenkins 文件路径和行为保持原样。
