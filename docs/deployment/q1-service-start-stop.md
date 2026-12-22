# Q1 机上服务启停操作指南

本文说明登录 Q1 机器人本机后，如何查看、停止和重新启动 `embodied_edge` 项目服务。所有服务均以普通用户进程运行，**不使用 `systemd` / `systemctl`**，也不影响厂商服务。

> [!IMPORTANT]
> 所有命令均应在部署用户（`/home/user/embodied_edge` 的属主）环境直接执行，**不要加 `sudo`**；启动后默认处于 `disarmed` 待命状态，不会自动向电机下发运动指令。

## 1. 读取当前发布入口与查看状态

项目当前的发布与配置指针固定保存在 `/home/user/embodied_edge/config/onboard-active.json`。执行任何启停操作前，先读取当前生效的发布目录并查看各进程状态：

```bash
q1_active=/home/user/embodied_edge/config/onboard-active.json
q1_release=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["release"])' "$q1_active")
python3 "$q1_release/tools/processes.py" --active "$q1_active" status
```

返回 JSON 说明：

- `all_running`：所有启用角色（`sdk`、`policy`、`console`，以及按配置启用的 `odometry` / `camera`）是否全部在运行。
- `configuration_matches`：运行中的进程配置摘要是否与当前 `onboard-active.json` 一致。
- **退出码**：全部运行且配置匹配时返回 `0`；未全量运行或配置不匹配时返回 `3`（属正常状态提示，仍需看输出 JSON）。

也可在本机查询 HTTP 接口确认状态与舞蹈列表（如 `rpent_listen` 已启用）：

```bash
curl -s http://127.0.0.1:8080/v1/dances
```

---

## 2. 停止服务

停止服务进程前，请先确保当前没有正在执行的舞蹈、站姿或其他运动任务（或先在控制台停止动作并回到待命/失能状态）。

### 停止全部服务

```bash
q1_active=/home/user/embodied_edge/config/onboard-active.json
q1_release=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["release"])' "$q1_active")
python3 "$q1_release/tools/processes.py" --active "$q1_active" stop
```

该命令会按 `console -> policy -> [camera] -> [odometry] -> sdk` 逆序向受管进程发送 `SIGINT` 并等待其优雅退出（单角色最长等待 `20 s`，不使用强杀）。

### 停止单个服务

仅停止某一个角色时，可将最后的参数替换为：

- `stop-console`（停止 `control-core` 页面与 HTTP 控制入口）
- `stop-policy`（停止 `policy-runner` 推理服务）
- `stop-sdk`（停止 `q1-sdk-server`）

---

## 3. 启动服务

### 方式一：常规直接启动（停服后重开 / 未重启机器人）

当已有配置和 SDK 会话仍有效时，按顺序（`sdk -> [odometry] -> [camera] -> policy -> console`）拉起全套服务：

```bash
q1_active=/home/user/embodied_edge/config/onboard-active.json
q1_release=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["release"])' "$q1_active")
python3 "$q1_release/tools/processes.py" --active "$q1_active" start
```

> [!NOTE]
> 如果此前只停掉了部分进程（即仍有部分角色在运行），直接执行 `start` 会报错 `partial process stack; stop it explicitly`。此时请先执行 `stop` 再执行 `start`，或使用下方单服务启动命令补齐缺失角色。

### 启动单个服务

也可按需单独拉起某个已停止的角色：

- `start-sdk`
- `start-policy`（要求 `sdk` 已处于运行状态）
- `start-console`

例如仅重启策略服务：

```bash
python3 "$q1_release/tools/processes.py" --active "$q1_active" start-policy
```

### 方式二：机上重建会话并启动（机器重启或 SDK 会话失效后）

如果 Q1 经历过重启，或原有的 SDK 会话（`/opt/embodied_edge/admin/sdk-sessions/...`）已过期/需重新校验可写状态，可在机上直接触发本地恢复脚本重建 SDK 会话与全部服务（同样不自动触发任何动作）：

```bash
q1_active=/home/user/embodied_edge/config/onboard-active.json
q1_release=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["release"])' "$q1_active")
req_id="manual-$(date +%s)"
python3 "$q1_release/tools/processes.py" --active "$q1_active" recover --request-id "$req_id"
```

可通过以下命令轮询恢复进度，直到 `status` 变为 `succeeded`：

```bash
python3 "$q1_release/tools/processes.py" --active "$q1_active" recovery-status
```

---

## 4. 启动后核对与日志位置

启动完成后，再次执行 `status` 确认所有角色均为 `running: true` 且 `configuration_matches: true`。常用日志路径如下：

| 路径 | 用途 |
| --- | --- |
| `/home/user/embodied_edge/config/onboard-active.json` | 当前激活的发布包、配置、端口与日志指针 |
| `/home/user/embodied_edge/state/processes/{sdk,policy,console}.json` | 各角色当前 PID、启动参数与最新日志路径 |
| `/robot/persist/log/embodied_edge/processes/<时间戳>/` | 各进程标准输出日志（`sdk.log`、`policy.log`、`console.log` 等） |
| `/robot/persist/log/embodied_edge/sdk-flight/` | SDK 反馈、发布、停止与审计日志 |
| `/robot/persist/log/embodied_edge/policy-flight/` | 策略推理输入/输出及飞行日志 |
