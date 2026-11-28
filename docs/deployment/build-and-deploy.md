# 构建、部署与普通进程管理

2026-11-18更新：正常部署默认可写，不再传`--hoisted-sdk`或`--sensor-only`；启动不执行动作。当前入口与恢复语义以[服务就绪说明](../q1/service-readiness.md)为准。下文旧选项说明仅供历史追溯。
重启恢复的完整步骤、可复制命令和故障检查见[Q1重启后恢复与重新部署](q1-restart-and-redeploy.md)。

仓库根为Cargo workspace。`control-core`、`policy-runner`、`robot-runtime`独立构建；Q1适配位于`crates/robot-runtime/src/adapters/q1`。不使用systemd部署，不修改厂商进程管理配置，不配置开机自启；服务启动不自动动作。

## SDK目录规范

依据[官方SDK快速入门2.1.6](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/PrimeBot_SDK%E5%BF%AB%E9%80%9F%E5%85%A5%E9%97%A8%E4%B8%8E%E9%9B%86%E6%88%90%E6%8C%87%E5%8D%97.md#216-%E7%94%A8%E6%88%B7%E5%8F%AF%E6%93%8D%E4%BD%9C%E7%9B%AE%E5%BD%95)（2026-11-14查阅），应用放`/opt`，模型/配置放`/home/user`，日志放`/robot/persist/log`；使用项目子目录隔离。该指引用于部署布局，不替换vendor已固定的消息接口版本。

```text
/opt/embodied_edge/
├── releases/<sha256>/        # control-core、policy-runner、页面和密封分发包
├── sdk/<sha256>/             # Rust q1-sdk-server及其依赖
└── admin/                   # root保护的SDK授权工具与配置证据
    ├── q1-sdk-session.py
    └── sdk-sessions/
/home/user/embodied_edge/
├── config/                  # active指针、私有认证key、部署配置
├── models/<release_id>/     # 策略实际加载的模型与参考资源
├── run/policy.sock          # 私有本机IPC，目录0700、socket0600
└── state/                   # 遥测缓存、PID身份和升级备份
/robot/persist/log/embodied_edge/
├── processes/<启动时间>/    # sdk.log、policy.log、console.log和ROS日志
├── sdk-flight/              # 实测关节、实际SDK目标、停止与故障
└── policy-flight/           # 模型输入、原始输出、收据与操作日志
```

`releases`中的密封分发包仍包含模型分发副本，以保留原包摘要和回滚依据；实际policy配置加载`/home/user/embodied_edge/models`的持久化副本，启动时核对其与密封清单一致。root保护的授权配置与工具位于`/opt/embodied_edge/admin`，防止普通配置修改直接授予SDK写入权限。普通进程均以`run`用户运行。

## 构建与部署

现有交叉环境中执行：

```bash
bash scripts/q1/build-sdk-arm64.sh
bash scripts/q1/build-onboard-arm64.sh
```

SDK使用`toolchains/q1/rootfs`和`toolchains/q1/aimdk_msgs`；ONNX Runtime为ARM64 1.23.2。输出为`artifacts/q1/sdk/arm64/<sha256>`及`artifacts/q1/onboard-services/arm64/<sha256>`。构建校验AArch64依赖闭包，并按SHA256SUMS密封。

```bash
python3 scripts/q1/deploy-onboard.py \
  --console-package artifacts/q1/onboard-services/arm64/实际服务包摘要 \
  --sdk-package artifacts/q1/sdk/arm64/实际SDK包摘要 \
  --ssh-key /home/kyokagong/code/QY01BAL2610000105/id_ed25519_QY01BAL2610000105.lf \
```

正常发布默认建立可写服务，不需要部署时确认吊架。旧的`--hoisted-sdk`与`--sensor-only`不再用于普通部署。增加`--stage-only`只传输并验证发布包，不改当前服务配置、不停止进程。

部署先检查任务空闲，按PID身份停止旧进程，保存旧active/配置，再启动传感bootstrap核对SDK数据与6000加载，最后显式启用可写SDK。正在执行的任务必须先通过页面停止。未发布且无任务的故障状态可进行升级恢复，不会恢复旧动作。正常升级使用默认可写服务；不允许无提示变回只读。

新版本验证待命、发布数为零且服务正常后，会自动清理旧服务包、SDK包和模型副本，保留 active 使用的当前版本；启动失败不清理旧版本。日志与授权证据独立保留。详见[运行日志与单版本发布](q1-nonblocking-logging.md)。

## Q1本机启停

以`run`用户在Q1执行，先从active获取当前发布位置：

```bash
q1_active=/home/user/embodied_edge/config/onboard-active.json
q1_release=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["release"])' "$q1_active")
python3 "$q1_release/tools/processes.py" --active "$q1_active" status
python3 "$q1_release/tools/processes.py" --active "$q1_active" stop
python3 "$q1_release/tools/processes.py" --active "$q1_active" start
```

进程后台运行，退出SSH终端不停止。启动顺序SDK→policy-runner→control-core，停止逆序；不自动重启崩溃进程。管理器拒绝复用PID、配置变化后的静默复用及不完整进程栈。不要手动并行运行旧SDK或厂商MC。

`stop`是停止这三个项目进程；页面“停止”是终止动作，保留服务。重启进程不会延长SDK授权期限；到期后用[操作文档](../q1/operations.md)中的显式授权流程建立新会话。恢复启动仍需页面准备任务并持续按住运行。

## 验证与历史

可写交付核对实际API `runtime_read_only=false`、`execution_available=true`、`execution_scope.kind=hoisted_sdk`、6000模型加载/预热、22轴反馈/温度和日志健康；仅页面可打开或PID存在不足以证明接通。检查期间不发送任务或操作者按住许可。

本轮普通进程回归41项通过；ARM64依赖闭包12个对象通过。证据位于`artifacts/q1/deployment/2026-11-14-ordinary-processes/`。旧三个项目unit在一次性授权下备份移除，备份保留于Q1 `/home/run/.local/state/embodied-edge/q1/history/retired-project-units-1794656951923490015`。旧目录和会话仅作历史，不再由当前启动入口使用。正常部署与SDK启用/退出路径均不调用systemctl。

当前核对只验证软件和真实通信，不包含6000站立/舞蹈的物理效果或模型能力评估，也未执行仿真。

普通进程目录迁移验收（2026-11-14）：服务包`52c33895d500103198fbfe11be44fc344c45cb284ab4a8e4805cbc4e17d2fc82`，SDK包`1485641e1cbe60a55e57a21363ac1cc5a52afa5622190f68f4d643ae255aa2e2`。`deploy-sdk-directories.log`记录启用成功；`live-verification.json`连续15次采样确认可写、执行可用、模型预热、22轴新鲜反馈与日志健康，全部保持disarmed、无任务、published=0。`process-layout-verification.json`核对三个普通进程、实际路径、独立policy映射ORT和三个旧unit文件不存在。

实时表格页面更新（2026-11-14）：当前服务包为`e024a7dc0b348f2358c94db72a96ce2ed709bffd02d26f11e3a73ccd490b7556`，SDK包保持上述`1485641e…`。部署、线上资源摘要和连续可写采样记录在`artifacts/q1/console-layout/2026-11-14/`；布局样本覆盖长错误与过期状态，详见[实时数据表](../console/telemetry.md)。

连接/故障展示更新（2026-11-14）：当前服务包`01787c2a0b8abed50bc4f26dbd0b9d211bd19bf5f9beaa365d74992ca847ff1a`，SDK不变。报告在`artifacts/q1/console-status/2026-11-14/`。首次部署因策略不可用而拒绝在未知任务状态下更新；随后核对SDK和策略进程已退出、仅控制台存活，使用项目管理器停止剩余控制台后重新部署，未使用systemd。退出原因尚未定位，不能将进程恢复写成通信根因已解决。部署日志为`deploy-recovered-stack.log`。

## Bumi 部署与本机启停

Bumi 使用相同程序/配置模型/日志根目录，以 `noetix` 用户运行 `runtime → policy → console` 三个普通进程（不使用 systemd、不改厂商服务或开机自启）。开机后可通过板上固定脚本一键拉起服务（动态读取 `/home/user/embodied_edge/config/onboard-active.json`，启动保持 `disarmed`、`published=0`）：

```bash
# Bumi 本机（noetix 用户）
/home/user/embodied_edge/bin/bumi-services.sh start

# 或从 Mac / 开发机远程拉起
ssh -p 2222 noetix@192.168.54.58 "/home/user/embodied_edge/bin/bumi-services.sh start"
```

脚本源码位于 `scripts/bumi/onboard-services.sh`，后续每次安装会自动同步到 `/home/user/embodied_edge/bin/bumi-services.sh`。完整构建、部署、启停与控制台转发见[Bumi 操作文档](../bumi/operations.md)。Q1 专有部署脚本与授权流程不直接用于 Bumi。
