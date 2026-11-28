# Bumi 统一控制台与不使能任务

当前 Bumi 和 Q1 复用同一 `console-web`、`ControlService`、`RemotePolicyBackend`、控制命令、请求去重与代际、策略 RPC。Bumi 适配层提供真实 SDK 反馈、模型特征与参考帧；没有独立的只读页面或任务 API。当前部署可以选择动作、准备、推进推理预览、取消和完成软件任务，电机发送仍由 runtime 阻断。

本项目未实现或验收 Bumi 电机使能、目标发布、停止与 watchdog 契约。软件任务完成不表示机械动作完成；`armed=false` 表示本项目没有使能，不说明厂商系统的机械状态。

## 统一业务入口

打开 `/console`；`/` 跳转到该页面，`/blinkmorph` 保持兼容。页面通过同一个 Controller 的状态轮询和回调运行：

```text
console-web Controller
  → control-core /v1/control/state、/v1/control/commands
  → RemotePolicyBackend / policy RPC
  → policy-runner / Bumi 模型与参考适配
  → bumi-sdk-server / 新鲜真实反馈
```

页面目前沿用 `/v1/blinkmorph/state`、`/v1/blinkmorph/commands` 兼容路由，它们和 `/v1/control/*` 指向同一处理器。命令必须携带页面 token、request_id 和 expected_generation；重复请求返回原收据，冲突/过期代际拒绝。公共模式、命令、模型、动作及配置 DTO 位于 `crates/edge-core/src/controller.rs`。`crates/control-core/src/bumi.rs` 仅提供本体遥测 JSON。

板上当前目录：

| 项目 | 内容 |
| --- | --- |
| 模型 | `bumi-mimic-reference`，`bumi-reference-v1`，输入 `[1,570]`、输出 `[1,21]` |
| 模式 | `motion` 可用；统一 `human_h1` 项明确标为缺少兼容模型，不能选择执行 |
| 动作 | `mimic-2`：完整 342 帧；`mimic-2-first-half`：前 171 帧，均为同一真实参考的不同范围 |
| 配置 | `bumi-reference-preview-v1`，校验模型、目录和参考摘要后提供，不接受浏览器草稿授权 |

动作和模式来自后端目录，不在前端硬编码一组伪动作。现有资源没有兼容 H1 模型，因此不能宣称人体模式已联通。板上只有一条已装配参考，不能把其两个范围描述为两条独立舞蹈。

不使能操作流程：选择模型、模式、动作和配置 → **准备任务（不使能）** → **推理预览（不使能）** → 查看参考帧推进、真实反馈和模型输出 → **取消任务**。准备复用 SelectMotion/Prepare，预览复用统一 Preview 命令，取消复用 Cancel；切换动作/模式会撤销旧任务并清空历史。参考播完进入 completed，明确标注机械完成未观测。

页面加载不自动发命令。使能、站起、真实播放与硬件停止按钮保持禁用；直接发送真实 Start 也由后端拒绝。PICO、恢复、Debug 开关及页面进程管理尚未由 Bumi 提供，页面显示实际原因，不把它们伪装为已完成。

## 反馈、特征与权限

官方依据为[综合文档](https://web.noetixrobotics.com/docs/)及[固定版本 SDK](https://github.com/Noetix-Robotics/noetix_sdk_bumi/tree/95b264598ed671a76f7959a69c21b1b99f40c0b2)，来源与许可证见 [vendor 说明](../../vendor/noetix_sdk_bumi/README.md)。SDK 3.1.0、21 关节。Jetson 客户端通过 DDS 读取运控板；本项目不修改运控板。

`HighController.init()` 的模式请求由项目 `bumi-readonly-guard.so` 拦截。桥接确认拦截一次后才接受反馈。后续 SDK 控制/电机及 DDS application write 全部阻断并报告故障；DDS 发现与状态订阅正常。没有调用 LowController.init、set_joint 或高层运动方法，退出也不发送硬件命令。当前部署只有这一项目 SDK 接收桥接。

反馈保留回调接收时间与序号，读取缓存不更新时间。超前、超过 150 ms、无效四元数或非有限数据拒绝推理。反馈失鲜会撤销任务、递增代际并清空特征历史，恢复后回到 disarmed，不恢复旧任务。浏览器显示有效期为 500 ms，重复反馈序号不会刷新本地有效期；与服务端 150 ms 的推理资格分别显示。关节表保持稳定 DOM。

参考模型使用 5 帧、每帧 114 维：参考 q/dq、相对躯干方向、角速度、实测关节偏差/dq、上一帧裁剪 action。关节和四元数顺序、50 Hz 参考帧率、资源 shape 与摘要均校验；特征和 action 裁剪为 18。IMU 到躯干包含腰部 yaw 变换，初始 yaw 与参考对齐。模型 SHA256 为 `43451654f438fa0651e6fcc731ce947e8aa97203b3d7c1bc9da060fde7da3d18`，必须通过实际 warmup 才就绪。早期 355 维行走影子模型是历史交付，不是当前参考动作契约。

原始反馈、模型输入、原始/裁剪 action、请求目标和 SDK 发布分别记录。预览目标不是实际发布目标。未知设备采样时间、机械标定及原始电机 error 含义保持未知。SDK 收据或软件完成不能作为机械完成证明。

## 部署与访问

仍为 runtime → policy → console 三个普通进程，逆序停止，不使用 systemd、不改厂商服务或开机配置：

```text
/opt/embodied_edge/releases/<sha256>/       程序、SDK 桥接、依赖、密封分发包
/home/user/embodied_edge/bin/               本机服务启停脚本（bumi-services.sh）
/home/user/embodied_edge/config/            runtime/policy、DDS、onboard-active.json
/home/user/embodied_edge/models/<sha256>/   模型、参考、目录副本
/home/user/embodied_edge/run/               私有 socket，0700
/home/user/embodied_edge/state/             进程身份、active 备份、验收摘要
/robot/persist/log/embodied_edge/
  processes/<time>/                         stdout/stderr
  sdk-flight/                               原始反馈、拒绝、故障 JSONL
  policy-flight/                            输入/输出、任务、故障 JSONL
```

进程以板卡部署用户 `noetix` 运行。模型/参考只在板上复制和验证，不传回开发机。推理目标周期 20 ms；反馈与输入输出 JSONL 按约 10 Hz 采样，推理计数与实际观测频率单独显示。日志不自动截断，本次不是长期稳定性验收。

在已有 Rust 1.90/ARM64 GNU 开发容器中构建：

```bash
bash scripts/bumi/build-arm64.sh
python3 scripts/bumi/deploy.py --package artifacts/bumi/services/arm64/实际代码包摘要 --stage-only
```

`--stage-only` 只装配临时包。正式安装需要 sudo 创建既定目录，随后以普通用户启动项目进程。更新前先用当前 active 管理器停止旧栈；保留 PID/start ticks/exe 核验、owner lock inode 和历史证据。安装/启动不执行机器人动作，不自动恢复任务。

### 开机后一键拉起服务

仓库源文件为 `scripts/bumi/onboard-services.sh`，板上固定入口为 `/home/user/embodied_edge/bin/bumi-services.sh`（自动读取 `/home/user/embodied_edge/config/onboard-active.json`，不写死 release 摘要，必须以普通用户 `noetix` 运行）。启动后三进程按 `runtime → policy → console` 顺序拉起并等待 `/health` 就绪，**不自动使能或执行机器人动作**（保持 `disarmed`、`published=0`）。

1. **在 Bumi 本机执行**（SSH 登录 `noetix` 后）：

```bash
/home/user/embodied_edge/bin/bumi-services.sh start     # 拉起三服务并核对 /health
/home/user/embodied_edge/bin/bumi-services.sh status    # 查看三进程 PID 与 /health
/home/user/embodied_edge/bin/bumi-services.sh restart   # 逆序停止再重新拉起
/home/user/embodied_edge/bin/bumi-services.sh stop      # 逆序停止三服务
/home/user/embodied_edge/bin/bumi-services.sh logs      # 查看最新一次启动的日志尾部
```

单进程启停同样支持：`start-sdk` / `stop-sdk`、`start-policy` / `stop-policy`、`start-console` / `stop-console`。

2. **从 Mac / 开发机远程一条命令拉起**：

```bash
ssh -p 2222 noetix@192.168.54.58 "/home/user/embodied_edge/bin/bumi-services.sh start"
```

3. **建立控制台端口转发并打开页面**：

```bash
ssh -p 2222 -N -L 18772:127.0.0.1:8772 noetix@192.168.54.58
```

随后在浏览器打开 [统一控制台](http://127.0.0.1:18772/console)（若开启系统代理，确保 `127.0.0.1` 直连）。

如需直接调用底层管理器，等价命令为：

```bash
bumi_active=/home/user/embodied_edge/config/onboard-active.json
bumi_release=$(python3 -c 'import json,sys;print(json.load(open(sys.argv[1]))["release"])' "$bumi_active")
python3 "$bumi_release/tools/processes.py" --active "$bumi_active" status
python3 "$bumi_release/tools/processes.py" --active "$bumi_active" start
python3 "$bumi_release/tools/processes.py" --active "$bumi_active" stop
```

开启显式 loopback 转发兼容参数时，localhost/127.0.0.1 的临时转发端口也可使用；Origin 必须与 Host 一致，不能接受外部站点来源。当前用户的 `localhost:61854/console` 若仍保留相同转发也可刷新使用。`/api/bumi/status` 和 `/v1/robots/bumi/telemetry` 是遥测 JSON，不是另一套业务控制入口；`/health` 提供就绪摘要。

## 验证范围

在板上运行当前 release 自带工具：

```bash
python3 "$bumi_release/tools/verify-onboard.py" --report /home/user/embodied_edge/state/unified-business-final-2026-11-21.json
```

工具执行软件任务准备/预览/取消、幂等和过期代际、参考结束，以及已识别项目回调子进程短暂停顿后的任务撤销/恢复；验证真实 Start 被拒绝，独立 Python ORT/特征对比全在板上完成。不会执行使能或真机动作。前端共用 DOM 流程、Q1 兼容与浏览器验证边界见 [统一业务部署验收](2026-11-21-unified-business.md)。
