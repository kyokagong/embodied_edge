# 2026-11-21 Bumi 适配与无使能部署验收

本轮按用户授权新增 `robot-runtime` Bumi 反馈适配器，沿用独立 `policy-runner` 和 `control-core`，正式部署到 Jetson 算力板。用户另行明确授权使用官方默认密码取得部署所需 sudo；凭据没有写入配置、日志、报告或仓库。没有使能、电机目标发布、厂商服务修改、systemd 操作或 Git 提交。

## 实际部署

| 项目 | 本次结果 |
| --- | --- |
| 服务代码包 | `430d27003d07a4b30b39a0bc9e0ea13134a79cf4f451d6d65a98e0be45c942e7` |
| 板上最终 release | `/opt/embodied_edge/releases/6b2a89fa8529f44d840aaf301b99366b2e126c6742b169bbf012ebb6ad338031` |
| active | `/home/user/embodied_edge/config/onboard-active.json` |
| 实际模型 | `/home/user/embodied_edge/models/6b2a89fa8529f44d840aaf301b99366b2e126c6742b169bbf012ebb6ad338031/policy.onnx` |
| 模型来源 | 板上既有 `bumi-natural-21750`，摘要 `b99305b72091348546f29c1bc3784356b08ff4ef0cd4fd675067f7bb0bfe6acb` |
| 服务 | `bumi-sdk-server`、`policy-runner`、`control-core --robot bumi`，均以 noetix / UID 1000 运行 |
| 权限 | 程序 release 为 root 所有；run 目录 0700，两个本机 socket 0600 |
| 模型服务隔离 | 只有 policy-runner 映射 ONNX Runtime；runtime 和 control-core 没有映射 |
| 板上验收报告 | `/home/user/embodied_edge/state/verification-final-2026-11-21.json` |

本地代码包与板上最终 release 摘要不同：SDK 绑定、DDS 库和模型始终在设备本机装配并密封，没有传出板上模型或 SDK 文件。来源与摘要保存在最终 release 的 `notices/onboard-sources.json`。

## 正式路径实测

板上 `tools/verify-onboard.py` 对正式服务运行约 31.04 秒，采样 147 次状态，观察到 1,489 次新推理，约 49.76 Hz。21 关节、IMU、原始电机 error 和电池数据通过 SDK 回调进入 runtime，再经私有接口进入策略服务。推理输入 `[1,355]`，输出 `[1,21]`。

| 检查 | 结果 |
| --- | --- |
| ONNX 推理耗时 | 采样中位数 0.346107 ms，最大 1.237487 ms |
| 反馈接收至推理完成的最大年龄 | 采样最大 14.139523 ms；不代表硬件采样年龄 |
| 独立输出对比 | Python ORT 1.16.3 对比 Rust ORT 1.23.2，20 组相同输入，最大绝对误差 `1.9073486328125e-6` |
| 写入边界 | `runtime_read_only=true`、`execution_available=false`、`armed=false`、`published=0` |
| 模式选择 | SDK 初始化模式请求被拦截一次；未实际发送 |
| 命令拒绝 | 策略操作请求返回 `bumi_shadow_only_commands_disabled`；runtime 非 snapshot 请求被拒绝 |
| 反馈失鲜 | 暂停本项目 SDK 回调子进程后，HTTP 503、latest inference 清空、推理计数停止；恢复回调后新鲜反馈重新启动影子推理 |
| SDK workmode | 测试采样为 0；未解释成机械使能/失能证明 |
| 电机 error | 原始反馈包含 0、1，保留原值；未核实 1 的含义，不作可执行就绪判定 |

汇总证据：[verification-summary.json](../../artifacts/bumi/deployment/2026-11-21/verification-summary.json)。原始反馈与模型输入/输出保留在板上分离日志目录，不在本地报告附原始样本。

## 软件检查

- `cargo check --workspace --offline --locked`。
- ARM64 release 构建：三服务和发送阻断库。
- Bumi Rust 回归 5 项：新鲜度/guard、关节映射、观测历史/action、无效四元数，以及真实管道中拒绝过期首帧后恢复。
- Bumi 本地部署回归 4 项：发布完整性、PID 复用不误杀、配置变化不静默复用、实际 C 发送阻断退出码。
- 现有策略 RPC 回归 7 项通过，覆盖实例 fencing、帧期限、socket/配置所有权与配置兼容。
- 新增 Python 语法、shell 语法及新增 Rust 文件格式检查。

临时测试曾暴露一个接收恢复问题：SDK 启动阶段偶发约 195 ms 旧反馈，而初版会永久退出采样。已修正为拒绝旧帧并继续读取后续回调；没有放宽 150 ms 新鲜度阈值。增加了本地管道回归，正式路径的暂停/恢复验证也通过。两次验证脚本修正分别涉及 RPC enum 嵌套封装和板卡缺失 `/proc/.../children` 的兼容性；上述正式结果来自修正后实际运行。

## 尚未验收

Bumi 电机执行、SDK 停止/watchdog、IMU 安装坐标、机械零点、硬件采样时间、动作质量及长期运行均未验收。当前 Bumi 适配器只支持反馈和影子推理。原始错误码 1 需要后续查证；本轮没有忽略错误后进行电机执行。

[操作、构建与部署步骤](operations.md)。服务在本次交付结束时保留运行；启动或恢复这套服务不执行机器人动作。

最终审查另行保留配置反序列化对重复字段的严格拒绝，并消除启动 SDK 子进程时父进程退出的竞态。修正后重新构建、正式安装并完整复测，本文指标均为该最终版本。初次通过的发布汇总保留在 `artifacts/bumi/deployment/2026-11-21/verification-initial-release.json`，没有覆盖原始板上日志和报告。

后续补充：初次交付遗漏了通用控制台，只提供 JSON 诊断，这不符合统一页面设计。已用后续发布修正，当前页面与发布记录以[通用控制台补充部署](2026-11-21-console-deployment.md)为准；本文保留首次适配/推理验收快照。
