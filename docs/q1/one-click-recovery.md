# Q1 一键恢复

控制台顶部的“一键恢复”用于截图中HTTP仍在线、但SDK/策略故障导致使能按钮不可用的情况。它是显式运维操作，与使能、站起来和动作播放分开；会停止当前控制，执行前请让可靠支撑承重。

最新恢复语义见[服务就绪与显式动作](service-readiness.md)：正常可写待命不自动动作，机械与数据条件在执行链路保留。下方早期只读fallback意图说明属于旧行为，当前恢复不再继承只读部署模式。

## 页面行为

- 不要求SDK先disarmed，不申请浏览器操作权，也不依赖浏览器心跳。
- 请求返回后由临时后台任务执行。页面关闭、刷新或重启不取消任务；新页面继续读取持久化恢复状态。
- 重启后自动重新连接页面接口。旧的使能/动作POST不会跨服务实例自动重放。
- 恢复中显示阶段并暂停新的动作入口；失败显示原始原因，按钮可再次点击。
- 成功必须满足项目进程与active一致、SDK连接、模型预热就绪、无任务、published=0、日志健康以及未使能。随后用户通过页面显式操作。

“已接受”只证明请求排队，不表示恢复成功。新鲜数据或机械范围仍不满足时，不伪造就绪，也不通过恢复动作自动改变机器人姿态。

## 执行顺序

复用现有普通进程管理和SDK会话工具，不新增常驻服务，不修改robot-runtime、厂商驱动、固件或开机服务。

1. 保存故障摘要和SDK/策略各最多1MiB日志尾部，保留已有日志及owner锁inode。
2. 根据已登记PID、启动时间与exe停止项目console、policy、SDK；不强杀、不停止厂商进程。
3. 复用目标端install.py，先建立无动作的传感bootstrap，再调用现有root保护SDK会话工具核对现场数据与唯一writer。
4. 建立正常可写服务配置，不沿用部署留下的只读模式；无需在部署时确认吊架。
5. 启动SDK、policy-runner、control-core并执行就绪检查。旧动作、使能状态和PICO采集任务不自动继续。

失败时若留下只读bootstrap，记录其精确active摘要；再次点击可在该摘要未被其他部署修改时恢复原先可写意图。其他主动部署/配置修改不会被这条重试意图覆盖。

如果SDK会话拒绝导致安装流程停止了页面，失败处理会尝试单独恢复control-core，让原始错误和重试按钮可见；不会因此启动SDK写入或策略任务。进程身份、端口或发布完整性检查失败时仍明确报告失败。

恢复与普通发布不能并发修改active；部署流程检测正在运行的恢复任务并拒绝另一发布。重复请求和不同浏览器同时点击共享同一恢复任务，不重复启动writer。

## 状态与日志

| 路径/接口 | 用途 |
| --- | --- |
| GET/POST `/v1/blinkmorph/recovery` | 状态/固定恢复请求；沿用同源与页面令牌检查，无浏览器独占会话 |
| `/home/user/embodied_edge/state/recovery/current.json` | 当前任务、阶段、终态；私有字段不返回页面 |
| `state/recovery/requests/<request_id>.json` | 跨服务重启的请求去重与结果 |
| `state/recovery/requests/<request_id>.log` | 后台任务输出 |
| `state/recovery/requests/<request_id>-evidence/` | 故障摘要及有界日志尾部，非完整训练数据备份 |
| `state/process-upgrade-*/` | 现有安装流程的active/配置备份与版本清理收据 |

恢复状态查询不调用策略RPC，不持有项目进程管理器锁。工作进程退出但没有写成功结果时，页面显示恢复中断，不保持虚假的“正在恢复”。

服务端接受的JSON只有client_id、request_id，不接受任意程序、命令、路径或权限选项。令牌只用于既有同源请求保护，不是浏览器独占操作权。令牌只在内存随页面服务实例更新，不写入URL或日志。

## HTTP完全停止时的入口

本次没有增加独立常驻管理HTTP进程。控制台HTTP已经完全退出时，浏览器无法向它提交新请求；已接受的后台恢复仍会继续。需要从PC使用现有项目CLI发起同样的恢复：

```bash
# 在Q1以项目部署账号run执行；active确定当前发布位置。
q1_active=/home/user/embodied_edge/config/onboard-active.json
q1_release=$(python3 -c 'import json,sys;print(json.load(open(sys.argv[1]))["release"])' "$q1_active")
python3 "$q1_release/tools/processes.py" --active "$q1_active" recover --request-id "manual-$(date +%s)"
python3 "$q1_release/tools/processes.py" --active "$q1_active" recovery-status
```

普通服务启停不自动创建恢复任务，也没有新增自动重启或自动动作机制。关机、硬件急停或厂商反馈缺失不能由本按钮伪装成恢复正常。

## 验证范围

本地回归覆盖任务去重、脱离HTTP生命周期、失败/中断、精确只读fallback重试、部署并发、拒绝任意命令、页面重连、旧POST不重放和无自动动作。真机验证记录另保存在 `artifacts/q1/one-click-recovery/2026-11-17/`，以本次实际记录为准，不把单次恢复当作长期站立验收。

2026-11-17：控制API 59项、部署工具73项通过（另3项跳过），页面DOM两种环境通过，ARM64依赖12对象通过。暂停项目SDK/策略后，经页面共用的recover管理入口恢复三项服务，保持可写、未使能、无任务、目标发布数0，模型预热及推理预览就绪。真实Chrome加载超时，未触发页面点击；不将本地页面回归写成真机浏览器端到端验收。最终包为 `c283f3a05f353acd1c69682dc88d5837d24c07a36c45947b67f6065c13861edf`，实际部署后状态见上述目录的 `final-state.json`。
