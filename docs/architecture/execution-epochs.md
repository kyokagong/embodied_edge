# SDK执行代际分配与共享设备

操作请求`generation`用于control-core命令并发校验；SDK执行绑定中的`control_epoch`用于拒绝过期执行任务。两者不是同一个计数器。执行代际也不是厂商SDK或其他开发程序的全局控制编号。

## 原子分配契约

`edge-core::execution_wire::Request::PrepareNext { binding }`请求由robot-runtime在单次Prepare处理内分配下一代际：

1. 沿用现有认证、运行会话、模型/硬件资格、本体来源和独占检查。
2. 运行时必须为Disarmed；不会通过增加代际抢占Ready、执行中、停止中或故障中的任务。
3. 最高已接受代际使用checked_add(1)，成功验证及Prepare后才更新；失败不消耗代际。溢出返回`execution_epoch_exhausted`。
4. 响应`prepared_binding`返回完整SDK绑定。policy-runner核对除执行代际以外的身份均与请求一致，并使用返回绑定执行Permit、Target和Fence。
5. 原`Prepare`仍接受客户端显式代际，但保持严格大于最高已接受值的规则；不返回新分配字段，避免对旧客户端引入不必要的响应字段。

所有SDK新绑定入口采用PrepareNext：策略启动绑定校验、普通任务准备、站姿准备、开始前SDK已失能时重新准备，以及停止恢复。恢复Fence必须针对新的返回绑定真正成功，不能复用已退休代际，也不能把身份不匹配当作成功。

PrepareNext与Fence不发送Target；未使能预览不调用PrepareNext，不占用执行代际。

## 生命周期与页面

最高代际由SDK运行时持有；单独重启policy-runner不清空它。SDK本身重启会创建新`runtime_session`，旧会话绑定失效，新会话重新计数。不能通过重启SDK绕过另一个开发者的占用。

SDK认证诊断`execution_identity`包含：

| 字段 | 含义 |
| --- | --- |
| `runtime_session` | SDK当前运行会话 |
| `highest_control_epoch` | 最高已接受执行代际，十进制字符串 |
| `active_control_epoch` | 当前有效绑定代际；停止确认后为空 |
| `task_id` | 当前绑定任务；无绑定时为空 |

控制台以固定表格显示操作请求代际、SDK运行会话、最高执行代际、当前绑定代际；共享遥测显示相同执行身份。数字使用字符串，避免JavaScript超过2^53后丢失精度。策略连接不可用时不能将保留的执行身份当作当前状态。

## 本次问题的源码原因

此前policy-runner用自身`monotonic_ns()`生成控制代际，它是从进程内首次调用开始计时。仅重启策略服务会使数值重新变小；SDK仍持有原最高值，因此拒绝为`retired_execution_epoch_or_runtime`。此外，开始前重新Prepare和停止恢复复用已接受代际，也违反严格递增规则。原子分配处理这两类问题，不删除旧绑定拒绝规则。

## 共享机器人边界

不同开发者可顺序使用同一SDK服务；同一时刻保持一个执行owner。另一个进程直接使用厂商SDK不经过这里的代际分配，不能靠本计数器判断其是否占用。仍应保留SDK writer检查、现场协调及停止处理；本次部署不修改其他项目服务、厂商服务或systemd。

测试覆盖见`crates/robot-runtime/src/blinkmorph_execution.rs`、`execution_v3.rs`和策略服务的绑定/停止恢复测试。真机观察、策略重启与包摘要见本次实施记录，不将软件回归视为机械动作验收。

## 2026-11-15 软件与真机只读验收

部署包：统一服务`beac10492193fc9dd6004381b6616fc5abd76307bda9815e3d513bc11be55356`，SDK `b71302b35d1438ba34f71efe1f798396533e7b0f43ae2241c9765ef91b63a965`。本次只重启policy-runner，SDK PID92992与控制台PID93022保持不变，策略PID93009变为94182，同一运行会话最高代际由2增加到3。启动绑定校验通过、阻塞为空、保持disarmed。20次采样中预览序列25→114，执行代际保持3，22轴反馈新鲜且发布数始终0。

证据：[策略单独重启及连续采样](../../artifacts/q1/runtime-epochs/2026-11-15/live-epoch-restart.json)、[最终部署](../../artifacts/q1/runtime-epochs/2026-11-15/deploy-retry.log)、[页面资源摘要](../../artifacts/q1/runtime-epochs/2026-11-15/live-assets.json)。首次写入校验因时间戳未推进拒绝；确认后续采样确实递增后按原流程重试成功，未放宽新鲜度规则。未执行机器人动作。

回归：edge-core执行契约25项、robot-runtime执行模块80项、policy-runner 58项（另1项忽略）、control-core 53项、部署工具44项通过；前端代际字符串及超时/恢复检查通过。本地Chrome桌面和手机视口各30次变化数据采样，14个遥测表格布局位移为0、DOM/滚动保留且无JS异常。真实LAN接口与资源读取已验证；本机Chrome直接访问LAN的CDP测试在主文档请求后未获得响应，因此不将它计作真实浏览器验收成功。本次没有修改systemd或提交Git。

页面执行代际只来自SDK诊断。预览推理的独立诊断trace用于关联输入输出，不代表已取得SDK执行绑定；不应将其序号或诊断身份当作SDK最高执行代际。
