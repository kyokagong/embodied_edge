# Mimic 12000 Q1 部署记录

2026-11-22，按用户开机后的部署指令，将 [本机已验证的适配](2026-11-21-mimic-12000-local.md) 正式激活到 Q1。只切换项目普通进程和配置，没有调用使能、起身、播放或遥操命令，没有修改厂商进程和配置。

## 正式运行版本

- 模型：`q1-mimic-12000-edfa919f89c32d27`。
- 策略输入契约：`mimic-compact-ref-feedback/v1`。
- 服务包：`b45df3c4467ae6b125d3bdef277e2defb9cfc71ce6f6d9c9c2be27b570edc3b3`。
- SDK 包沿用 `c4ca57358576f597fabe938a473840d5ac6d9376cc86b59d1ffb0aaa423afea3`。
- 正式入口：`/home/user/embodied_edge/config/onboard-active.json`。
- 模型目录：`/home/user/embodied_edge/models/q1-mimic-12000-edfa919f89c32d27`。
- 控制台：`http://192.168.54.41:8772/blinkmorph`。

初次激活时，新目录的 `neutral` 条目没有 `status` 字段，旧部署工具直接读取该字段导致 `'status'` 异常，服务暂留传感 bootstrap。修复为安全读取该字段，仍只将原有允许的舞蹈/八极拳和站立任务加入 SDK 授权；中立资源没有因此变成独立播放任务。新增本地会话回归覆盖缺失字段、起身资源和其他本体条目，21 项测试通过。

重新密封后的包与上一包 `f7af85f42d82551bfe3fea847f901ea083fb761fc3db1c16735d91be11995e03` 仅 `tools/sdk-session.py` 不同，模型、Rust 二进制、SDK 参数均未改变。安装器第二次成功完成正常可写激活，不是只读交付。旧正式包有本地密封副本，安装器保留升级配置备份；日志目录独立于版本清理。

## 本次实际核验

证据位于 `artifacts/q1/mimic-12000/2026-11-22/`：

| 检查 | 本次结果 | 证据 |
| --- | --- | --- |
| 普通进程安装与可写激活 | 成功，`publisher_enabled=true`，不自动动作 | `deploy-fixed.log`、`deployment-result.json` |
| 连续 5 次 API 状态 | 新模型和契约；加载、预热、SDK 绑定通过；`runtime_read_only=false`，`disarmed`，无任务，发布数均为 0 | `onboard-verification.json` |
| 文件与进程身份 | active 配置摘要、模型/元数据/清单摘要及 root helper 一致；三个正式进程；唯一 SDK writer、一个策略世界输入读进程 | `active-attestation.json` |
| SDK 原生反馈 | 已连接，22 个关节位置均为有限值 | `active-attestation.json` |
| 板端 ARM64 模型对照 | Motion/H1 各 260 次；最大误差 `1.049041748046875e-5`，小于 `1e-4` | `onboard-model-check.json` |
| 板端离线 FK | 306 帧对照通过；最大位置误差 `2.384185791015625e-7` m | `onboard-model-check.json` |
| 本地部署工具回归 | 21 项通过 | `catalog-regression.log` |

板端模型检查工具只执行图数值与资源对照，不连接机器人执行接口。API 和板端数值检查不代表新模型的物理站立/动作效果已验收。

## 尚未就绪的实际输入

正式服务连续报告 `preview_not_ready:mimic_world_odometry_not_ready:status=Some(0)`。部署期间 8 秒只读 ROS 采样收到 41 个 `/odom/status` 更新，值均为 0；`/odom` 和 `/odom_torso` 各有一个 publisher，但没有位姿样本。因此服务部署已完成，Motion 执行尚未就绪。尚未核实 `/odom` 输出 body 与骨盆坐标的对应关系，没有用固定参考根位姿或假有效位替代实际世界反馈。

实时 H1 仍缺少人体动作对应的机器人重定向参考轨迹。现有 XR Robotics 和 PC 接收时间逻辑保持原样；仅收到五点人体数据不能补齐新图必需的 `ref_feedback` 机器人参考。H1 离线图对照已通过，实时遥操尚未验收。

## 按钮不可用的后续只读诊断

用户反馈使能/站立按钮不可用后，核对到更直接的输入传输问题：厂商里程计的 `/aima/hal/imu/state` 和 `/aima/hal/joint/state` 订阅 backend 均为 `iceoryx`。厂商日志 `2026-11-22 11:02:47` 的 `InputTransportCheck` 明确记录 `imu_count=0, joint_count=0`，并提示检查 ROS2 发布与 iceoryx 订阅不匹配。本次随后只读 ROS2 采样确实收到 IMU 103 条、关节 102 条，仍未收到 `/odom` 位姿。对应证据为 `odometry-input-transport.json` 和 `odometry-root-cause.json`。

缺失位姿使 policy-runner 的反馈构造返回未就绪，control-core 将 Motion 的预览未就绪投影成 `execution_available=false`，前端据此禁用使能和站立。该源是本次适配选择的输入接线；模型要求的是固定任务世界中的真实端点/参考误差，并未强制指定 `/odom` 或厂商进程。应修复实际状态估计输入接线，而非将“模型已加载”当作在线控制已接通。

厂商配置另外启用了初始机器人状态门控，但本次没有证据证明这才是当前未初始化的直接原因；没有发出站立来尝试绕过门控，也没有修改厂商配置。

## ROS2 世界反馈和顺序慢帧更新

上述 `/odom` 输入阻塞已通过项目私有 ROS2 估计实例修复，取消缺失 MC 动作状态初始化依赖并保留 300 帧 IMU 标定。用户确认后，SDK 耗时预算和所有 Q1 顺序任务的帧级计时中断代码已删除并部署。新 active、真实反馈、零动作预览及 H1 尚缺输入的边界见 [ROS2 里程计接入记录](../q1/2026-11-22-ros2-odometry-input.md)。历史部署数据保留用于追溯。
