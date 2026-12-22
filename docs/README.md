# 已验证知识与当前操作

当前文档只维护有代码、配置摘要、测试或真机记录支撑的内容。历史模型的验收不等于6000模型已经完成同样动作；软件通过不等于真机动作完成。

Q1统一服务已切换为普通进程，启动不自动动作。部署目录按SDK指引统一为`embodied_edge`，最新操作与验证范围见[Q1当前操作页](q1/operations.md)。6000起身与持续保持已有用户现场确认；自动停止排查与连续运行边界见[本轮记录](deployment/2026-11-16-q1-continuous-standing.md)。舞蹈效果和50Hz闭环尚未验收。

- [Bumi 统一控制台与任务](bumi/operations.md)（共享模式、动作目录和任务链路；不使能）
- [Bumi 统一业务部署验收](bumi/2026-11-21-unified-business.md)（正式部署、任务推进/取消/失鲜、数值对比与浏览器边界）
- [Bumi 实机 21 关节 PD 参数导出与仿真失真分析](bumi/2026-11-28-sim-to-real-gap-and-joint-pd.md)（附机器可读 [JSON 导出](bumi/2026-11-28-bumi-joint-pd-export.json)；含真实 `kp/kd`、实测 `tau/exp` 回归、6 大 Sim-to-Real 失真与训练优化清单）
- [Q1 当前控制台操作](q1/operations.md)
- [Q1 服务就绪与显式动作](q1/service-readiness.md)（默认可写服务，部署/恢复不自动执行动作）
- [Q1 一键恢复](q1/one-click-recovery.md)（后台重建服务/会话，回到未使能待命，不恢复旧动作）
- [7000八极拳失衡日志交付与分析](q1/2026-11-17-baji-fall-analysis.md)（只读导出，区分控制时序、参考姿态与失衡后的停止）
- [八极拳当前部署限制与训练一致性核查](q1/2026-11-18-baji-deployment-audit.md)（只读核对实际SDK；前期限幅、足姿反算与最新现场说明）
- [Q1 详细 Debug 日志](q1/debug-logging.md)（控制台开关、按播放关联策略和 SDK 证据）
- [Q1 全关节无阻尼失能与阻尼停止](q1/motor-disable.md)（22轴HAL命令，保持驱动与反馈）
- [控制台实时数据表与布局](console/telemetry.md)
- [Q1 SDK、坐标、参数与控制契约](q1/sdk-and-lowlevel-integration.md)
- [上一版已验证行为与本次继承](q1/verified-baseline.md)
- [实际服务职责与接口](architecture/services.md)
- [SDK执行代际分配与共享设备](architecture/execution-epochs.md)
- [构建、部署与迭代检查](deployment/build-and-deploy.md)
- [高动态舞蹈参考动作零重训优化与部署说明](deployment/motion-optimization.md)（Q1/Bumi 同步降速、骨盆倾角软限幅、零相移低通与 FK 重建）
- [Q1 运行日志与单版本发布](deployment/q1-nonblocking-logging.md)（日志拥塞不撤销控制，发布验证后自动清理旧包）
- [Q1 机上服务启停操作指南](deployment/q1-service-start-stop.md)（登录 Q1 本机后查看状态、停服、启动与重建会话操作）
- [Q1重启后恢复与重新部署](deployment/q1-restart-and-redeploy.md)
- [PICO PC 端已验证接线](teleoperation/pico-pc.md)
- [PICO 自动重连绑定与 H1 首帧输入修正](q1/2026-11-21-pico-h1-reconnect-and-input.md)（绑定故障证据、五点中立映射、人体参考定格与离线回放）
- [知识维护与范围](maintenance.md)
- [Q1 连续站姿推理与自动停止排查](deployment/2026-11-16-q1-continuous-standing.md)
- [Q1 只读推理预览与50Hz观测](deployment/2026-11-16-q1-inference-preview.md)（验证样本回放，无动作下发）
- [BlinkMorph 双模型本地生成与装配](deployment/blinkmorph-split.md)（保留最初本地交付范围；后续部署见本轮记录）
- [BlinkMorph 模型优化脚本使用](deployment/blinkmorph-model-optimization.md)（导出、原模型输出对比、CPU基准与ORT profiling）
- [Q1 自带里程计的 ROS2 输入接入](q1/2026-11-22-ros2-odometry-input.md)（私有输入进程验证、MC 初始化依赖及待确认项）
- [Mimic 40000 Q1 Motion 推理基准](q1/2026-11-22-mimic-40000-inference-benchmark.md)（默认两线程平均 28.69 ms；纯推理、未激活新模型）
- [Mimic 12000 独立核对与 ONNX 加速分析](q1/2026-11-22-mimic-offline-audit-and-optimization.md)（621 帧独立重算、本机优化及待验证图压缩路线；未部署）
- [Mimic 12000 起身抖动分析](q1/2026-11-22-mimic-stand-jitter.md)（实际 24.65 Hz、启动/回中立目标跳变；离线复现，未修改真机控制）
- [Mimic 12000 Q1 正式部署](deployment/2026-11-22-mimic-12000-deployment.md)（新模型已激活；ROS2 里程计已接通，Motion 零动作预览就绪，真机站立待验收）
- [Mimic 12000 本机适配与待部署](deployment/2026-11-21-mimic-12000-local.md)（新反馈输入、正式包离线验证及尚缺的真机输入）
- [BlinkMorph 20000 发布记录](deployment/2026-11-18-blinkmorph-20000.md)（最新双模型、动作资源、一键恢复及详细Debug日志）
- [BlinkMorph 7000 交付与验证](deployment/2026-11-17-blinkmorph-7000.md)（双模型和新动作库已正常可写部署；未使能预览约49.76Hz，真实动作待验收）
- [功能设计与实现范围](design/README.md)（含 BlinkMorph 双模型、控制台双模式与7000连续站立；逐项标注实施及验收状态）

2026-11-14清理了90份旧文档/附件，先逐文件校验完整归档，再移除过时设计、计划、重复部署快照及仅中立试验说明。归档位于`artifacts/documentation/history/2026-11-14-before-sdk-inheritance.tar.gz`，旁边manifest保留原路径和SHA256。Git历史及原始真机报告保留；归档不是当前操作入口。
