# Q1 自带里程计的 ROS2 输入接入

Q1 已安装并运行厂商足式里程计，路径为 `/robot/software/legged_odom/bin/aima-legged_odom-app`，不需要重新开发估计算法。本次复用该程序，不修改厂商原文件、原进程或启动配置。

## 已核实的问题

1. 厂商配置通过 iceoryx 订阅关节和 IMU，而现场有效输入通过 ROS2 发布；原进程日志报 `imu_count=0, joint_count=0`。
2. 采用项目私有配置、ROS2 订阅、独立输出话题的限时实例已收到传感数据；日志为 `mapped_mode=name, mapped_count=22`，避免依赖 HAL 数组原始顺序。
3. 接通输入后仍被 MC 初始状态门控阻塞；当前 `/aima/mc/common/state` 没有发布者。将参数 source 改为 heuristic 后，日志仍为 `state=unknown, source=mc, allowed=false`。因此仅修复传输不能恢复新模型的动作入口。
4. 限时只读验证中取消该私有实例的 MC 初始状态门控后，保留原有 300 帧陀螺仪和加速度计静止标定，得到 `INIT_SUCCESS (2)`、`RUNNING (4)`，共 688 个位姿样本。该验证没有下发动作，不代表姿态精度已验证。
5. 里程计输出朝向在启动时归零，必须核对它与 SDK IMU 世界基准的差异。对提供的机器人参考做 361 个纯坐标换基对照，通过数学一致性检查；这不是同步实测标定，也不是物理仿真。

## 接线实现

- `crates/robot-runtime/src/adapters/q1/odometry_process.py`：项目所有的只读估计输入进程，使用 Q1 安装的估计器；私有话题前缀 `/embodied_edge/q1/odometry`。用户确认后，移除对缺失 MC 状态的初始化依赖；陀螺仪、加速度计各 300 帧启动标定仍须完成。
- 普通进程管理增加可选 odometry 输入角色，启动顺序 SDK → odometry → policy → console，退出顺序反向。没有新增电机 writer。
- 安装配置绑定独立输入配置摘要，policy-runner 支持明确的私有位姿话题，模型权重及原始资源不变。
- 本机策略库 82 通过、1 跳过；输入配置 3、启动器 9、进程管理 10、恢复 11、SDK 会话 21 项通过。
- ARM64 暂存包 `d0a152cd53ceef717ae44c5125d88d4fcf1e006aa3600d444ced94b8ab932cdf` 构建及 12 个依赖对象核验通过。该包保留 MC 门控，未部署；不应作为能起身的完成版本。

## 用户确认后的改动与验证

此前自动审批阻止直接移除 MC 门控；用户已明确同意实施，并确认 Q1 起身、站立、动作播放和 PICO H1 全部顺序任务移除帧级计时中断。正式实现删除 SDK 调用耗时预算和 Episode 推理/回执到期判断，以及顺序 RPC 的逐帧到期判断，不依赖运行开关。20 ms 仍是调度的目标周期，不是中断阈值。

任务身份、认证、序列、数值检查、机械限位、真实传感有效性、整体任务执行资格和显式停止仍保留。协议 deadline 字段的结构校验仍用于兼容旧消息格式，不拿该字段与当前时间比较来中止慢帧。

里程计启动世界坐标会归零。policy-runner 固定一次 odometry→SDK IMU 世界坐标旋转来转换位置，实际骨盆姿态继续取 SDK IMU，保留其原有安装假设；没有宣称 IMU 安装已标定。每个任务固定参考轨迹的世界对齐，不逐帧追随实测值重置目标。

- 限时运行正式输入 helper：关节 2234、IMU 2233、骨盆和 torso 位姿各 768 条，最终 status=4，干净退出，零动作命令。
- 50 组实测配对位姿与训练 FK 对照：骨盆→torso 位置误差最大 5.55e-17 m，四元数误差 2.22e-16；关节发布 stamp 与位姿 stamp 差最大 12.083 ms，不将其当作已验证测量同步。
- 策略库 83 通过、1 跳过；edge-core 36、robot-runtime 101、真实本地 TCP 集成 13、只读集成 4 通过。慢帧回归覆盖计算/SDK 延迟、旧帧元数据不终止任务以及显式停止有效。
- 输入配置 3、启动器 9、进程管理 10、恢复 11、SDK 会话 21 项通过。ARM64 SDK 58、服务 12 个依赖对象校验通过。

证据位于 `artifacts/q1/mimic-12000/2026-11-22/`：`private-input-verification.json`、`world-basis-offline.json`、`private-odometry-probe-*.log`。实际部署结果单独追加，未使能预览和软件回归不代表真机站立验收。

## 本次正式部署

- 服务：`93856f9bc0f44523a0379066a52e73acff602758591de6ab9eaebc60af522e99`；SDK：`a6f3e10986194757a0d203823d6c8193ba8c6dec4b9b605305dd79ab70ecdb97`。模型仍为 `q1-mimic-12000-edfa919f89c32d27`，权重未修改。
- SDK、odometry、policy、console 四角色已由普通进程管理，只有一个 SDK writer。SDK 确认为正常可写 `operational_sdk`，不是只读交付。
- 正式实例日志显示 gyro/accel 各 300 帧标定完成，status=4；配置和实际进程/模型摘要一致。原厂进程、文件和启动配置未修改。
- API 已显示 `execution_available=true`、无阻塞项、预览持续完成，实际输入为 `[1,930]`、`[1,670]`、`[1,160]`。`live-model-feedback.json` 保存实际 SDK IMU、里程计位置与参考反馈来源。
- Q1 上 520 组离线模型输入对照通过，最大误差 `1.04904e-5`；306 组参考 FK 最大位置误差 `2.38419e-7 m`。
- 初次包装脚本在 `set -u` 下 source ROS2 报 `AMENT_TRACE_SETUP_FILES: unbound variable`；现仅在 ROS2 环境载入阶段暂时关闭 nounset，真实板端 `--help` 和重新部署通过。失败日志保留。
- 部署前 SDK 旧写入审计命名空间已达 4 GiB，出现容量耗尽和漏记。停止服务后，44 个已有 SDK 传感/审计会话约 4.287 GB 原样移动到两个 `retained-sdk-archive-*` 目录，逐文件 SHA256 索引保留；没有删除原始记录或替换 owner 锁。容量耗尽期间未写入的记录无法补回，新实例日志健康。
- 本次仅验证数据、日志和零动作预览，始终 `disarmed`、无任务、`published=0`。真实使能、起身和站立效果由用户操作验收。

PICO H1 的计时中断删除已覆盖共享顺序任务，但当前新模型 H1 的实时机器人参考反馈尚缺，执行配置未装配；本次接通的是 Motion 的实际世界反馈，不能将 Motion 就绪作为 H1 遥操已可用的证据。

正式证据：`deploy-odometry-serial-retry.log`、`onboard-final-attestation.json`、`onboard-final-readiness.json`、`live-model-feedback.json`、`onboard-model-check.json`、`timing-source-audit.json`。
