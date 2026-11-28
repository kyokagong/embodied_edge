# Q1 已验证基线与迭代继承

核对时间：2026-11-14，北京时间。Git基线为`a891b863ba2284fe5eb2a4b3c68992292cf42588`（2026-11-10的`update q1`）。本次仅读取历史，没有提交Git。

## 可复核事实

| 已验证事实 | 依据及范围 |
| --- | --- |
| 旧版从失能状态通过真实页面站姿准备、播放舞蹈30秒、取消返回成功 | `artifacts/q1/reports/real-ui-dance2-from-release.json`：真实Chrome/机器人，success=true，播放30.001秒，页面错误为空 |
| ONNX输入、原始动作历史、HAL目标可对应 | `real-dance2-from-release-flight-audit.json`：1506输入/1506对应推理/1506 HAL帧，约50.001Hz，返回约5.014秒，返回目标误差约4.71e-8rad，未记录HAL故障 |
| 历史参数与本台活动HAL参数对应 | `artifacts/q1/training-alignment/2026-11-07/export_verification.json`、`provenance.json`：22轴、actor/RT配置及ACTIVE增益核对通过 |
| 旧配置文件有固定身份 | 原样`deployed_hardware.json` SHA256为`e33d406028847c3006779a26daf07c01ed70d3c70f957665526b116c07084057` |
| 本台MotorModule配置与历史一致 | 本轮再次只读核对有效文件SHA256为`efe74447768e6920ec01bd51d13c254cc6d77d3c620e675aede7482296f9d3d4` |

旧动作报告使用的是旧模型，不能声称6000的动作效果已验收。历史位置/增益/软件限矩是本台部署事实，不是厂商额定参数或完整动力学辨识。

## 必须继承的执行行为

1. SDK使用HAL的URDF关节坐标，方向1、编码零偏0。不得再次叠加MotorModule方向/offset。
2. 起身准备从当前实测姿态开始，保留逐轴准备速度0.08rad/s及渐变。不能要求本体先与中立相差不超过0.20rad，才能点击站起来。
3. 原`lowlevel/ros.rs`使用软跟踪、PD力矩裁剪、速度相关力矩调节和机械目标限位。soft_limits=true时，不能把这些软变换改成倾角/误差一超出就拒绝整个接入。
4. 模型previous action使用先前发出的模型raw action，位于机械/速度/力矩处理之前；SDK实际目标单独记录。不得用裁剪后的SDK角度反算并覆盖模型历史。
5. 原始模型输出、请求目标、SDK实际目标、增益和反馈必须分开记录；SDK发布收据不能当作机械动作完成。
6. 页面、推理、SDK进程分离不应退化控制能力；不能以路径重构为由新增未说明的0.20rad、10秒或单任务限制。

当前代码将这组行为迁入v3 SDK owner；原始实现仍可用`git show a891b86:q1/rust/src/lowlevel/ros.rs`及`git show a891b86:q1/rust/src/bin/q1-stand.rs`复核。

## 本次明确改变的范围

用户确认吊机支撑，并明确批准恢复上述逐轴16–36Nm限矩、32/36rad/s速度调节阈值、软倾角纠偏和真实写入；取消仅中立、0.20rad及10秒限制。机械目标限位、无效/过期数据拒绝、停止和失联处理保留。服务启动不自动发动作。

这不是已验证硬件watchdog、采样时间或IMU安装方向；三者继续标为未验证。6000吊装站姿准备的软件回归通过，不据此宣称自主平衡站立或舞蹈效果通过。
