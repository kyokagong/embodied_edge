# Q1 SDK 与底层控制契约

## SDK与话题

本体SDK资料位于`vendor/primebot_sdk/`，Rust ROS交叉构建适配位于`vendor/r2r_common_cross/`。当前运行时为Rust，通过r2r/ROS2直接接HAL；Python仅用于构建/部署和本地会话管理。

| 话题 | 实测消息/用途 |
| --- | --- |
| `/aima/hal/joint/state` | aimdk_msgs JointStateArray，22个具名关节 |
| `/aima/hal/imu/state` | sensor_msgs Imu，frame=`q1_imu_state` |
| `/aima/hal/joint/command` | aimdk_msgs JointCommandArray，由唯一SDK owner发布 |

HAL已经是URDF坐标。MotorModule的电机方向和offset由驱动完成；应用方向全1、零偏全0。原生22轴顺序与HAL槽位不同，写入固定映射为`[14,15,16,17,18,19,20,21,13,0,1,2,3,4,5,12,6,7,8,9,10,11]`，源码为`robot-runtime/.../execution_v3.rs::HAL_ORDER`。

## 已验证的消息语义

本轮实测joint/IMU header时间递进；joint meas_stamp为0、原始sequence为0；IMU covariance全0，表示不确定性未知。禁止把它们补写成已验证采样时间/协方差。当前同机SDK发布时钟兼容路径以真实递进header保鲜，offset=0，仍保留sample_time_verified=false。原始回调/缓存时间与源时间分开记录。

IMU→pelvis、IMU-world→project-world沿用旧单位旋转假设，未经安装辨识。本体处于advanced模式，MC被process manager排除；不能将停用MC配置里的200ms超时当作HAL独立watchdog证明。

## 吊装SDK配置

配置绑定历史profile摘要与当前MotorModule摘要，作用域`hoisted_sdk`。`runtime_read_only=false`来自实际可写SDK服务，不能在前端硬改。

| 参数 | 当前继承值/语义 |
| --- | --- |
| Kp/Kd | 历史逐轴配置：髋/膝30/1.5，踝20/2，腰roll80/3.5、yaw30/1.5，肩肘20/0.8 |
| 软件力矩 | 逐轴16–36Nm，以`stand_trial.effort_limit`数组为准 |
| 策略/实测速度调节阈值 | 32/36rad/s；是软件调节参数，不是机械速度保证 |
| 站姿准备 | 逐轴≤0.08rad/s，至少20秒平滑过渡；距离较大时增加轨迹时间 |
| 跟踪/步长 | 继承0.5rad软纠偏、0.72rad单步参数；倾斜时缩小纠偏；PD力矩裁剪后反算SDK目标 |
| 温度 | 旧吊装配置继承 SDK 原始阈值 65。正常板载服务使用下方配置，默认 80 |
| 数据 | 源保鲜100ms、joint/IMU偏差40ms；目标120ms；操作者心跳独立400ms |

机械目标保持历史位置范围。反馈允许0.02rad边缘容差，实际命令仍裁剪到机械目标范围；本轮右踝读数较目标下界低约0.0036rad，不能因此把整个后端判成不能连接。

独立SDK owner同时检查本机占用锁、命令topic发布者和MC/其它旧writer排除。保持唯一写入者；禁止并行启动旧q1-rt或厂商MC接管同一HAL。

## 正常服务温度保护

首次启动新版正常服务时，Q1 会创建 root 专用配置 `/opt/embodied_edge/admin/operational-protection.json`。

```json
{"max_temperature_raw": 80}
```

在 Q1 用 `sudoedit /opt/embodied_edge/admin/operational-protection.json` 修改这一项。在机器人已停止并由可靠支撑承重时，从控制台执行「一键恢复」重新读取配置。发布及恢复会保留已有文件，编辑文件不会热更新当前会话。

允许大于 0 且不超过 80 的数值。SDK 使用各关节线圈和电机两个原始读数的较大值，超过配置值就触发保护。阈值也写入运行时诊断的 `temperature_limit_raw`。HAL 消息未声明这两个字段的单位，页面按原始读数展示。

## 停止与日志

松手、失焦、失联、过期或保护Stop撤销目标，执行有界阻尼退出；新鲜数据、非有限值与退出期限仍检查。停止依据标为`sdk_publication_compatibility`，不能声称已验证测量停止或设备ACK。首次未发命令的取消标为`no_publication`。

日志分别保留原始22轴/IMU、模型输入和raw输出、请求目标、经过SDK软变换的实际目标、Kp/Kd、收据、退出与故障。路径和操作见[控制台操作](operations.md)。

## 板载部署位置

按SDK用户可操作目录规范，服务位于`/opt/embodied_edge`，实际模型/配置位于`/home/user/embodied_edge`，日志位于`/robot/persist/log/embodied_edge`。使用项目普通进程管理，不接入systemd或厂商开机管理；SDK唯一owner锁保留既有inode以兼容旧工具。目录、启动与备份流程见[部署文档](../deployment/build-and-deploy.md)。

执行绑定使用运行时原子分配的control_epoch，不使用策略进程计时作为代际。启动校验、任务准备、开始前重新准备、停止恢复均须采用返回的绑定，详见[执行代际与共享设备](../architecture/execution-epochs.md)。
