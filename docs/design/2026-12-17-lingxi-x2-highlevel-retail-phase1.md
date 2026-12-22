# 灵犀 X2 商超导购第一阶段设计：高级控制、全传感接入与控制台集成

> **状态**：设计稿；未实施（本文档中的 HTTP/IPC schema、配置项与界面布局仅在实施并完成对应验收后成为现行契约）
> **目标本体**：灵犀 X2 Ultra（旗舰版，实机观测样本 `X220026C3Z0041`，固件 `v1.1.4`，开发计算单元 Jetson Orin NX 16GB）
> **涉及模块**：`crates/robot-runtime`（核心 SDK 适配）、`crates/policy-runner`（**直通模式 `x2-passthrough`，不加载 ONNX 模型**）、`crates/edge-core`、`crates/control-core`、`console-web`、`config/`、`vendor/`
> **关联设计**：[Agent System 2 层架构设计](2026-12-15-system2-agent-architecture.html) · [实际服务职责与接口](../architecture/services.md) · [控制台遥测规范](../console/telemetry.md)

---

## 1. 背景与第一阶段范围

面向商超导购挑战，第一阶段目标不是直接训练或部署底层全身 RL 策略，而是基于灵犀 X2 官方 **AimDK 高级接口（`Business` 正常运行模式，保留智元原生平衡运控）**，并**完整保留 `embodied_edge` 既有的三进程控制链路（`control-core` → `policy-runner` → `robot-runtime`）**，快速建立稳定、可控、可视化且可平滑演进到 Phase 2 模型推理的本体底座：

### 1.1 本阶段包含范围

| 类别 | 能力项 | 本阶段目标 |
| --- | --- | --- |
| **三进程直通链路** | `control-core` → `policy-runner`（直通模式）→ `robot-runtime`（`x2-sdk-server`） | `policy-runner` 本阶段**不加载、不运行 ONNX 任务模型**，以 **`x2-passthrough` 直通模式**接入统一策略 RPC，负责命令代际校验、序列调度、统一审计日志与高优透传至 `robot-runtime` |
| **平地移动控制** | 前进、后退、左移、右移、左转、右转 | 经 `policy-runner` 直通下发至 `x2-sdk-server`，通过 AimDK 走跑速度接口（`/aima/mc/locomotion/velocity`）实现受限速与死人开关（dead-man switch）保护的平面移动 |
| **上身操作** | 双臂 14 自由度控制（可选头部 2 自由度） | 通过 AimDK 上肢控制接口（`/mc/upper_body_command` + `UPPERBODY_REMOTE_SPLIT`）实现平滑关节控制、安全预设姿态与轨迹序列下发 |
| **夹爪操作** | 左右手 OmniPicker 夹爪开合控制 | 通过 `/mc/upper_body_command`（`hand_sub_mode = 1`）统一控制双侧夹爪，无需停止厂商运控模块 |
| **全量视觉与本体输入** | RGB（5 路）、Depth（1 路）、3D LiDAR（1 路）、本体反馈（31 身体关节 + 2 夹爪 + 双 IMU + MC/系统/PMU/告警状态） | 在 `robot-runtime` 侧统一接入、独立判鲜、分层缓存；本体遥测经 `policy-runner` 聚合到 `control-core`，大带宽视觉/LiDAR 帧经只读媒体通道直供预览与后续模型层 |
| **控制台集成** | 实时多传感画面 + 移动/上身/夹爪操控 + 遥测故障表 | 复用统一 `console-web` 前端，明确区分「策略服务直通在线（无模型）」「请求目标 / 实际发布 / 实机反馈」与只读/可写权限 |
| **一键安全停止** | 停止当前所有动作任务并恢复站立姿态 | 控制台常驻高优先级「停止并恢复站立」按钮，贯穿 `control-core` → `policy-runner` → `x2-sdk-server`，立即中止直通任务/序列、停步、停上肢、切回 `STAND_DEFAULT` 并校验站稳回执 |

### 1.2 本阶段明确不做（避免范围蔓延）

- **不切入 `Develop_MC` 底层写 EtherCAT 关节**（留待后续全身自研策略阶段）。
- **`policy-runner` 本阶段不加载 ONNX Runtime、不执行模型推理**（直通模式明确声明 `model_loaded: false`，不伪装成已加载模型；Phase 2 在同一进程内切换/新增模型适配即可）。
- **不包含语音播报/ASR/表情交互引擎、自主 SLAM 建图与多点导航编排**（但停止链路需兼容取消运行中的导航/预设动作）。
- **不操作或部署到 RK3588（PC1，`10.0.1.40`）**；全部软件部署在 Jetson Orin NX（PC2，`10.0.1.41`）的 `/home/agi/embodied_edge/`。

---

## 2. 实机观测基线与 AimDK 高级接口事实

以下硬件与 ROS 2 接口事实基于官方 AimDK X2 文档（`x2-aimdk.agibot.com`）与 2026-12-17 在实机 `X220026C3Z0041`（PC2 Jetson Orin NX，固件 `v1.1.4`）上的只读探测结果：

### 2.1 板上环境约束（实测已确认）

- **计算单元**：Jetson Orin NX 16GB（Ubuntu 22.04.5 LTS，L4T R36.4.3，CUDA 12.6，TensorRT 10.7，NVMe 数据分区剩余约 395 GiB）。
- **ROS 2 / DDS 硬前提**：进程必须加载 `/home/agi/.aima/env/bashrc`（`ROS 2 Humble` + `FASTRTPS_DEFAULT_PROFILES_FILE=/agibot/data/home/agi/.aima/env/ros_dds_configuration.xml`），使 FastDDS 白名单绑定在 `10.0.1.41`（`develop0`）与 `SHM`。
- **容器兼容要求**：固件 `v1.1.4` 支持宿主机与容器运行；官方规定自 `v1.2.0` 起二开程序须在容器（本机已预装 `podman` / `docker`）内运行并挂载 `/opt/ros` 与 `ros_dds_configuration.xml`。
- **当前末端类型（实测已确认）**：`/aima/mc/common/state` 与 `/aima/hal/joint/hand/state` 均报告 `left_hand_status = 2`、`right_hand_status = 2`、`left_hand_type = 2`（**OmniPicker 夹爪**，关节名 `left_claw_joint` / `right_claw_joint`）。
- **当前系统模式（实测已确认）**：`/aima/sm/system_state` 为 `Business`；`/aima/mc/common/state` 默认处于 `STAND_DEFAULT`（`status=100 RUNNING`，`fsm_state=4 STABLE`，`body_status=1 STAND`，`speed_mode=1 LOW`）。

### 2.2 AimDK 写接口（高级控制）

| 功能 | ROS 2 Topic / Service | 消息类型 | QoS / 频率 | 关键约束与注意事项 |
| --- | --- | --- | --- | --- |
| **注册/使能输入源** | `/aimdk_5Fmsgs/srv/SetMcInputSource` | `SetMcInputSource` | Service（支持重连重试） | 走跑控制前必须先 `ADD(1001)`（已存在则 `ENABLE(2001)`）自定义源名；**严禁**操作或冒用内置源（`linkswarm/rc/app_proxy/vr/interaction/pnc`） |
| **查询当前输入源** | `/aimdk_5Fmsgs/srv/GetCurrentInputSource` | `GetCurrentInputSource` | Service | 用于诊断控制权是否被遥控器 `rc` 或手机 APP `app_proxy` 抢占 |
| **运动模式切换** | `/aimdk_5Fmsgs/srv/SetMcAction` | `SetMcAction` | Service | `command.action_desc` 取值：`STAND_DEFAULT`、`LOCOMOTION_DEFAULT`、`UPPERBODY_REMOTE_SPLIT`、`HEAD_ONLY`、`DAMPING_DEFAULT` 等；`response.status.value == 1` 且 `header.code == 0` 为成功 |
| **平地移动控制** | `/aima/mc/locomotion/velocity` | `McLocomotionVelocity` | `BEST_EFFORT + VOLATILE`，推荐 **50 Hz** | 字段：`source`、`forward_velocity`（前正 m/s）、`lateral_velocity`（左正 m/s）、`angular_velocity`（左转/逆时针正 rad/s）。MC 侧 200 ms 无新指令自动归零，2000 ms 自动切回 `STAND_DEFAULT`。实测低速档 bounds：前 `[-1.0, 0.8]`、侧 `[-1.0, 1.0]`、转 `[-1.0, 1.0]` |
| **上肢 + 夹爪控制** | `/mc/upper_body_command` | `UpperBodyCommandArray` | `BEST_EFFORT + VOLATILE`，推荐 **50 Hz** | 需切至 `UPPERBODY_REMOTE_SPLIT`。`header.stamp` 与接收时间差超过 **200 ms** 会被丢弃；`arm_pos[14]`（左 7 + 右 7，rad）；`hand_sub_mode = 1`（夹爪开合），`hand_pos[2] = [left_open, right_open]`（`0.0~1.0`）。在 `UPPERBODY_REMOTE_SPLIT` 下 `head_pos[2]` 无效（头部控制需 `HEAD_ONLY`） |

### 2.3 AimDK 读接口（全量视觉、LiDAR 与本体反馈，实机已验证在线）

| 分类 | ROS 2 Topic | 消息类型 | 实测规格 / 频率 | QoS（订阅推荐） |
| --- | --- | --- | --- | --- |
| **前视 RGB-D 彩色** | `/aima/hal/sensor/rgbd_head_front/rgb_image/compressed`（及原图 `/rgb_image`） | `sensor_msgs/CompressedImage` | JPEG ~135 KB，`frame_id=rgbd_head_front` | `BEST_EFFORT + VOLATILE` |
| **前视 RGB-D 深度** | `/aima/hal/sensor/rgbd_head_front/depth_image`（及 `depth_camera_info`） | `sensor_msgs/Image` | **1280×720**，`16UC1`（mm），`frame_id=rgbd_depth_head_front` | `BEST_EFFORT + VOLATILE` |
| **头部前视居中 RGB** | `/aima/hal/sensor/rgb_head_front_center/rgb_image/compressed` | `sensor_msgs/CompressedImage` | JPEG ~391 KB，`frame_id=rgb_head_front_center` | `BEST_EFFORT + VOLATILE` |
| **头部后视 RGB** | `/aima/hal/sensor/rgb_head_rear/rgb_image/compressed` | `sensor_msgs/CompressedImage` | JPEG ~344 KB，`frame_id=rgb_head_rear` | `BEST_EFFORT + VOLATILE` |
| **头部前视双目左/右** | `/aima/hal/sensor/stereo_head_front_{left,right}/rgb_image/compressed` | `sensor_msgs/CompressedImage` | JPEG ~328 KB / ~509 KB | `BEST_EFFORT + VOLATILE` |
| **胸部 3D LiDAR** | `/aima/hal/sensor/lidar_chest_front/lidar_pointcloud` 与 `lidar_pointcloud_down_sampling` | `sensor_msgs/PointCloud2` | **25640 点**，`step=32`，字段 `[x, y, z, intensity, ring, timestamp]`，`frame_id=lidar_chest_front` | `BEST_EFFORT + VOLATILE` |
| **身体关节反馈（31 轴）** | `/aima/hal/joint/{arm,leg,waist,head}/state` | `aimdk_msgs/JointStateArray` | arm(14)/leg(12)/waist(3) **500 Hz**，head(2) **333 Hz** | `BEST_EFFORT + TRANSIENT_LOCAL` |
| **末端夹爪反馈（2 轴）** | `/aima/hal/joint/hand/state` | `aimdk_msgs/HandStateArray` | 左右手类型、位置、速度、力矩、状态、故障码 | `BEST_EFFORT + TRANSIENT_LOCAL` |
| **本体双 IMU** | `/aima/hal/imu/torso/state`、`/aima/hal/imu/chest/state` | `sensor_msgs/Imu` | **500 Hz**（`frame_id` 均为 `base_link`，靠话题名区分） | `BEST_EFFORT + TRANSIENT_LOCAL` |
| **运控综合状态** | `/aima/mc/common/state` | `aimdk_msgs/McCommonState` | **10 Hz**（输入源、当前模式、手型、FSM、姿态、速度档与 bounds） | `BEST_EFFORT + TRANSIENT_LOCAL` |
| **系统与健康状态** | `/aima/sm/system_state`、`/aima/hal/pmu/state`、`/aima/hds/alert_code_list` | `SmSystemState` / `PmuState` / `AlertCodeArray` | 系统模式（1 Hz）、电池电压/电量/温度、告警诊断码 | `BEST_EFFORT + TRANSIENT_LOCAL` |

---

## 3. 总体架构与模块边界（三进程直通模式）

本阶段与 Q1 / Bumi 保持**完全一致的三进程拓扑**（`x2-sdk-server` → `policy-runner` → `control-core`）：

- **所有控制命令**严格走 `console-web` → `control-core` → **`policy-runner`（直通模式）** → `robot-runtime`（`x2-sdk-server`），`control-core` 不绕过 `policy-runner` 直接操作控制通道，也不接触 ROS 2 / HAL / ONNX。
- **全量视觉与点云实时流**（5 路 RGB、1 路 Depth 伪彩、1 路 LiDAR BEV）走独立的本机只读媒体通道（`x2-sdk-server` 持续实时推送，`control-core` 零阻塞反代给浏览器同屏展示），避免大带宽流阻塞 `policy_rpc` 控制通道；Phase 2 接入视觉/VLA 模型时，`policy-runner` 可直接消费同一原始帧缓存。

### 3.1 各 Crate 职责与变更边界

1. **`vendor/aimdk_x2/`（新增，接口冻结）**
   - 固定保存固件 `v1.1.4` 对应的 `aimdk_msgs` 精简 `.msg`/`.srv` 定义与来源/版本清单（类比 `vendor/primebot_sdk/`），避免受板上 `/home/agi/aimdk` 固件覆盖影响。
2. **`crates/edge-core/`（共享契约扩展）**
   - 新增 X2 高级控制与遥测公共 DTO（如 `crates/edge-core/src/x2.rs`），并扩展 `PolicyCommand`（或专用 X2 指令变体）以承载平地速度、上肢/夹爪目标、轨迹序列、高级模式切换与 `StopAndStand`；
   - 定义 `X2TelemetrySnapshot` 与 `X2Capabilities`（明确区分 `policy_mode: "passthrough"`、`model_loaded: false`、`runtime_read_only`、`hand_type`、`speed_bounds`）。
   - 不破坏 Q1 与 Bumi 现有 `controller.rs` 和 `execution_wire.rs`。
3. **`crates/robot-runtime/`（本阶段核心开发模块）**
   - 新增 `src/adapters/x2/` 与二进制入口 `src/bin/x2-sdk-server.rs`（类比 `q1-sdk-server`、`bumi-sdk-server`）。
   - 负责唯一 owner 锁、只读/可写配置门禁、原子 `execution_epoch` 分配、AimDK ROS 2 订阅/发布/服务调用、50 Hz 控制循环、安全保护与视觉/点云预览缓存服务。
   - **关于 ROS 2 绑定选型**：
     - 优先使用 `r2r`（与 `q1-sdk-server` 保持一致的纯 Rust ROS 2 架构，直接绑定 `vendor/aimdk_x2` 生成的 `aimdk_msgs`）；
     - 若交叉编译 `aimdk_msgs` 存在复杂嵌套依赖导致排期风险，允许在 `adapters/x2/` 内部先用受控子进程（参考 `adapters/q1/camera_process.py` 与 `adapters/bumi/feedback_bridge.py`）承载纯视觉/深度/点云帧解码与预览渲染，而高频控制循环、权限锁、安全校验与状态机仍严格留在 Rust `x2-sdk-server` 内。
4. **`crates/policy-runner/`（新增 `x2-passthrough` 直通适配层）**
   - 在统一 `policy-runner` 进程内新增 `src/adapters/x2_passthrough/`（**不新建独立进程、不加载 ONNX Runtime**）。
   - 承接 `control-core` 经 `policy_rpc` 发来的所有控制命令，完成参数合法性预检、任务生命周期与轨迹序列播放调度、代际/执行纪元绑定与命令审计日志记录，再经本机认证通道转发给 `x2-sdk-server`；并将 `x2-sdk-server` 回传的本体遥测与策略侧状态合并后提供给 `control-core`。
   - **Phase 2 无痛演进**：后续接入商超导购模型（如 `post-bemimic` 或 VLA）时，仅在 `policy-runner` 内增加模型适配并在配置中切换，**`control-core` 与 `x2-sdk-server` 的进程拓扑与主契约保持不变**。
5. **`crates/control-core/`（复用 `RemotePolicyBackend` + 媒体只读反代）**
   - 复用既有的 `ControlService`、`RemotePolicyBackend`（`policy_rpc` Unix Socket）、操作会话、请求幂等 `request_id` 与递增 `generation`，**所有操控命令一律发给 `policy-runner`**；
   - 新增只读媒体代理路由（类比 `rpent_api.rs` 对 `camera_process.py` 的反代方式），仅从 `x2-sdk-server` 本机只读媒体端口拉取视觉 JPEG 与 LiDAR BEV 帧供 `console-web` 展示；
   - 路由命名对齐 [Agent System 2 架构设计](2026-12-15-system2-agent-architecture.html) 第 7 节，便于后续 System 2 直接接入。
6. **`console-web/`（统一前端扩展 X2 工作台）**
   - 根据 `GET /v1/capabilities`（`robot_family == "x2"`）渲染 X2 高阶操控台与全传感预览区，继承固定布局、独立数据过期与明确错误展示约束。

---

## 4. `policy-runner` 直通模式（`x2-passthrough`）设计

直通模式不是“把 `policy-runner` 当成透明转发管道跳过安全检查”，而是让它在**无模型阶段**依然履行统一策略层的编排、状态机、日志与边界职责：

### 4.1 明确职责划分（做什么 / 不做什么）

| 维度 | `policy-runner`（`x2-passthrough`）负责 | 明确交由 `x2-sdk-server`（`robot-runtime`）负责 |
| --- | --- | --- |
| **命令路由与校验** | 接收 `control-core` 的 `policy_rpc` 命令，校验 `generation`、字段格式、序列帧单调性与模式匹配 | 最终硬件门禁（只读锁、`Business` 模式校验、防双写锁、实机 `speed_bounds` 与 URDF 关节硬限位裁剪） |
| **任务与序列编排** | 管理当前活动任务 `task_id`（如 `locomotion_jog` / `upper_body_target` / `manipulation_sequence`），按帧率向 runtime 逐帧下发序列，支持任务取消 | 50 Hz 持续发布 ROS 2 Topic、首帧无跳变保持、每帧 `header.stamp` 刷新、单步速度斜坡限幅 |
| **停止与抢占** | 收到 `StopAndStand` 时**立即**终止在途序列/任务队列、递增任务代际、记录停止日志，并高优先级下发 `StopAndStand` 给 `x2-sdk-server` | 立即零速制动、停发上肢指令、调用 `SetMcAction(STAND_DEFAULT)` 并校验实机回归 `STAND_DEFAULT + STABLE`；同时即使 `policy-runner` 异常失联，也由自身 300 ms 死人开关与断链 watchdog 独立停步 |
| **状态与遥测聚合** | 如实上报 `policy_mode: "passthrough"`、`model_loaded: false`、`loaded_policy: null`、`phase`、`active_task`，合并 runtime 本体遥测与 `blockers` | 采集 31+2 关节、双 IMU、`McCommonState`、`SmSystemState`、`PmuState`、`Hds` 告警及 7 路视觉/雷达健康状态 |
| **日志区分** | 记录操作指令受理、直通任务生命周期、转发前请求目标与停止事件（**严禁**将无推理的直通记录伪装成模型推理日志） | 记录实际下发到 ROS 2 的最终目标、服务调用返回码（如 `SetMcAction` code）、硬件反馈与故障 |

### 4.2 端到端命令与停止流转时序

```mermaid
sequenceDiagram
  autonumber
  participant Web as console-web
  participant CC as control-core
  participant PR as policy-runner (x2-passthrough)
  participant RR as x2-sdk-server (robot-runtime)
  participant X2 as AimDK (PC1 MC)

  Note over Web,X2: 正常操控示例（平地移动 / 上肢夹爪）
  Web->>CC: POST /v1/skills/locomotion (request_id, vx, vy, wz, ttl_ms)
  CC->>PR: policy_rpc: X2Locomotion (generation, cmd)
  PR->>PR: 校验 generation & 绑定 execution_epoch，写任务日志
  PR->>RR: auth IPC: X2Locomotion (epoch, cmd)
  RR->>RR: 校验 writable / Business / bounds / 更新 300ms 死人开关
  RR->>X2: 50Hz /aima/mc/locomotion/velocity
  RR-->>PR: receipt + 最新本体快照
  PR-->>CC: BackendReceipt (generation, phase, task)
  CC-->>Web: HTTP 202 Accepted

  Note over Web,X2: 高优先级「停止并恢复站立」（Esc / 红色大按钮）
  Web->>CC: POST /v1/stop
  CC->>CC: 立即递增 generation，取消会话续期
  CC->>PR: policy_rpc: X2StopAndStand (new_generation, urgent)
  PR->>PR: 立即中止在途序列/直通任务，记录停止事件
  PR->>RR: auth IPC: StopAndStand (urgent)
  RR->>RR: 递增 execution_epoch，清零速度，停上肢循环
  RR->>X2: 连发零速 (200ms) + SetMcAction(STAND_DEFAULT)
  X2-->>RR: /aima/mc/common/state (STAND_DEFAULT / RUNNING / STABLE)
  RR-->>PR: telemetry: stop_state = stood_stable
  PR-->>CC: snapshot: phase = idle_stand, stop_state = stood_stable
  CC-->>Web: 遥测确认已恢复稳定站立
```

### 4.3 断链兜底（Fail-Closed 隔离）
- 若 `control-core` 与 `policy-runner` 断开，或 `policy-runner` 与 `x2-sdk-server` 断开：
  - `x2-sdk-server` 监测到控制 IPC 断链或移动续期超时（300 ms），**独立触发**速度归零并停止上肢目标推进（保持当前安全姿态）；
  - `control-core` 顶部状态栏分别标红 `Policy 服务断开` 或 `Runtime 服务断开`，绝不掩盖根因。

---

## 5. `robot-runtime`（`x2-sdk-server`）核心设计

### 5.1 权限门禁与唯一 Writer 锁

- **进程互斥锁**：启动时打开私有锁文件（`flock`），不删除或替换既有 inode，防止启动多个 `x2-sdk-server` 并发写 AimDK。
- **只读 vs 可写配置**：启动配置文件显式声明 `writable: false`（只读观测验证模式）或 `writable: true`（授权控制模式）；前端布尔值与 `policy-runner` 均不能覆盖此权限。
  - `writable == false` 时：**禁止调用** `SetMcInputSource`、`SetMcAction`，禁止创建或发布 `/aima/mc/locomotion/velocity` 与 `/mc/upper_body_command`，但允许完整订阅所有视觉、LiDAR 与本体反馈。
  - `writable == true` 时：每次下发写指令前仍必须实时通过以下 **Fail-Closed 门禁**：
    1. `/aima/sm/system_state` 新鲜（age < 2000 ms）且 `cur_state == "Business"`（非 `EStop` / `OTA` / `Develop_MC`）；
    2. `/aima/mc/common/state` 新鲜（age < 500 ms），且 `body_status != FALLING(6)`；
    3. 关节反馈新鲜（age < 300 ms）；
    4. 无阻断级 HDS 致命告警。

### 5.2 输入源仲裁配置（平地移动前置）

- `x2-sdk-server` 在首次进入可写控制或启动初始化时调用 `/aimdk_5Fmsgs/srv/SetMcInputSource`：
  - `input_source.name`: **`embodied_edge.x2`**（自定义名称，严禁与内置源重名）
  - `input_source.priority`: **`55`**
    - 优先级设计依据：高于 `pnc(40)` 与 `interaction(50)`，**低于** `app_proxy(60)`、`vr(70)`、`rc(80)`、`linkswarm(90)`。这样物理遥控手柄（`rc`）和手机 APP（`app_proxy`）永远保留更高接管权，现场遇险可直接拨动遥控器接管。
  - `input_source.timeout`: **`1000` ms**
  - 调用策略：先尝试 `INPUTACTION_ADD(1001)`；若返回已存在错误码则回退 `INPUTACTION_ENABLE(2001)`；遵循官方示例采用短超时（250 ms × 最多 8 次）重试以应对跨机 ROS 2 Service 偶发丢包。
- 持续监控 `McCommonState.input_source.name`：若当前活跃输入源为 `rc` / `app_proxy` / `linkswarm`，控制状态立即标记 `preempted_by_external_source`，经 `policy-runner` 与 `control-core` 在前端明确提示「控制权当前被外部源（如遥控手柄）占用」。

### 5.3 高级控制模式状态机（解决移动与上肢切换边界）

根据 AimDK 文档，`STAND_DEFAULT`（含走跑一体化）、`UPPERBODY_REMOTE_SPLIT`（双臂+夹爪）与 `HEAD_ONLY`（头部）为不同的 MC Action 模式。`x2-sdk-server` 内部维护确定性状态机，**默认按互斥模式显式切换，绝不隐式盲发**：

```mermaid
stateDiagram-v2
  [*] --> ReadOnly: writable=false
  [*] --> IdleStand: writable=true 且确认 STAND_DEFAULT

  IdleStand --> Locomotion: 收到有效移动指令<br/>确认 input_source 已使能
  Locomotion --> IdleStand: 速度归零 / 300ms 心跳超时<br/>自动清零并待 MC 站稳

  IdleStand --> TransitionToUpper: 收到“进入上肢模式”请求<br/>(前置: 速度=0 & fsm_state=STABLE)
  TransitionToUpper --> UpperBodyActive: SetMcAction(UPPERBODY_REMOTE_SPLIT) 成功<br/>且采集首帧当前双臂+夹爪位置作为初始保持值
  TransitionToUpper --> FaultBlocked: 切换失败/超时

  UpperBodyActive --> StoppingToStand: 收到“停止并恢复站立”或切回移动模式
  Locomotion --> StoppingToStand: 收到“停止并恢复站立”
  IdleStand --> StoppingToStand: 收到“停止并恢复站立”
  FaultBlocked --> StoppingToStand: 收到“停止并恢复站立”

  StoppingToStand --> IdleStand: 零速制动完成 + SetMcAction(STAND_DEFAULT)<br/>+ 实机反馈 STAND_DEFAULT/RUNNING/STABLE
  StoppingToStand --> FaultBlocked: 超时或 SetMcAction 被拒(记录原始 code)
```

#### 模式内控制细节

1. **平地移动（`Locomotion` 状态）**：
   - 控制线程以 **50 Hz（20 ms）** 发布 `/aima/mc/locomotion/velocity`。
   - 方向与轴映射：前进 `+vx`、后退 `-vx`；左移 `+vy`、右移 `-vy`；左转 `+wz`、右转 `-wz`。
   - **双重限幅**：目标速度同时受「本阶段商超安全上限（配置项，默认：`vx ∈ [-0.4, +0.4] m/s`，`vy ∈ [-0.6, +0.6] m/s`，`wz ∈ [-0.5, +0.5] rad/s`）」和「实机 `McCommonState.speed_status` 动态 `bounds`」交集裁剪。
   - **启动死区处理**：文档提示静止迈步存在最小门限（前向约 0.1–0.2 m/s、侧向约 0.5–0.7 m/s、转向约 0.1 rad/s），控制台点动默认值需高于实机启步门限（阶段 2 实机标定后写入配置）。
   - **死人开关（Dead-man Switch）**：前端按住按钮期间每 **100 ms** 经 `control-core` → `policy-runner` 发送续期命令；`x2-sdk-server` 超过 **300 ms** 未收到新指令即自动将 `(vx, vy, wz)` 归零，随后补发约 200 ms 零速后停发，让 MC 在 2000 ms 内自然回落 `STAND_DEFAULT`。

2. **上肢 + 夹爪控制（`UpperBodyActive` 状态）**：
   - **无跳变切入（Bumpless Transfer，防甩臂）**：切换 `UPPERBODY_REMOTE_SPLIT` 成功后，**禁止**以全 `0.0` 作为初始目标；必须以切入瞬间最新 `/aima/hal/joint/arm/state`（14 关节）和 `/aima/hal/joint/hand/state`（2 夹爪）实测位置作为 `current_cmd` 初值，立即启动 **50 Hz** 发布 `/mc/upper_body_command`，每帧刷新 `header.stamp`（严格 < 200 ms）。
   - **目标平滑与限位**：所有目标均经 **URDF 软限位裁剪** + **单步最大角速度斜坡限幅**（默认手臂 ≤ `0.5 rad/s`，即每 20 ms 步进 ≤ `0.01 rad`；夹爪速率独立配置）。
   - **夹爪接口映射**：基于实机已确认的 `HandType = 2`（OmniPicker），`hand_sub_mode = 1`（`HAND_CLAW_OPEN_CLOSE`），`hand_pos = [left_open, right_open]` ∈ `[0.0, 1.0]`；若某侧手型不符或 `faultcode != 0`，明确上报 blocker。
   - **解耦更新**：只调节单侧夹爪或单关节时，其余自由度保持当前值，不意外复零。

3. **「停止并恢复站立」（`StoppingToStand` 状态，最高优先级）**：
   - 触发后在 `x2-sdk-server` 内执行确定性 6 步收敛：
     1. 立即递增 `execution_epoch`，作废任何在途旧指令；
     2. 若存在外部导航任务（`/aima/te/pnc_task_request`），发送一次 `TASK_REQUEST_STOP` 兜底取消；
     3. 若当前在走跑中，连发 10 帧（200 ms）`(0.0, 0.0, 0.0)` 快速停步；
     4. 停止 `/mc/upper_body_command` 推进循环；
     5. 调用 `/aimdk_5Fmsgs/srv/SetMcAction` 下发 **`STAND_DEFAULT`**（遇 `MovingBusy=8`、`MotionBusy=9`、`Walking=102` 按 200 ms 退避重试，总预算 5 s）；
     6. 轮询 `/aima/mc/common/state`，直至实机确认 **`action_desc == "STAND_DEFAULT" && status.value == 100 && fsm_state.current_state == 4 && body_status.value == 1`**，才置为 `stood_stable`；若超时或被安全保护拒绝（如 `SecureLevelForbid=6`），置为 `stop_failed` 并透传原始错误码。
   - **语义边界**：严格区分「停止指令已受理（HTTP 202）」与「机器人已实测恢复稳定站立（`stood_stable`）」。

---

## 6. 全量视觉（RGB / Depth / LiDAR）与本体输入流水线设计

为满足“接入所有视觉和本体”且**不因大带宽图像/点云拖慢 50 Hz 控制循环与 `policy_rpc` 信道**，`x2-sdk-server` 将输入划分为 3 条独立流水线：

### 6.1 流水线 A：高频本体遥测（经 `policy-runner` 聚合至 `control-core`）
- 订阅：31 身体关节（`/aima/hal/joint/{arm,leg,waist,head}/state`）、2 夹爪（`/aima/hal/joint/hand/state`）、双 IMU（`/aima/hal/imu/{torso,chest}/state`）、`/aima/mc/common/state`、`/aima/sm/system_state`、`/aima/hal/pmu/state`、`/aima/hds/alert_code_list`。
- 各 Topic 写入独立最新槽位并记录本机单调时间戳 `received_mono_ms`，独立判定 `receive_age_ms` 与 `stale`（关节/IMU > 300 ms，MC > 500 ms，SM/PMU > 3000 ms）；以 **20 Hz** 推送快照给 `policy-runner`，由 `policy-runner` 合并策略侧直通状态与任务信息后供 `control-core` 读取。

### 6.2 流水线 B：全量 5 路 RGB 与 1 路 Depth 实时视觉流（独立线程，并发直推）
- **5 路 RGB（全路同时实时流式传递）**：
  - 全部订阅厂商硬编码的 `CompressedImage`（JPEG，`BEST_EFFORT + VOLATILE`），内存保留最新原始 JPEG + 帧号 + 时间戳 + 实测帧率：
    1. `rgbd_front_rgb` → `/aima/hal/sensor/rgbd_head_front/rgb_image/compressed`（前视 RGB-D 彩色）
    2. `front_center_rgb` → `/aima/hal/sensor/rgb_head_front_center/rgb_image/compressed`（头部前视居中 RGB）
    3. `rear_rgb` → `/aima/hal/sensor/rgb_head_rear/rgb_image/compressed`（头部后视 RGB）
    4. `stereo_left_rgb` → `/aima/hal/sensor/stereo_head_front_left/rgb_image/compressed`（前视双目左）
    5. `stereo_right_rgb` → `/aima/hal/sensor/stereo_head_front_right/rgb_image/compressed`（前视双目右）
  - **实时传递与背压丢旧帧策略**：每路提供独立 **MJPEG 实时持续流**（`multipart/x-mixed-replace`），支持配置单路实时帧率与缩放分辨率（默认每路 5–10 FPS 并行推送，有线直连可调至 15 FPS）；采用“单槽覆盖、只推最新帧、丢弃积压旧帧”机制，保证网络抖动时低延迟不堆积，且绝不阻塞控制通道。
- **1 路 Depth（原始 16-bit 缓存 + 实时伪彩流）**：
  - 订阅 `/aima/hal/sensor/rgbd_head_front/depth_image`（1280×720 `16UC1` 毫米图）及 `depth_camera_info`。
  - 原始 `u16` 帧保留在内存最新槽位（供后续抓取/VLA/测距）；后台线程实时将 `[200 mm, 4000 mm]` 降采样（如 `424×240`）并映射为伪彩色（Turbo 色表，无效像素 `0` 标黑）编码为 MJPEG 实时持续流（默认 5–10 FPS），同时随遥测推送中心/前景最小有效深度读数（`center_m`、`min_valid_m`、`valid_ratio`）。

### 6.3 流水线 C：胸部 3D LiDAR 实时采集与 BEV 持续流（独立线程）
- 订阅 `/aima/hal/sensor/lidar_chest_front/lidar_pointcloud_down_sampling`（默认）并保留原始 `lidar_pointcloud` 配置开关（25640 点 `PointCloud2`）。
- 内存缓存最新原始点云供 Phase 2 感知/模型使用；面向控制台以 **5–10 Hz WebSocket / SSE 持续实时流**推送过滤高度（`z ∈ [-0.35 m, +1.20 m]`）并体素降采样（≤ 1500 点 `i16` 毫米数组）的紧凑 BEV 点阵 + 前/后/左/右 4 扇区最近障碍物距离（`nearest_m`），前端 Canvas 实时重绘。

---

## 7. `control-core`、`policy-runner` 与 `x2-sdk-server` 通信契约

沿用 `embodied_edge` 既有安全响应头（`Cache-Control: no-store`、`X-Content-Type-Options: nosniff`、严格 CSP），与 [Agent System 2 架构设计](2026-12-15-system2-agent-architecture.html) 第 7 节保持路由兼容。

### 7.1 本机三段 IPC 边界

| 链路 | 传输方式 | 职责 |
| --- | --- | --- |
| **`control-core` ↔ `policy-runner`** | 私有 Unix Socket（`/home/agi/embodied_edge/run/x2-policy.sock`，`0600`） | 沿用 `policy_rpc` 协议：下发带 `generation` 的控制命令与 `StopAndStand`，拉取聚合后的 `BackendSnapshot` 与遥测快照 |
| **`policy-runner` ↔ `x2-sdk-server`** | 认证本机通道（`/home/agi/embodied_edge/run/x2-runtime.sock` `0600` 或 `127.0.0.1:9733` v3 通道） | 分配原子 `execution_epoch`，传输经直通层校验的高阶控制命令与 20 Hz 本体+传感健康快照 |
| **`control-core`（及 Phase 2 `policy-runner`）← `x2-sdk-server`** | 本机只读媒体流端点（`127.0.0.1:9741`，仅只读 GET/WS） | 实时转发全部 6 路视觉 MJPEG 持续流（5×RGB + Depth 伪彩）与 LiDAR BEV 实时流，与控制 RPC 彻底隔离 |

### 7.2 `control-core` 对外 HTTP API（供 `console-web` 与未来 System 2 消费）

| 方法与路由 | 职责 | 经由链路与安全边界 |
| --- | --- | --- |
| `GET /v1/capabilities` | 返回本体与能力声明 | 经 `policy-runner` 聚合返回：`robot_family: "x2"`, `robot_sn`, `policy_service: { connected: true, mode: "passthrough", model_loaded: false, loaded_policy: null }`, `runtime_read_only`, `hand_type`, `speed_bounds`, 视觉/雷达清单与 `blockers` |
| `GET /v1/x2/telemetry` | 本体、策略直通状态与传感健康快照 | 分别列出 HTTP、`policy-runner`（直通态/无模型）、`robot-runtime`、AimDK/ROS2、MC 模式、输入源、系统模式、31+2 关节（`requested / published / feedback / error_code`）、双 IMU、PMU、HDS 告警及 7 路视觉/雷达的 `fps / age_ms / stale` |
| `POST /v1/x2/mode` | 显式切换高级控制模式 | `control-core` → `policy-runner` → `x2-sdk-server`；Body: `{request_id, mode: "stand" \| "upper_body" \| "head_only"}`；只读返回 `403` |
| `POST /v1/skills/locomotion` | 平地移动速度控制（前后左右、左转右转） | `control-core` → `policy-runner` → `x2-sdk-server`；Body: `{request_id, vx_m_s, vy_m_s, wz_rad_s, ttl_ms}`（默认 `ttl_ms=300`，上限 500） |
| `POST /v1/x2/upper_body/target` | 单次/微调上肢 14 轴与双夹爪目标 | `control-core` → `policy-runner` → `x2-sdk-server`；Body: `{request_id, arm_pos?: [f64;14], left_claw?: f64, right_claw?: f64, preset?: "hold" \| "stow" \| "ready_pick", max_vel_rad_s?: f64}` |
| `POST /v1/skills/manipulation/sequence` | 上肢+夹爪时间参数化轨迹序列 | `control-core` → `policy-runner`（队列/帧调度）→ `x2-sdk-server`；Body: `{request_id, task_id, fps, frames: [...]}`；越界 `422` Fail-Closed |
| `POST /v1/stop`（别名 `POST /v1/x2/stop`） | **停止所有动作任务并恢复站立** | 最高优先级无阻塞：`control-core`（递增 `generation`）→ `policy-runner`（中止在途直通任务/序列）→ `x2-sdk-server`（零速制动 + `STAND_DEFAULT` 收敛）；返回 `202`，实际站稳由遥测 `stop_state == "stood_stable"` 确认 |
| `GET /v1/x2/vision/{stream}/stream.mjpeg` | **实时视觉持续流（全 6 路并行直推）** | `control-core` 只读流式反代 `x2-sdk-server`（`multipart/x-mixed-replace`）；`stream ∈ {rgbd_rgb, rgbd_depth_color, front_center, rear, stereo_left, stereo_right}`；支持 `?fps=&width=` 适配带宽，慢连接自动丢弃旧帧只推最新帧 |
| `GET /v1/x2/vision/{stream}/frame.jpg` | 单帧视觉快照（兼容抓图/调试） | `control-core` 只读反代 `x2-sdk-server`；附带 `X-Frame-Seq`、`X-Frame-Age-Ms` |
| `GET /v1/x2/lidar/stream`（WS / SSE） | **LiDAR 俯视 BEV 实时持续流** | `control-core` 只读流式反代 `x2-sdk-server`（5–10 Hz 实时推送 `{stamp_ms, age_ms, stale, nearest_m, points_mm}`），同步保留 `GET /v1/x2/lidar/bev` 单帧接口 |

---

## 8. 控制台（`console-web`）页面与交互设计

遵循 [控制台遥测规范](../console/telemetry.md) 的固定布局与故障透明原则，避免页面高度跳动和虚假“已就绪”提示：

```text
+---------------------------------------------------------------------------------------------------+
| [顶部固定栏] 灵犀 X2 (X220026C3Z0041) | HTTP:OK | Policy:直通模式(无模型) | Runtime:OK | ROS2:OK    |
| 系统:Business | MC:STAND_DEFAULT | 输入源:embodied_edge.x2 | 权限:只读/可写 | 电量:xx% (53.5V)     |
|                                                         [  ■ 停止所有任务并恢复站立 (Esc/Space)  ] |
+------------------------------------------------------------+--------------------------------------+
| [左/中区：全量 7 路视觉与雷达实时网格（固定宽高，同屏实时刷新）] | [右区：高阶操控区]                    |
|  +------------------+ +------------------+ +------------+  |  1. 平地移动（STAND_DEFAULT）         |
|  | 1. 前视 RGB-D 彩 | | 2. 前视居中 RGB  | | 3. 后视RGB |  |       [  ↑ 前进  ]                    |
|  | MJPEG 实时流     | | MJPEG 实时流     | | MJPEG 流   |  |  [←左移][⟲左转][⟳右转][→右移]         |
|  | 8.2 FPS · 42ms   | | 8.0 FPS · 48ms   | | 6.0 FPS    |  |       [  ↓ 后退  ]                    |
|  +------------------+ +------------------+ +------------+  |  按住点动(松开即停) · 速度档[低/自定义] |
|  +------------------+ +------------------+ +------------+  |  ------------------------------------ |
|  | 4. 前视双目左RGB | | 5. 前视双目右RGB | | 6. 深度伪彩|  |  2. 上身与夹爪（UPPERBODY 模式）       |
|  | MJPEG 实时流     | | MJPEG 实时流     | | 中心:1.42m |  |  [进入上肢控制] [安全收臂] [保持当前]  |
|  | 6.0 FPS · 55ms   | | 6.0 FPS · 55ms   | | 最近:0.85m |  |  左夹爪: [开][合] 滑块 0..100%        |
|  +------------------+ +------------------+ +------------+  |  右夹爪: [开][合] 滑块 0..100%        |
|  +------------------------------------------------------+  |  左臂7轴 / 右臂7轴 折叠微调滑块        |
|  | 7. 胸部 3D LiDAR 实时俯视 BEV (WS/SSE 实时点云 Canvas) |  |                                      |
|  | 前:1.2m  后:2.4m  左:0.9m  右:1.8m · 8.0 FPS · 40ms   |  |                                      |
|  +------------------------------------------------------+  |                                      |
+------------------------------------------------------------+--------------------------------------+
| [底部固定表格区] 本体实时遥测（31身体关节 + 2夹爪）| 双 IMU 姿态 | PMU 电源 | HDS 告警与故障原因列表  |
| 固定列：部位 | 关节名 | 请求目标 | 实际下发 | 实机反馈 | 误差 | 状态/故障码 | 数据年龄(ms)            |
+---------------------------------------------------------------------------------------------------+
```

### 8.1 控制台关键安全与体验细则
1. **全视觉同屏实时展示**：控制台同屏并行展示全部 **7 路实时画面**（5 路 RGB MJPEG 实时流 + 1 路 RGB-D 深度伪彩 MJPEG 实时流 + 1 路胸部 3D LiDAR 实时 BEV Canvas），每路固定宽高容器并独立标注 `FPS / 帧龄 / stale`；点击任意一路可弹出放大视图，关闭放大或切换焦点时不中断其他通道的实时传递。
2. **状态分列展示**：顶部栏明确分列 `HTTP`、`Policy（直通模式·无模型）`、`Runtime`、`ROS2/AimDK`、`MC 模式`、`输入源`、`系统模式`、`只读/可写权限`，不把“直通在线”伪装成“模型已加载”。
3. **常驻急停/停止恢复按钮**：固定置顶、醒目红色，无论滚动位置或当前处于何种模式均可一键点击；按钮状态如实反映 `发送停止中` → `等待恢复 STAND_DEFAULT` → `已确认稳定站立`（或显示失败原始错误码）。
4. **平地移动防误触与防卡死**：采用 `pointerdown` 启动 + 100 ms 续期 + `pointerup` / `pointercancel` / `blur` / `visibilitychange` 立即发零速；浏览器失焦或断网时由后端 300 ms 死人开关兜底归零。
5. **只读模式诚实降级**：当 `runtime_read_only == true` 时，控制按钮置灰并明确标注「当前为只读观测部署，未授权写指令」，所有视觉、LiDAR 与本体遥测正常实时展示。
6. **故障与抢占透明化**：若遥控器（`rc`）抢占、`policy-runner` 断开或出现 HDS 告警，故障栏直接列出 `source`、原始错误码与中文解释。

---

## 9. 部署目录、日志与进程管理规划（Jetson PC2）

严格遵守本机持久化挂载规则与仓库进程管理约束（不使用 `systemd`、不修改厂商服务与开机项）：

| 类别 | 板上路径（PC2 `nvme0n1p17`，395 GiB 可用） | 说明 |
| --- | --- | --- |
| **部署发布与程序** | `/home/agi/embodied_edge/releases/<version>/` | 存放 `x2-sdk-server`、`policy-runner`、`control-core` 与 `manage.py`，跨固件升级留存 |
| **激活配置入口** | `/home/agi/embodied_edge/config/x2-active.json` | 唯一权威配置（含 `writable` 开关、`policy_mode: "x2-passthrough"`、速度上限、关节软限位、传感器开关） |
| **运行态 Socket / 锁** | `/home/agi/embodied_edge/run/` | `x2-sdk.lock`、`x2-runtime.sock`、`x2-policy.sock`、PID+启动时间+程序路径记录 |
| **分级日志目录** | `/home/agi/embodied_edge/logs/` | 分别留存：`control-ops.jsonl`（操作与停止事件）、`passthrough-task.jsonl`（直通任务与序列日志，明确标为非推理）、`sdk-command.jsonl`（实际下发目标）、`feedback-fault.jsonl`（告警与故障）；**不写入任何密钥/token** |

- **严禁触碰目录**：`/home/agi/aimdk*`（固件升级自动覆盖）、`/opt` / `/etc`（overlay 升级重置）、`/agibot/software` 及厂商配置。
- **进程启停顺序（与 Q1/Bumi 完全一致）**：启动 **`x2-sdk-server` → `policy-runner`（`--adapter x2-passthrough`）→ `control-core`**；停止按逆序执行，停服前若处于活动控制态优先执行一次 `StopAndStand`。
- **容器就绪性**：启动脚本同时兼容当前 `v1.1.4` 宿主机普通进程与 `v1.2.0+` `podman` 容器（挂载 `/home/agi/embodied_edge`、`/opt/ros` 与 `/home/agi/.aima/env/ros_dds_configuration.xml`，使用 `--network=host --ipc=host` 保障 FastDDS SHM + `10.0.1.41` 互通）。

---

## 10. 待实机验证项与分阶段验收清单

在进入正式编码与真机联调前，以下未知项**保持待验证状态，不提前填写假设值**：

| 序号 | 待确认项 | 验证方式（先只读/低风险，后授权可写） |
| --- | --- | --- |
| 1 | **OmniPicker 夹爪开合方向**：`hand_pos` 的 `0.0` 与 `1.0` 哪端为全开、哪端为全闭 | 授权后在 `UPPERBODY_REMOTE_SPLIT` 下低幅值测试单侧夹爪并对照 `/aima/hal/joint/hand/state` 实测值 |
| 2 | **实机双臂 14 关节软限位与安全收臂姿态角** | 从 `/home/agi/aimdk/extra/mc-rl/x2_urdf` 提取 URDF 限位，并在实机自然站立时采样 `/aima/hal/joint/arm/state` 作为基准收臂姿态 |
| 3 | **平地移动四向/转向真实启动门限** | 授权后在空旷平地从 `0.15 m/s` 起步逐级测出前/后/左/右/左转/右转最小稳定迈步速度 |
| 4 | **`UPPERBODY_REMOTE_SPLIT` 与走跑的并发/切换行为** | 实测从 `UPPERBODY_REMOTE_SPLIT` 调用 `SetMcAction(STAND_DEFAULT)` 恢复站立耗时与手臂回收表现 |
| 5 | **5 路 RGB + Depth + LiDAR 并发订阅的 PC2 CPU/内存与 Wi-Fi 带宽开销** | 只读模式下运行三进程持续采样 10 分钟，观测 `tegrastats` / CPU 占比及对厂商 `perception` 进程的影响 |

### 推荐实施与验收里程碑

1. **M1 — 三进程只读观测与全传感控制台上线（零写入风险）**：
   - 完成 `vendor/aimdk_x2`、`edge-core` X2 DTO、`x2-sdk-server`（`writable: false`）、`policy-runner`（`x2-passthrough` 直通模式）、`control-core` 接入与 `console-web` 画面/遥测页；
   - 验收：三进程正常串联，浏览器稳定查看 5 路 RGB、深度伪彩、LiDAR BEV 与 31+2 关节/IMU/MC/PMU/告警数据，状态栏明确显示 `Policy:直通模式(无模型)`，写入接口全返回 `403` 且无任何 ROS 2 控制发布。
2. **M2 — 停止恢复站立 & 夹爪/上肢安全验收（授权可写，先小幅后全量）**：
   - 验收 `control-core` → `policy-runner` → `x2-sdk-server` 完整控制链：`SetMcInputSource` 注册、进入 `UPPERBODY_REMOTE_SPLIT` 无跳变保持、夹爪开合标定、双臂慢速微调，以及任意状态下点击「停止并恢复站立」均能中止直通任务并实测回归 `STAND_DEFAULT + STABLE`。
3. **M3 — 平地移动（前后左右、左转右转）与抢占/断链保护验收**：
   - 空旷场地验收 6 方向点动移动、松手即停、300 ms 死人开关归零、杀掉 `policy-runner` 后的 runtime 独立断链停步兜底、遥控手柄 `rc` 随时抢占接管，以及移动中一键「停止并恢复站立」。
4. **M4 — 商超导购 Phase 2 衔接准备**：
   - 在不改变三进程拓扑的前提下，验证 `policy-runner` 从 `x2-passthrough` 切换至导购策略模型适配的路径，确认视觉/深度/点云帧时间戳与本体状态同步精度，并打通 System 2 Agent 调用 `/v1/skills/*`。
