# 灵犀 X2 建图、自主探索、导航与独立视觉推理架构设计（`navi-core` + `visual-runner` + `yolo-runner`）

> **状态**：设计稿；未实施（本文档中的进程拓扑、IPC/HTTP schema、配置项与数据库表结构仅在实施并完成对应真机验收后成为现行契约）
> **目标本体**：灵犀 X2 Ultra（旗舰版，实机观测样本 `X220026C3Z0041` / `192.168.54.99`，固件 `v1.1.4`，开发计算单元 PC2 Jetson Orin NX 16GB）
> **核心边界变更**：
> - `policy-runner` 回归并专职服务于**本体运控/动作策略算法**，不再承载视觉模型与导航编排；
> - 新增独立导航核心服务 **`navi-core`**，统一承接建图、重定位、封闭空间自主探索、3D 语义物体融合建库与点到点/多点导航；
> - 拆出独立视觉推理服务 **`visual-runner`**（双目神经深度 `trt_stereo` + 多传感 3D 几何定位）与 **`yolo-runner`**（2D 目标检测 / 开放词表语义识别，支持离线 TRT FP16 与远程异步 VLM）；
> - 底层控制层 **`robot-runtime`（`x2-sdk-server`）100% 纯 Rust `r2r` 对接 AimDK**（已移除旧 `x2_ros_bridge.py`），作为全机唯一 AimDK writer 与硬件安全门禁；
> - 底层媒体侧以独立纯 Rust 只读服务 **`x2-media-server`**（方案 A，监听 `127.0.0.1:9741`）原地替代 `x2_media_bridge.py`，彻底消除 Python / OpenCV / NumPy / `rclpy` 运行时依赖，降低 Orin NX CPU 与散热开销。
> **关联文档**：[灵犀 X2 第一阶段设计](2026-12-17-lingxi-x2-highlevel-retail-phase1.md) · [实际服务职责与接口](../architecture/services.md) · [控制台遥测规范](../console/telemetry.md) · [官方 AimDK_X2 文档](https://x2-aimdk.agibot.com/zh-cn/latest/about_agibot_X2/sensor_fov.html)

---

## 1. 背景与架构解耦动机

在灵犀 X2 已落地的三进程底座（`control-core` → `policy-runner` → `robot-runtime`）之上，接入**建图、封闭空间自主探索、3D 语义物体识别建库与自主导航**时，若将新能力直接堆进 `policy-runner`，会引发两类严重的架构退化：

1. **视觉模型与本体运控策略语义混杂**：`policy-runner` 的核心职责是本体运控/动作策略推理（如 BlinkMorph / Mimic / RL 运控与 `x2-passthrough` 高阶动作调度）。将双目深度估计（`trt_stereo`）、开放词表目标检测（YOLO-World）等视觉模型放进 `policy-runner`，会导致运控策略状态机、实时控制周期、GPU 显存与视觉推理相互耦合。
2. **导航域与运控域生命周期不同**：导航涉及全局地图管理、SLAM 重定位、前沿探索规划、跨视角 3D 物体融合、长程任务暂停/恢复与避障恢复，属于独立的自主移动核心，不应寄生在动作策略进程内。

因此，本设计将系统拆分为职责单一、边界清晰的服务族：
- **控制汇聚与页面层**：`control-core`（+ `console-web`）—— 统一 HTTP/SSE API、操作会话、请求代际、全局急停广播与状态聚合；
- **本体运控策略域**：`policy-runner` —— 仅负责本体运控/动作策略与上肢操控序列；
- **导航与空间建库域**：**`navi-core`** —— 负责建图、重定位、封闭空间自主探索、3D 语义物体融合建库与导航编排；
- **独立视觉推理域**：**`visual-runner`**（3D 几何/双目深度/多传感反投影）+ **`yolo-runner`**（2D 目标检测/开放词表语义识别）；
- **底层本体适配与唯一写入层**：`robot-runtime`（拆分为两个完全隔离的纯 Rust 进程：**`x2-sdk-server`** 唯一 writer + 50 Hz 运控保护，与 **`x2-media-server`** 纯只读大带宽视觉/点云/地图媒体服务）；
- **编译期共享协议库（非进程）**：`crates/edge-core` —— 静态链接进上述 Rust 服务的共享 DTO、常量与 IPC 帧契约，运行时无独立进程。

---

## 2. 实机 M0 基线与传感器硬约束

以下硬件与运行态事实基于官方 AimDK_X2（v1.1.0）文档与 **2026-12-23 在实机 `192.168.54.99`（X2 Ultra，PC2 Orin NX 16GB，固件 `v1.1.4`）上的只读观测**：

### 2.1 实机已验证事实（只读勘测）

1. **系统模式与官方选装导航栈已就绪**：
   - `/aima/sm/system_state` 实测返回 `cur_state: "Business"`、`cur_status.value: 1 (IN_READY)`；
   - 5 大官方导航进程全部在 `/agibot/software/nav/` 下以 `run` 用户运行：`slam`（`/aimrt_slam_node4105`）、`map_manager`（`/aimrt_planning_planning_node4356`）、`perception`（`/aimrt_perception_node4377`）、`pnc`（`/aimrt_planning_planning_node4532` + `planner_server` / `controller_server` / `costmap` / `MPPIController` / `behavior_tree`）、`auto_integrated`（`/aimrt_auto_integrated_node5002`）；
   - `/task_master/state`（1 Hz）、`/aimdk_5Fmsgs/srv/GetStoredMapByName`、`/aimdk_5Fmsgs/srv/GetSystemState` 均在线。
   - **路线确认**：直接采用 **路线 A（`Business` 模式，纯 Rust `r2r` 对接官方选装 SLAM + 导航栈）**，**严禁**切入 `Develop_Nav` 自主开发模式（切入后会停用上述 5 个官方 app）。
2. **官方地图落盘产物与读权限**：
   - `/agibot/data/var/MapManagerModule/` 权限为 `drwxr-x--- run:run`，`id agi` 确认 `agi` 已在 `1000(run)` 组内，服务以 `agi` 身份可直接只读；
   - 已有样本 `1797853597084`（`map_name = "Tmp1"`）实测包含：**3D 点云地图 `map.pcd` / `static_map.pcd`**、2D 栅格图 `occupancy_map.png` / `occupancy_map.yaml`（`resolution: 0.05`、`origin: [-10, 10, 0]`）、`grid_map_info.txt`（`20` / `200 200` / `400 400`）、**10 Hz TUM 格式优化后轨迹 `frame_poses.txt`（`timestamp_sec tx ty tz qx qy qz qw`）**、`index.txt`（含 `start` / `end` 位姿）、`keyframes/` 与 `map.db`（`map` 表 + `current_map` 表）。
3. **核心话题实测 QoS 与建图期内部话题**：

| 话题 / 服务 | 消息类型 | 实测对端 QoS | `x2-sdk-server` (`r2r`) 推荐配置 | 用途 |
| --- | --- | --- | --- | --- |
| `/integrated_command` | `std_msgs/msg/String` | Sub: `RELIABLE + TRANSIENT_LOCAL` | Pub: `RELIABLE + TRANSIENT_LOCAL` | `start_mapping`、`stop_mapping:<name>`、`start_relocalization:<map_id>` |
| `/relocalization_pose` | `geometry_msgs/msg/Pose` | Sub: `BEST_EFFORT + VOLATILE` | Pub: `BEST_EFFORT + VOLATILE` | 重定位初始位姿（**像素坐标**，触发指令后延迟 ~1 s 发布） |
| `/slam/lidar_odom` | `nav_msgs/msg/Odometry` | Pub: `RELIABLE + TRANSIENT_LOCAL` | Sub: **`BEST_EFFORT + VOLATILE`**（防旧缓存误判成功） | 重定位后 10 Hz 全局位姿（`map -> torso_link`） |
| `/slam/mapping/odometry` | `nav_msgs/msg/Odometry` | 配置于 `slam_config.yaml`（**需 M0.5 建图态实测**） | Sub: `BEST_EFFORT + VOLATILE` | 建图期实时世界系位姿 |
| `/slam/mapping/mapping_pointcloud` | `sensor_msgs/msg/PointCloud2` | 配置于 `slam_config.yaml`（**需 M0.5 建图态实测**） | Sub: `BEST_EFFORT + VOLATILE` | 建图期 LIO 去畸变世界系下采样点云 |
| `/aima/te/pnc_task_request` | `aimdk_msgs/msg/PncTaskRequest` | Sub: `BEST_EFFORT + VOLATILE` | Pub: `BEST_EFFORT + VOLATILE` | 点到点导航 START / PAUSE / RESUME / STOP / STATUS_INQUIRY |
| `/aima/pnc/pnc_task_response` | `aimdk_msgs/msg/PncTaskResponse` | Pub: `BEST_EFFORT + TRANSIENT_LOCAL` | Sub: `BEST_EFFORT + VOLATILE` | 导航事件反馈（`RUNNING/FAILED/PAUSED/FINISHED/RECOVERY_TIMEOUT`） |
| `/task_master/state` | `aimdk_msgs/msg/TaskMasterState` | Pub: `BEST_EFFORT + TRANSIENT_LOCAL` | Sub: `BEST_EFFORT + TRANSIENT_LOCAL` | 1 Hz 任务引擎主/子状态、SLAM 状态、`loc_map_id`、`loc_map_name` |
| `/perception/grid_map` | `grid_map_msgs/msg/GridMap` | Pub: `RELIABLE + VOLATILE` | （可选只读）Sub: `BEST_EFFORT + VOLATILE` | 10 Hz 8m×8m@0.05m 高程/方差/语义局部图（`map` 系） |
| `/perception/debug/obstacle_polygon` | `visualization_msgs/msg/MarkerArray` | Pub: `RELIABLE + VOLATILE` | （可选只读）Sub: `BEST_EFFORT + VOLATILE` | 10 Hz 动态障碍物包围多边形与速度矢量（`map` 系） |
| `/aimdk_5Fmsgs/srv/GetStoredMapByName` | `GetStoredMapByName` | Service | Client（短超时快速重试） | 按 `map_name` 校验存图成功并拉取元数据、栅格与拓扑 |

4. **实测 16GB Orin NX 资源基线**：
   - 官方 5 大导航栈 + `hal_camera` + 当前 `embodied_x2`（含 45 MB `fast_foundationstereo_320x480_fp16.engine`）全在线时：`RAM 7.1 GB / 15.66 GB`（`available 7.7 GB`，Swap 1 MB）；
   - **GPU `GR3D` 仅 `0% ~ 9%`（几乎全空）**，但 **CPU 8 核负载 `40% ~ 84%`、温度 `73.9°C`**（其中 `x2_media_bridge.py` 占 ~80% 单核）。
   - **关键推论**：PC2 瓶颈不在 GPU 而在 CPU 与热预算；任何新增视觉模型**严禁**在 Orin 上拉起 PyTorch 进程，必须走 **TensorRT FP16 轻量化引擎** 或 **异步远程 VLM**。

### 2.2 传感器 FOV 对探索、建图与定位的硬约束

- **胸部 E1R 固态激光雷达（前向 `120° × 90°`，盲区 `0.1 m`）**：**不是 360° 扫描雷达**。建图与探索必须采用**起步 360° 分段慢转 + `Turn-then-Walk`（先转向对准再前行）**，禁止长距离倒退或盲目侧移；
- **头部 RGB-D（Gemini 335，`90° × 65°` 深度，偏下视场，硬件 D2C 关闭、RGB/Depth 非同步）**：仅用于低矮/近地障碍物补充，货架中高层物体必须依赖前视相机 + 双目/雷达融合；
- **前视交互 RGB（`110° × 80°`）+ 前视双目（`156° × 120°` 鱼眼 `KANNALA_BRANDT`）**：作为物体识别与神经双目深度主源（注意双目左目 `frame_id = stereo_head_front`）；
- **后视 RGB（`156° × 120°`）**：被后颈把手遮挡，且焕新版旋转 90°，仅作回看辅助；
- **个体标定基准**：多传感器坐标变换严格以只读文件 `/agibot/data/param/protected/factory_calib/factory_calibration_params.yml` + `/tf_static` + 实时头部关节角正运动学为准，严禁修改出厂标定；
- **DDS 与带宽红线**：高带宽相机原图（80–90 MB/s）与点云（~10 MB/s）仅限 PC2 本机消费；机器人站立/走跑时严禁批量启动 ROS 2 节点（≤ 2 个/秒）；严禁部署任何程序到 PC1（`10.0.1.40`）。

---

## 3. 解耦后的总体服务架构与边界

### 3.1 服务拓扑图

```mermaid
flowchart TB
  subgraph Client["交互与高层决策层"]
    Web["console-web<br/>操控台 + 2D/3D 地图与物体标注工作台"]
    Agent["agent (System 2)<br/>任务拆解 / 记忆 / 技能调用"]
  end

  subgraph Control["统一控制接入层"]
    CC["control-core<br/>HTTP/SSE API · 会话与代际 · 急停广播 · 状态聚合<br/>(不碰 ROS2 / 不加载模型 / 不直接写硬件)"]
  end

  subgraph Domain["业务编排域（完全解耦）"]
    PR["policy-runner<br/>本体运控与动作策略专职服务<br/>(x2-passthrough / RL 策略 / 上肢操控序列)"]
    NC["navi-core<br/>建图 · 重定位 · 自主探索 · 语义建库 · 导航编排"]
  end

  subgraph Vision["独立视觉推理域（零 PyTorch，按需部署）"]
    VR["visual-runner<br/>3D 几何与双目神经深度服务<br/>(FoundationStereo TRT FP16 + E1R 融合 + 3D 反投影)"]
    YR["yolo-runner<br/>2D 目标检测与开放词表语义服务<br/>(离线 TRT FP16 YOLO-Worldv2-S / 远程异步 VLM)"]
  end

  subgraph Runtime["底层硬件适配与传感采集层 (PC2，全纯 Rust)"]
    RR["x2-sdk-server (robot-runtime)<br/>纯 Rust r2r · 唯一 writer flock 锁<br/>motion_owner 仲裁 · 50Hz 保护 · AimDK 写接口"]
    MS["x2-media-server (纯 Rust 只读进程)<br/>r2r 大带宽订阅 + V4L2 兜底 + E1R 3D 点云<br/>8路视觉 / 深度 / 地图 PNG / 高程与障碍只读流"]
  end

  subgraph AimDK["智元官方 AimDK (Business 模式)"]
    MC["PC1 运控 MC<br/>/aima/mc/* · SetMcAction · SetMcInputSource"]
    NAV["PC2 官方导航栈<br/>slam · map_manager · perception · pnc · auto_integrated"]
  end

  Web <-->|HTTP / SSE| CC
  Agent <-->|HTTP| CC

  CC <-->|"x2-policy.sock (运控/上肢)"| PR
  CC <-->|"x2-navi.sock (建图/探索/导航/物体库)"| NC
  CC <--|"127.0.0.1:9741 (只读反代)"| MS
  CC -.->|"急停并行广播 / 健康探测"| RR

  PR <-->|"x2-runtime.sock (owner=PolicyRunner)"| RR
  NC <-->|"x2-runtime.sock (owner=NaviCore)"| RR
  RR -.->|"GET /health (4Hz 传感健康聚合)"| MS

  NC <-->|"x2-yolo.sock (2D 语义检测)"| YR
  NC <-->|"x2-visual.sock (3D 坐标与包围盒)"| VR
  Agent -.->|"视觉抓取 3D 定位复用"| VR
  YR <--|"只读抓帧 (127.0.0.1:9741)"| MS
  VR <--|"只读双目/深度/稠密点云 (127.0.0.1:9741)"| MS

  RR <-->|"纯 Rust r2r (ROS 2)"| MC
  RR <-->|"纯 Rust r2r (ROS 2)"| NAV
  MS <--|"纯 Rust r2r 只读订阅 + 地图只读"| NAV
```

### 3.2 各服务 / Crate 严格职责边界

| 服务 / Crate | 进程形态 | 核心职责（做什么） | 严格边界（禁止做什么） |
| --- | --- | --- | --- |
| **`crates/edge-core`** | 编译期共享库（**非进程**） | 共享 DTO（运控、导航、探索、视觉、物体库）、安全常量、坐标类型、IPC 帧编解码 | 不含网络/ROS2/模型推理运行态，不生成独立进程 |
| **`crates/control-core`** | 常驻服务进程 | 统一 HTTP/SSE API、操作会话、请求幂等与 `generation`、只读媒体/地图反代、全局急停并行广播、聚合各服务状态与故障 | 不加载任何模型、不碰 ROS 2/AimDK、不写探索/规划算法、不绕过 `policy-runner`/`navi-core` 编排长程任务 |
| **`crates/policy-runner`** | 常驻服务进程 | **专职本体运控与动作策略**：`x2-passthrough` 高阶控制、上肢轨迹序列、后续 RL/全身动作模型推理与推理日志 | **不再承载 `trt_stereo` 等视觉模型**；不碰 SLAM、建图、前沿探索、PNC 导航与物体库 |
| **`crates/navi-core`**（新增） | 常驻服务进程 | **专职导航与空间建库**：地图元数据管理、SLAM 建图/重定位流程控制、封闭空间双前沿探索（`ExploreGrid` + A* + `Turn-then-Walk`）、站点视觉采样编排、跨视角 3D 物体融合、闭环后 `frame_poses.txt` 离线重投影、语义物体库落盘、单点/多点/按物体导航调度 | **不直接操作 AimDK ROS 2 写话题**（所有运动与 SLAM/PNC 写命令必须经 `x2-runtime.sock` 走 `robot-runtime` 门禁）；不直接跑 GPU 模型推理；不修改 `/agibot/data/var/MapManagerModule/` |
| **`crates/visual-runner`**（新增） | 常驻服务进程 | **专职 3D 视觉几何与深度推理**：迁入原 `trt_stereo`（`fast_foundationstereo_320x480_fp16.engine`）、Kannala-Brandt 虚拟针孔双目校正、E1R 射线锥点云聚类与支撑面拟合、2D BBox → `base_link` 3D 质心与包围盒反投影；同时供 `navi-core` 与抓取技能复用 | 不碰控制权限、不直接发任何运动命令、不负责 2D 语义分类与导航状态机 |
| **`crates/yolo-runner`**（新增） | 常驻服务进程（可选按需） | **专职 2D 目标检测与开放词表语义识别**：封装离线 TensorRT FP16（离线重参数化词表 `YOLO-Worldv2-S`，零 PyTorch）与联网异步 VLM 两种可配置后端，输出标准 `Vec<Detection2D>`（`label`, `category`, `bbox`, `score`, `attributes`） | 不做 3D 坐标反算、不维护全局地图或物体库、不碰 ROS 2 控制与 PyTorch 大进程 |
| **`crates/robot-runtime`**（`x2-sdk-server`） | 常驻服务进程（唯一 writer） | **100% 纯 Rust `r2r` 对接 AimDK**：唯一 `flock` 锁、只读/可写配置门禁、`motion_owner` 仲裁与原子 `execution_epoch`、50 Hz 确定性保护循环、输入源优先级协调、SLAM/PNC/MC ROS 2 I/O 与审计日志；通过本机 `/health` 聚合媒体健康状态 | 不处理高带宽图像/点云解码、不碰 USB V4L2、不做全局路径规划、前沿探索、视觉推理或语义建库 |
| **`crates/robot-runtime`**（`x2-media-server`，新增二进制） | 独立常驻只读进程（方案 A，替代 `x2_media_bridge.py`） | **纯 Rust 只读大带宽传感媒体站**：`r2r` 订阅 7 路压缩 RGB / RGB-D 深度 / `CameraInfo` / E1R `PointCloud2` / 可选高程与动态障碍物；V4L2 USB 相机（D405 / Gemini 335）按需兜底直采；零拷贝点云解析（BEV / `obstacles_3d` / `dense_3d`）、16-bit 深度 PNG 与 Turbo 伪彩、单连接 SSE 复用、`llm_snapshot` 网格/准星绘制、地图 PNG 只读提供 | **绝对只读**（禁止创建任何 ROS 2 控制发布者或写服务客户端）；不参与运控状态机与权限门禁；不加载 GPU 模型 |

### 3.3 进程启停与依赖顺序（普通进程管理，无 systemd）

延续仓库 `deploy/x2/manage.py` 的普通进程管理规范（PID + 启动时间 + 可执行路径校验，不修改厂商服务或 systemd）：
- **启动顺序**（由 `deploy/x2/manage.py` 统一管理独立进程，`x2-media-server` 异常重启绝不波及 `x2-sdk-server` 的 50 Hz 运控闭环）：
  1. `x2-sdk-server`（等待 `x2-runtime.sock` 就绪）与 `x2-media-server`（独立拉起，等待 `127.0.0.1:9741/health` 就绪；**满足 DDS ≤ 2 节点/秒限制**，两个节点错峰 `≥ 0.6 s` 启动）
  2. `visual-runner`（等待 `x2-visual.sock` 就绪）与 `yolo-runner`（若启用，等待 `x2-yolo.sock` 就绪）
  3. `policy-runner`（等待 `x2-policy.sock` 就绪）
  4. `navi-core`（等待 `x2-navi.sock` 就绪，建立与 `x2-sdk-server` / `visual-runner` / `yolo-runner` 的连接）
  5. `control-core`（聚合各后端快照、反代 `x2-media-server` 并开放 `:8772`）
  6. `agent`（按需启动，经 `control-core` HTTP 调用技能）
- **停止顺序**：严格逆序停止；停服前若处于活跃移动/上肢/导航态，优先执行一次 `StopAndStand` 收敛。

---

## 4. `robot-runtime`（`x2-sdk-server`）多上游仲裁与纯 Rust `r2r` 扩展

由于 `policy-runner` 和 `navi-core` 都会调用 `x2-sdk-server`，必须在底层建立**确定性单写入仲裁机制**，避免两个上游同时发速度或模式切换导致冲突。

### 4.1 `motion_owner` 执行权仲裁与 `execution_epoch`

在 [`crates/robot-runtime/src/adapters/x2/state_machine.rs`](../../crates/robot-runtime/src/adapters/x2/state_machine.rs) 中引入 `MotionOwner` 租约状态：

```rust
pub enum MotionOwner {
    None,
    PolicyRunner, // 手动点动、上肢/夹爪、头部控制、动作策略
    NaviCore,     // 建图移动、自主探索、重定位、PNC 导航
}
```

**仲裁与互斥规则（Fail-Closed）**：
1. **单持有者原则**：任意时刻下肢运动与 MC 模式切换只能由一个 `MotionOwner` 持有；IPC 命令帧必须携带 `caller: MotionOwner` 与 `generation`。
2. **显式交接，禁止静默互踩**：
   - `NaviCore` 处于 `Navigating` / `Exploring` 时，`PolicyRunner` 发来的普通 `Locomotion` 或 `SetMode(UpperBody)` 直接返回 `409 motion_owned_by_navi_core`，必须先经 `control-core` 停止或交权；
   - `PolicyRunner` 处于 `UpperBodyActive` / `HeadOnly` / `Locomotion` 时，`NaviCore` 发来的 `StartExplore` / `NavigateToPose` 直接拒绝，必须先回归 `IdleStand`；
   - **建图期特例**：处于人工建图（`ManualMapping`）时，`NaviCore` 持有 SLAM 建图会话，允许 `PolicyRunner`（或物理遥控手柄 `rc`）低速移动；处于自主探索建图（`AutoExploring`）时，由 `NaviCore` 独占移动权。
3. **全局最高优先级 `StopAndStand`（不受 owner 限制）**：
   - 任何时刻触发 `POST /v1/stop`：`control-core` 递增全局 `generation`，**并行**向 `policy-runner`（中止在途动作序列）、`navi-core`（中止探索循环/清空多点队列）与 `x2-sdk-server` 下发紧急停止；
   - `x2-sdk-server` 立即递增 `execution_epoch`、释放 `motion_owner = None`、精准发送 `TASK_REQUEST_STOP`（见 4.2）、连发 200 ms 零速并收敛至 `STAND_DEFAULT + STABLE`；
   - 若正在建图（`Mapping` / `AutoExploring`）时急停：立即停止移动并回 `STAND_DEFAULT`，**不自动销毁已建地图缓冲**，保留会话供操作员选择保存或放弃。

### 4.2 修复 AimDK 两个关键实机交互细节

1. **MC 输入源优先级协调（`embodied_edge.x2 = 55` vs 官方 `pnc = 40`）**：
   - 在 **自主探索阶段**（`start_mapping` 激活期）：`navi-core` 通过 `x2-sdk-server` 使用 `embodied_edge.x2 (priority = 55)` 发送 `/aima/mc/locomotion/velocity`（受限速与 300 ms 死人开关保护），物理遥控 `rc (80)` 与手机 APP `app_proxy (60)` 永远保留更高接管权；
   - 在 **官方 PNC 导航阶段**（`PncTaskRequest START` 前）：`x2-sdk-server` 先确保自身速度已归零，并调用 `SetMcInputSource(DISABLE, "embodied_edge.x2")`（或在 M0.5 实测确认静默 > 1000 ms 已自动让渡），防止 `embodied_edge.x2(55)` 阻塞 `pnc(40)`；退出导航或切回手动/探索前再自动 `ENABLE`。
2. **修复 `PubPncStop` 精准携带任务上下文**：
   - `X2StateMachine` 持久化记录 `active_nav_task_id: Option<u64>` 与 `active_nav_map_id: Option<u64>`；
   - 触发暂停/恢复/停止或全局 `StopAndStand` 时，严格按官方 `5.5.3` 要求填写 `task_type = 2 (TASK_TYPE_PLANNING_NAVI_TO_POSE_2D)`、`task_id` 与 `map_id` 发布至 `/aima/te/pnc_task_request`。

### 4.3 纯 Rust `r2r` 与 `vendor/aimdk_x2/` 扩展清单

- 从机上 `/agibot/software/common/share/aimdk_msgs/` 同步并固定至 `vendor/aimdk_x2/aimdk_msgs/`（更新 `provenance.json`）：
  - `task_engine/msg/{PncTaskResponse,TaskMasterState,FixLineIntroState,PilotState}.msg`
  - `mm/srv/GetStoredMapByName.srv`、`mm/msg/{NaviPoint,QRPoint,HRPoint,Path,Region}.msg`、`common/QRCode.msg`
- 在 `scripts/x2/build-arm64.sh` 的 `IDL_PACKAGE_FILTER` 中确认包含 `nav_msgs`、`geometry_msgs`、`std_msgs`、`sensor_msgs`、`aimdk_msgs`（如需原生解析高程图则另评估 `grid_map_msgs`，否则高程图/动态障碍物可视化留在只读媒体通道）。
- `ros2_native.rs` 新增：
  - **始终只读订阅**：`/task_master/state`、`/slam/lidar_odom`、`/aima/pnc/pnc_task_response`、`/slam/mapping/odometry`（建图期按需激活回调转发）；
  - **仅 `writable == true` 创建写接口**：`/integrated_command`、`/relocalization_pose`、`/aima/te/pnc_task_request` 发布者 + `GetStoredMapByName` 异步非阻塞重试客户端。
- 独立判鲜门禁：`/task_master/state` > `3000 ms` 判 `stale`，`/slam/lidar_odom` > `1000 ms` 判 `stale`，`/slam/mapping/odometry` > `500 ms` 判 `stale`。

### 4.4 独立纯 Rust 只读媒体服务：`x2-media-server`（方案 A，替代 `x2_media_bridge.py`）

为解决实机 `x2_media_bridge.py` 单进程占用 **~80% 单核 CPU + 233 MB 内存**（加剧 Orin NX `73.9°C` 散热压力）以及保留 Python/`cv2`/`numpy`/`rclpy` 运行时依赖的问题，采用 **方案 A**：在 `crates/robot-runtime/src/bin/x2-media-server.rs` 中实现独立的纯 Rust 只读服务，**原地替换 `x2_media_bridge.py`**。

1. **为什么保持独立进程（不合入 `x2-sdk-server`）**：
   - 严格隔离故障域与实时域：8 路高清视觉流、25k 点云解包、JPEG 缩放编解码与 USB V4L2 采集（可能受 USB 拔插或驱动 I/O 阻塞）绝不能与 `x2-sdk-server` 的 50 Hz 运控循环和唯一 writer 锁共享进程或 DDS 回调线程；
   - 由 `deploy/x2/manage.py` 独立生命周期管理（不再作为 `x2-sdk-server` 子进程），`x2-media-server` 单独升级或重启不中断运控。
2. **纯 Rust 技术栈与零拷贝实现**：
   - **ROS 2 订阅**：复用 `r2r`（标准 `sensor_msgs` 已在 `IDL_PACKAGE_FILTER` 中），单槽 `Arc` 原子/锁覆写最新帧，无队列积压；
   - **HTTP / SSE / MJPEG 服务**：复用 `Cargo.lock` 既有的 `axum` + `tokio`，监听 `127.0.0.1:9741`；
   - **点云零拷贝解析**：直接按字节偏移切片读取 `PointCloud2` 的 `x/y/z/intensity`（`f32` 小端），完成高度过滤、体素降采样、4 扇区最近距统计、BEV 压缩与多帧 `dense_3d` 聚合；
   - **图像编解码与绘制**：通过 FFI 直连 Jetson 系统预装 `libturbojpeg`（ARM64 NEON 加速，比 OpenCV 更快且零 C++ 依赖）处理 JPEG 解码/缩放/重编码；16-bit 深度 PNG 使用轻量纯 Rust 编码，Turbo 伪彩使用 256 项静态 LUT；`llm_snapshot` 的 `norm1000` 网格与夹爪准星直接在 RGB 缓冲上像素绘制；
   - **USB V4L2 兜底直采（可配置开关）**：通过 `libc::ioctl(VIDIOC_*)` + `mmap` 采集 RealSense D405（按 V3/V4 Hub 端口识别）与 Orbbec Gemini 335 兜底流，独立线程隔离阻塞；若对应 ROS 话题持续健康在线则不占用 `/dev/video*`。
3. **100% 向后兼容 + 导航只读扩展端点（`127.0.0.1:9741`）**：
   - **既有接口原样兼容**（`control-core`、`agent`、`visual-runner`、`yolo-runner` 与现有抓取脚本零改动）：`/health`、`/v1/x2/media/stream`（单连接 SSE 复用）、`/v1/x2/vision/{stream}/{stream.mjpeg,frame.jpg}`、`/v1/x2/vision/rgbd_depth/{raw,info}`、`/v1/x2/vision/head_cameras/info`、`/v1/x2/vision/llm_snapshot`、`/v1/x2/lidar/{bev,stream,obstacles_3d,dense_3d}`；
   - **新增导航/地图只读端点**：`/v1/x2/maps/{map_id}/image.png`（只读供应 `/agibot/data/var/MapManagerModule/<map_id>/occupancy_map.png`）、可选按需订阅的 `/v1/x2/perception/grid_map` 与 `/v1/x2/perception/obstacles`（无客户端订阅时不开启高程图转换，零空转开销）。
4. **预期资源收益**：CPU 从实测 **~80% 单核降至 ~10%–20%**，内存从 **~233 MB 降至 ~30–60 MB**；待全端点回归验证通过后，彻底移除 `x2_media_bridge.py` 与 `X2RuntimeConfig.media_bridge` 子进程托管代码。

---

## 5. `navi-core` 详细设计（建图 / 自主探索 / 导航 / 3D 语义物体库）

新增独立 workspace crate `crates/navi-core/`（生成二进制 `navi-core`），包含 5 个核心模块：

### 5.1 统一导航与建图状态机（`NavStateMachine`）

```mermaid
stateDiagram-v2
  [*] --> NavIdle: SLAM空闲

  NavIdle --> ManualMapping: 手动建图 start_mapping
  NavIdle --> AutoExploring: 自主探索建图 start_mapping + 360°首扫
  ManualMapping --> SavingMap: stop_mapping:<name>
  AutoExploring --> ReturningToOrigin: 前沿清空 / 围栏 / 超时 / 低电量
  ReturningToOrigin --> SavingMap: 回到起点闭环站稳 + stop_mapping:<name>
  SavingMap --> PostProcessing: GetStoredMapByName 确认 map.pcd & 2D图落盘
  PostProcessing --> NavIdle: 读取 frame_poses.txt 离线重投影 + 物体库落盘完成

  NavIdle --> Relocalizing: start_relocalization:<map_id> (+1s发像素位姿)
  Localized --> Relocalizing: 切换地图 / 定位丢失重新触发
  Relocalizing --> Localized: /slam/lidar_odom 新鲜且 loc_map_id==map_id
  Relocalizing --> NavFault: 30s 超时未收敛

  Localized --> Navigating: PncTaskRequest(START)<br/>(前置: STAND/LOCO, map_id一致, 已让渡输入源)
  Navigating --> NavPaused: PAUSE -> PAUSED
  NavPaused --> Navigating: RESUME -> RUNNING
  Navigating --> Localized: FINISHED 或 STOP
  NavPaused --> Localized: STOP
  Navigating --> NavFault: FAILED / RECOVERY_TIMEOUT / main_state掉回IDLE / HDS致命 / rc抢占
  NavFault --> Localized: 故障解除且定位仍有效
  NavFault --> NavIdle: 定位失效或复位
```

### 5.2 封闭空间自主探索算法（`FrontierExplorer`，面向 E1R 120° FOV）

1. **实时探索栅格 `ExploreGrid`（`0.10 m` 分辨率）**：
   - 建图期消费 `x2-sdk-server` 转发的 `/slam/mapping/odometry` 位姿与 `/slam/mapping/mapping_pointcloud`（或 `x2-media-server` 的 E1R 点云），做 2D 射线追踪维护三态栅格 `UNKNOWN / FREE / OCCUPIED`（过滤 `z < 0.15 m` 地面与 `z > 1.80 m` 天花板）；
   - 同步维护 **`VISUAL_SEEN` 视觉覆盖掩码**：记录 `OCCUPIED` 表面是否已在 `0.8 m ~ 3.0 m`、视角偏差 `≤ 45°` 内被前向相机采过清晰静止帧。
2. **双前沿选点与探索闭环**：
   - **起步 360° 分段扫视**：`wz ≈ 0.25 rad/s` 原地慢转，每 `60°` 停顿 `0.8 s` 采集清晰视觉帧，先建立机器人四周 360° 安全边界；
   - **几何前沿**：`FREE` 与 `UNKNOWN` 连通边界簇（面积 `>= 0.25 m²`）；
   - **视觉覆盖前沿**：未观测的 `OCCUPIED` 表面沿其内法向退 `1.2 m ~ 1.8 m` 生成合法 `FREE` 观测位姿 `(x, y, yaw)`；
   - **全局 A* + `Turn-then-Walk` 局部跟踪**：
     - 障碍物按机器人安全半径 `0.45 m` 膨胀后跑 A*；
     - 跟踪路径时，`|Δyaw| > 25°` 先原地转向对准再前行，确保 120° 前向雷达与双目始终朝向行进方向，**禁止盲目侧移与长距离倒退**；
     - 速度指令经 `x2-sdk-server` 保守限幅（如 `vx ∈ [0.20, 0.35] m/s`，`wz ∈ [0.15, 0.30] rad/s`，高于双足启步门限且避免高速抖步破坏 SLAM）；
     - 前向避障安全盾：实时监测 E1R 前向最近障碍与 `/perception/grid_map` 高程异常，前方 `< 0.55 m` 突发障碍立即归零停步并重规划；同一前沿 2 次受阻或停滞 > 15 s 加入不可达黑名单。
3. **封闭空间结束判据与安全熔断**：
   - 正常结束：可达几何前沿与视觉覆盖前沿均清空；
   - 安全熔断（启动时必配参数）：电子围栏边界框（如默认 `±6 m`，防止门未关时跑出房间）、最大探索时长（默认 `10 min`）、PMU 最低电量（默认 `25%`）；
   - **收尾闭环**：自动回建图起点 `(0, 0)` 附近做一次慢速小幅转头/对齐，触发 `/agivslam/loop_detection` 消除累计漂移，站稳后触发 `stop_mapping:<map_name>`。

### 5.3 3D 语义物体识别、去重融合与离线闭环重投影（`SemanticMapper`）

1. **站点静止同步采样（`Stop-and-Look`）**：
   - 仅在停顿站点（起步每 60° + 探索中每推进 `1.5 ~ 2.0 m` 或抵达前沿点停顿 `0.8 s`）抓取无运动模糊快照：
     - `front_center` RGB（110°×80°）+ `stereo_left/right`（156°×120°）+ `rgbd_rgb/depth` + E1R 稠密点云 + 当前时间戳 `/slam/mapping/odometry` + 头部关节角 `head_yaw/head_pitch`。
2. **解耦视觉流水线（跨服务协作）**：
   - `navi-core` → **`yolo-runner`**：提交关键帧 RGB，异步获取所有 2D 检测框与语义标签（`label`, `category`, `bbox_2d`, `score`, `attributes`）；
   - `navi-core` → **`visual-runner`**：提交 `(stereo_left/right, head_q, lidar_dense_3d, bboxes_2d)`，复用成熟的 FoundationStereo TRT + E1R 射线锥点云聚类 + 支撑面 RANSAC 拟合，返回每个物体在 `base_link` 下的精确 3D 质心 `p_base`、3D 包围盒尺寸 `(dx, dy, dz)` 与深度置信度；
   - **流水线异步化**：站点抓完帧与本地 `visual-runner` 深度（~几十 ms）后机器人立即继续下一段探索，若 `yolo-runner` 走远程 VLM（1~2 s 返回），结果到达后异步关联当时缓存的深度图与时间戳位姿，不阻塞探索节拍。
3. **跨视角 3D 实例去重与融合**：
   - 空间+语义门控：同类（或语义相似度达标）且 3D 中心距离小于自适应阈值（小物体 `< 0.25 m`、家具/货架 `< 0.60 m`，或 3D IoU > 0.2）合并为同一 `object_id`；
   - 距离倒数 × 置信度加权更新 3D 质心与包围盒，累加 `obs_count`（支持按 `obs_count >= 2` 过滤单帧偶发误检），保留最正视清晰的 `best_crop.jpg`。
4. **闭环后离线全局重投影（消除建图漂移）**：
   - 探索期间每条观测均持久化保存原始锚点 `(stamp_sec, p_base, bbox_base, camera_id, crop_path)`；
   - `stop_mapping` 落盘后，`navi-core` 只读读取官方最终优化的 `/agibot/data/var/MapManagerModule/<map_id>/frame_poses.txt`（实测 10 Hz TUM 格式 `timestamp_sec tx ty tz qx qy qz qw`），对每条观测按时间戳线性/SLERP 插值出全局优化位姿 $T^{\text{opt}}_{\text{map}\leftarrow\text{base}}(t)$，执行最终坐标重投影与二次实例融合，使物体 3D 坐标与最终 `map.pcd` / `occupancy_map.png` 严丝合缝。
5. **自动生成可达导航停靠点（`approach_pose`）**：
   - 基于最终 `occupancy_map.png`（膨胀安全半径 `0.45 m`），在物体 3D 质心周围 `0.7 ~ 1.0 m` 的 `FREE` 区域自动求解无碰撞、面朝物体的 `(approach_x_m, approach_y_m, approach_yaw_rad)`，后续可直接一键传给官方 PNC 导航过去。

### 5.4 坐标系与单位换算强约束

在 `crates/edge-core` 中用独立强类型严格隔离 3 套坐标，禁止裸浮点混传：
- `MapPixelPose { u: f64, v: f64, yaw_rad: f64 }`：用于 `/relocalization_pose` 与前端 2D 地图图片点击；
- `MapWorldPose { x_m: f64, y_m: f64, z_m: f64, yaw_rad: f64 }`：用于 `PncTaskRequest.target_pose`、`/slam/lidar_odom` 与语义物体库；
- `BaseLinkPose3D`：用于 `visual-runner` 输出与离线重投影原始锚点。
- **官方换算与单位互校**：
  - `grid_map_info.txt` 第 1 行为 `pixels_per_meter`（实测 `20`），`occupancy_map.yaml` / `MapMetaData.resolution` 为 `meters_per_pixel`（实测 `0.05`），加载时强制校验 `|ppm * mpp - 1.0| < 1e-3`；
  - 像素 → 米制：`x = (u - origin_u) / ppm`，`y = -(v - origin_v) / ppm`；
  - 米制 → 像素：`u = origin_u + x * ppm`，`v = origin_v - y * ppm`。

### 5.5 语义地图与物体库持久化（不污染厂商目录）

以官方 `map_id` 为外键，独立落盘于 `/home/agi/embodied_edge/data/semantic_maps/<map_id>/`（`0700`）：

```text
/home/agi/embodied_edge/data/semantic_maps/<map_id>/
├── manifest.json          # map_id / map_name / map_version / 官方 map.pcd & occupancy_map.png 路径 / 探索统计 / 闭环重投影状态
├── objects.sqlite         # 结构化 3D 语义物体表 + 观测明细表 + 空间/类别索引
├── colored_map.ply        # (可选) RGB 着色 3D 点云（与官方 map.pcd 同坐标系）
└── crops/
    ├── <object_id>.jpg    # 最佳视角清晰裁剪图
    └── keyframes/         # 站点关键帧索引（支持离线重识别）
```

`objects.sqlite` 核心表结构概要：
- `objects`：`object_id` (PK), `map_id`, `label`, `category`, `attributes_json`, `x_m`, `y_m`, `z_m`, `size_x_m`, `size_y_m`, `size_z_m`, `yaw_rad`, `approach_x_m`, `approach_y_m`, `approach_yaw_rad`, `confidence`, `obs_count`, `reprojected` (bool), `best_crop_path`, `updated_at_ms`；
- `observations`：`obs_id` (PK), `object_id` (FK), `stamp_sec`, `camera_id`, `base_x_m`, `base_y_m`, `base_z_m`, `base_size_json`, `score`, `crop_path`。

---

## 6. 独立视觉服务设计（`visual-runner` & `yolo-runner`）与 16GB 内存预算

### 6.1 `visual-runner`（3D 几何与双目神经深度服务）

- **定位**：新建 `crates/visual-runner/`，将当前暂放在 `crates/policy-runner/src/trt_stereo.rs` 与 `crates/policy-runner/csrc/trt_stereo_shim.cpp` 中的双目 TensorRT 引擎迁出至本服务，让 `policy-runner` 彻底干净。
- **核心能力（IPC `x2-visual.sock`，可选只读本机 HTTP 供既有技能脚本过渡）**：
  1. `StereoDepthInfer`：加载 `fast_foundationstereo_320x480_fp16.engine`（45 MB FP16 TRT），完成虚拟针孔双目校正、视差/深度图计算与光度一致性门控；
  2. `ProjectObjects3D`：接收一组 2D 检测框 + 同期双目深度 + `x2-media-server` 稠密 E1R 点云 + 头部关节角与出厂标定，执行射线锥聚类、支撑面 RANSAC 拟合与双目-雷达逆方差融合，返回 `base_link` 精确 3D 坐标与包围盒；
  3. `Health`：如实上报 `engine_loaded`、`engine_path`、`last_infer_ms`、`gpu_mem_mb`。
- **复用价值**：`navi-core` 探索建库与 `skills/x2-ik-manipulation` 视觉抓取**共用同一套 `visual-runner`**，避免两套代码维护两份标定和重复占显存。

### 6.2 `yolo-runner`（2D 目标检测与开放词表语义服务）

- **定位**：新建 `crates/yolo-runner/`，纯 Rust 宿主 + 轻量 C++ TensorRT shim（**零 PyTorch 依赖**），通过 `x2-yolo.sock` 对外提供统一 `Detect2D` 接口。
- **可配置的三种识别后端（按网络与场景在配置切换，上层契约完全一致）**：
  1. **`remote_vlm_async`（联网首选）**：通过 HTTP 异步调用局域网/云端多模态 VLM（复用现有 `agent` 的 VLM 配置如 `gemini-2.5-flash`），输入压缩 RGB（~150 KB JPEG），返回开放词表 JSON（细粒度商品名、颜色、位置、2D 框）。**Orin 本地增量内存 ≈ 0 MB，无词表限制**；
  2. **`trt_yoloworld_fp16`（纯离线首选）**：在 PC 上将目标词表（100~300 类常见室内/商超物体）通过 CLIP 离线重参数化烘焙进 `YOLO-Worldv2-S`，导出无文本编码器的纯检测 TensorRT FP16 `.engine`（~25–35 MB），在 Orin NX GPU 上 `< 10 ms/帧`。支持配置 `idle_unload_secs`（探索结束后空闲自动释放 GPU 引擎）；
  3. **`hybrid`（混合模式）**：本地 TRT 秒级出框驱动 `VISUAL_SEEN` 覆盖统计，有网时异步送 VLM 精标细粒度名称与属性。

### 6.3 Jetson Orin NX 16GB 统一内存与热预算核算

基于 2026-12-23 实机 `tegrastats` 测量值（总可用统一内存 `15.66 GB`）进行保守估算：

| 组件 / 阶段 | 内存占用估算 | 备注 |
| --- | --- | --- |
| 厂商常驻栈（`hal_camera` + `perception` + `pnc` + `slam` + `map_manager` + `auto_integrated` + 系统） | **~6.2 GB**（实测） | 不含 `embodied_x2` |
| `x2-sdk-server` + `x2-media-server`（纯 Rust 替代 Python）+ `control-core` + `policy-runner`（迁出 `trt_stereo` 后） | **~0.25 GB** | `x2-media-server` 较 `x2_media_bridge.py` 省 ~180 MB 且 CPU 降 ~60% 单核 |
| `navi-core`（含 `ExploreGrid` + A* + SQLite + 轨迹缓冲） | **~0.20 GB** | 纯 Rust 轻量常驻 |
| `visual-runner`（常驻 `fast_foundationstereo_320x480_fp16.engine`） | **~0.50 GB**（实测值迁入） | 与此前 `policy-runner` 507 MB 持平 |
| `yolo-runner` — 若用 `remote_vlm_async` 后端 | **~0.05 GB** | **总稳态 ~7.2 GB** |
| `yolo-runner` — 若用离线 `trt_yoloworld_fp16` 后端（独立进程含独立 CUDA context） | **~0.45 ~ 0.60 GB** | **总稳态 ~7.7 GB** |
| `start_mapping` 建图 + 回环优化峰值增量 | **+1.5 ~ 2.0 GB** | `slam` 关键帧与回环优化峰值 |
| **最重离线模式峰值合计（含全部官方栈 + 建图峰值 + 离线 YOLO TRT）** | **~9.2 ~ 9.7 GB / 15.66 GB** | **仍保留 ≥ 5.9 GB 安全余量，且 CPU 热余量显著改善** |

**热与 CPU 保护约束**：
- 由于实测 CPU 已在 40%~84%（73.9°C），严禁对视觉服务做高频（> 2 Hz）持续推理；坚持 `Stop-and-Look` 停顿触发；
- `navi-core` 监控可用内存与温度（或 PMU/Orin 诊断）：若可用内存 `< 2.0 GB`，主动暂停新帧入队并优先收尾存图。

---

## 7. IPC、HTTP API 与控制台集成契约

### 7.1 本机私有 IPC 汇总（均位于 `/home/agi/embodied_edge/run/`，`0600` + `SO_PEERCRED` 校验）

| Socket / 端点 | 客户端 → 服务端 | 承载内容 |
| --- | --- | --- |
| `x2-runtime.sock` | `policy-runner` & `navi-core` → `x2-sdk-server` | 带 `caller` (`PolicyRunner` / `NaviCore`) 的控制命令、SLAM/PNC 指令、实时遥测与建图里程计快照 |
| `x2-policy.sock` | `control-core` → `policy-runner` | 运控/上肢/夹爪命令、动作序列、策略服务状态快照 |
| `x2-navi.sock` | `control-core` → `navi-core` | 地图列表、建图/自主探索/重定位/导航/物体库查询命令、导航与探索遥测快照 |
| `x2-visual.sock` | `navi-core`（及抓取技能）→ `visual-runner` | 双目深度推理、2D 框 → 3D 坐标反投影、健康状态 |
| `x2-yolo.sock` | `navi-core` → `yolo-runner` | 2D 目标检测/开放词表识别、后端模式与健康状态 |
| `127.0.0.1:9741`（只读 HTTP/SSE） | `control-core` / `x2-sdk-server` / `visual-runner` / `yolo-runner` / `navi-core` ← `x2-media-server` | 8 路视觉、原始深度、E1R 稠密点云、LLM 快照、地图 PNG、可选高程图与动态障碍物只读流 |

### 7.2 `control-core` 新增对外 HTTP API（供 `console-web` 与 `agent` 消费）

所有写接口统一校验 `Host`、`Content-Type: application/json` 与 `request_id`，只读部署模式（`runtime_read_only == true`）一律返回 `403`：

| 分类 | 方法与路由 | 后端流向 | 说明 |
| --- | --- | --- | --- |
| **地图管理** | `GET /v1/x2/maps` | `control-core` → `navi-core` | 列出 `map.db` 已有地图（`map_id`, `map_name`, 分辨率、原点、是否含语义物体库） |
| | `GET /v1/x2/maps/{map_id}` | `control-core` → `navi-core` | 地图详情（含拓扑点 `NaviPoint`/`QRPoint`/`Region`、原点像素与米制换算参数） |
| | `GET /v1/x2/maps/{map_id}/image.png` | `control-core` ← `x2-media-server` | 只读反代 `occupancy_map.png` |
| **SLAM 与自主探索** | `POST /v1/x2/slam/mapping/start` | `control-core` → `navi-core` → `x2-sdk-server` | 手动建图启动 |
| | `POST /v1/x2/slam/mapping/stop` | `control-core` → `navi-core` → `x2-sdk-server` | 停止并按 `map_name` 保存（异步轮询至 120 s，返回状态与结果） |
| | `POST /v1/x2/slam/explore/start` | `control-core` → `navi-core` | **一键封闭空间自主探索建图 + 物体识别建库**（参数：`map_name`, `fence_bounds_m`, `max_duration_s`, `min_battery_pct`, `enable_object_mapping`） |
| | `POST /v1/x2/slam/explore/stop` | `control-core` → `navi-core` | 中止探索（可选 `return_and_save: bool`） |
| | `POST /v1/x2/slam/relocalize` | `control-core` → `navi-core` → `x2-sdk-server` | 重定位（支持 `use_origin: true` 或指定像素 `(u, v, yaw)`） |
| **导航控制** | `POST /v1/skills/navigate` | `control-core` → `navi-core` → `x2-sdk-server` | 单点 2D 导航（`map_id`, `x_m`, `y_m`, `yaw_rad`, `radius_m >= 0.25`, `max_speed_m_s`, `pnc_mode`）；对齐 System 2 技能命名 |
| | `POST /v1/skills/navigate/object` | `control-core` → `navi-core` | 按 `object_id` 或语义关键词检索物体库并导航至 `approach_pose` |
| | `POST /v1/x2/nav/{pause,resume,stop}` | `control-core` → `navi-core` → `x2-sdk-server` | 暂停 / 恢复 / 停止当前导航任务 |
| **3D 语义物体库** | `GET /v1/x2/maps/{map_id}/objects` | `control-core` → `navi-core` | 查询该地图已标记存储的全部 3D 物体（支持 `?category=&q=` 过滤） |
| | `GET /v1/x2/maps/{map_id}/objects/{object_id}/crop.jpg` | `control-core` → `navi-core` | 获取物体最佳视角裁剪图 |
| **聚合遥测** | `GET /v1/x2/telemetry` | 聚合 `policy-runner` + `navi-core` + `visual-runner` + `yolo-runner` | 顶部栏分列展示 `HTTP`、`Policy`、`Navi`、`Visual`、`YOLO`、`Runtime`、`ROS2`、`SLAM`、`PNC`、`motion_owner` 与独立 `age_ms`/`stale`/`faults` |

### 7.3 控制台（`console-web`）建图与导航工作台要点

遵循 [控制台遥测规范](../console/telemetry.md) 固定布局与故障透明原则：
- **状态栏独立分列**：明确区分 `Policy（运控）`、`Navi（导航/探索）`、`Visual（3D深度）`、`YOLO（识物）`、`Runtime（只读/可写）`、`SLAM（IDLE/MAPPING/LOCALIZATION）`、`定位地图 ID`、`PNC 状态`、`当前执行权 Owner`，绝不将“服务在线”伪装为“已定位”或“模型已加载”。
- **固定宽高 2D 地图 Canvas**：渲染 `occupancy_map.png`（探索中渲染实时 `ExploreGrid`）+ 机器人实时位姿朝向箭头 + 拓扑点/虚拟墙 + 3D 语义物体标记点（悬停显示名称/3D坐标/裁剪图，点击「导航到该物体」）；支持图上点击设重定位点（自动换算像素坐标）与点击拖拽设目标位姿（自动换算米制坐标）。
- **高程图与动态障碍物叠加开关**：默认关闭以节省浏览器与 PC2 CPU，按需勾选叠加 `/perception/grid_map` 与 `/perception/debug/obstacle_polygon`。

---

## 8. 编码前仍需实机确认的未知项（M0.5）

以下 4 项尚未在真机动作/建图态实测，**保持未知，编码前需按低风险顺序验证**：

| 序号 | 待确认项 | 验证方式 |
| --- | --- | --- |
| 1 | `start_mapping` 激活后 `/slam/mapping/odometry`、`/slam/mapping/mapping_pointcloud` 与 `/perception/grid_map` 的实际发布频率、QoS 与 `frame_id` | 原地站立短时触发 `start_mapping` 5 秒观察 `ros2 topic hz` 与 `topic info -v` 后立即停图，不移动 |
| 2 | `embodied_edge.x2 (priority = 55)` 处于启用但静默 > 1 s 时，官方 `pnc (priority = 40)` 能否直接接管走跑，还是必须调用 `SetMcInputSource(DISABLE)` | 授权后在空旷平地完成重定位，分别测静默与 `DISABLE` 两种状态下发起 `1 m` 短距导航 |
| 3 | 探索期平地移动的稳定最小迈步速度（避开双足启步死区且不抖步） | 空旷平地从 `0.15 m/s` / `0.10 rad/s` 逐级实测 |
| 4 | `x2-media-server`（纯 Rust）替换 `x2_media_bridge.py` 后的实测 CPU/内存降幅，以及叠加 `visual-runner` + `yolo-runner` 在 `start_mapping` 全程中的 `tegrastats` 内存与温度曲线 | 连续运行 10 分钟对比 `tegrastats` RAM 峰值、各核 CPU 占比与 `cpu@temp` |

---

## 9. 分阶段实施与验收里程碑

1. **M1 — 纯 Rust 基础设施化、服务解耦与只读导航观测（零硬件写入）**：
   - 实现独立纯 Rust **`x2-media-server`**（方案 A）完整覆盖 `127.0.0.1:9741` 全部既有只读端点 + 地图 PNG 端点，实机验证 8 路视频/深度/LiDAR/LLM 快照及 CPU 降耗通过后，移除 `x2_media_bridge.py`；
   - 将 `trt_stereo` 从 `policy-runner` 迁出为独立 **`crates/visual-runner/`**（验证抓取技能无缝复用）；
   - 同步 `vendor/aimdk_x2/` 补齐 SLAM/PNC `.msg`/`.srv` 并在 `x2-sdk-server`（纯 Rust `r2r`）接入只读订阅与 `motion_owner` 框架；
   - 建立 **`crates/navi-core/`** 骨架与 `control-core` 只读地图/SLAM/位姿接口，前端上线 2D 地图与状态分列展示；
   - 验收：全服务纯 Rust 化（无 Python 桥接子进程），只读模式下全部写接口返回 `403`，无 ROS 2 控制发布，机上现有地图 `Tmp1` 正常可视化。
2. **M2 — 建图、重定位与单点导航闭环（授权可写）**：
   - 验收手动建图（`start_mapping` → 手柄/点动 → `stop_mapping` 轮询确认）、原点与自定义点重定位收敛、单点 PNC 导航（开始/暂停/恢复/停止携带正确 `task_id/map_id`）、导航中全局「停止并恢复站立」以及物理遥控手柄 `rc` 随时抢占。
3. **M3 — 封闭空间自主探索建图与自动闭环存图（授权可写）**：
   - 在 `navi-core` 落地 `ExploreGrid`、几何前沿、A* + `Turn-then-Walk` 控制循环、前向避障盾、电子围栏/超时/低电量熔断与强制回原点闭环；
   - 验收：封闭测试房间内一键启动后自主完成探索、无碰撞返回起点并保存完整 `map.pcd` + `occupancy_map.png`。
4. **M4 — 独立 `yolo-runner` + `visual-runner` 3D 物体识别、重投影融合与存储**：
   - 落地 **`crates/yolo-runner/`**（先接 `remote_vlm_async` 或离线 `trt_yoloworld_fp16`）与 `navi-core` 的 `Stop-and-Look` 视觉覆盖前沿、3D 实例去重融合及 `frame_poses.txt` 离线闭环重投影；
   - 验收：自动探索结束后生成 `objects.sqlite` 与裁剪图，抽检 5~10 个室内物体核对 3D 坐标误差与去重准确率，并在控制台点击物体一键导航至 `approach_pose`。
5. **M5 — System 2 Agent 技能闭环**：
   - 将 `/v1/skills/navigate`、`/v1/skills/navigate/object` 与语义物体库接入 `crates/agent`，跑通“自主建图建库 → 语义找物 → 导航到货架前 → 交权 `policy-runner` + `visual-runner` 抓取 → 导航送回”的完整多服务协同链路。
