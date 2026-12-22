# 灵犀 X2 运动控制、模式切换与安全边界参考（Motion Control）

## 1. 高级控制模式互斥关系
灵犀 X2 运行在厂商 `Business` 模式，以下 3 种 MC Action 互斥，禁止隐式并发混发：
- **`stand`（`STAND_DEFAULT`）**：稳定站立与平地走跑一体化模式。执行 `x2_locomotion_move` 前必须处于此模式。
- **`upper_body`（`UPPERBODY_REMOTE_SPLIT`）**：双臂 14 轴 + 双夹爪控制模式。切入时 `x2-sdk-server` 自动采用当前实测关节角作为初值实现无跳变保持（Bumpless Transfer）。
- **`head_only`（`HEAD_ONLY`）**：独立头部控制模式（若 `x2_head_look` 在上肢模式下受限，遵循后端回执与状态机）。

## 2. 平地移动安全限幅与启步门限（`x2_locomotion_move`）
- **配置安全上限**：
  - 前后 `vx_m_s ∈ [-0.4, +0.4]`（`+vx` 前进）；
  - 侧移 `vy_m_s ∈ [-0.6, +0.6]`（`+vy` 左移）；
  - 转向 `wz_rad_s ∈ [-0.5, +0.5]`（`+wz` 左转/逆时针）；
  - 单次时长 `duration_s ∈ [0.2, 6.0]`。
- **迈步启动死区（实机特性）**：
  - 前后行走建议 `|vx| >= 0.20 m/s`（推荐 `0.25 m/s`），过小会导致原地踏步或不迈步；
  - 侧移建议 `|vy| >= 0.50 m/s`；
  - 原地转向建议 `|wz| >= 0.25 rad/s`。
- **死人开关保护**：底层 `ttl_ms = 300 ms`，断链或超时自动归零停步。

## 3. 权限门禁、外部抢占与急停收敛
- **只读保护**：`runtime_read_only == true` 时所有写指令被 `403` 拒绝；此时只能做定位/规划预览（`dry_run`），严禁宣称已执行物理动作。
- **输入源优先级**：本系统输入源 `embodied_edge.x2` 优先级为 `55`，低于遥控手柄 `rc(80)` 和手机 APP `app_proxy(60)`。若遥测报告 `preempted_by_external_source`，说明现场操作员已接管，应立即停止下发动作并阻塞结束任务。
- **最高优先级停止**：调用 `robot_stop`（`POST /v1/stop`）会递增执行代际、零速制动、停上肢循环并向 `STAND_DEFAULT` 收敛；HTTP 受理不等于已站稳，以遥测 `stop_state == "stood_stable"` 为准。
