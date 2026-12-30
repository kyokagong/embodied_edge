---
name: x2-locomotion
description: "Closed-loop flat-ground base displacement and target docking (`x2_base_move_relative`, `x2_approach_target`) for Lingxi X2 driven by MC leg odometry with 360-degree LiDAR+RGB-D AEB and continuous deceleration."
license: Apache-2.0
robot: lingxi_x2
required_capabilities:
  - locomotion
allowed-tools:
  - x2_base_move_relative
  - x2_approach_target
  - x2_set_mode
  - robot_stop
tools:
  - name: x2_base_move_relative
    command: ["python3", "skills/x2-locomotion/scripts/move_primitive.py", "--mode", "move_relative"]
    description: "基于腿部里程计的闭环相对位移原语（指定 dx_m / dy_m / dyaw_deg，内置连续线性减速与 360° 全向硬防撞 AEB，完成后等待双足彻底停稳回 STAND_DEFAULT）"
  - name: x2_approach_target
    command: ["python3", "skills/x2-locomotion/scripts/move_primitive.py", "--mode", "approach_target"]
    description: "面向抓取的一步闭环智能停靠（传入 target_base，先闭环侧移对正再闭环线性减速前进至安全抓取工作带，硬净空 0.45m 绝不撞箱）"
---

# X2 闭环平地移动与安全停靠 Skill 操作手册

1. 所有近中距移动均优先使用闭环几何目标工具（`x2_approach_target` / `x2_base_move_relative`），由底层 20 Hz 腿部里程计闭环 + 360° 全向硬防撞护盾控制，严禁靠猜速度×时间盲走。
2. 安全护盾默认参数：前方硬停 `0.45 m`（留 ≥ 10 cm 物理脚尖间隙）、后方 `0.40 m`、左右 `0.38 m`；进入 `0.95 m` 内连续线性减速至 `0.06~0.10 m/s` 极低惯性爬行；近障原地转向自动限速 `<= 0.35 rad/s`。
3. 移动前自动先切回 `stand` 收臂，到达目标或触发 AEB 后立即发零速并等待 `STAND_DEFAULT` 彻底停稳再返回。
