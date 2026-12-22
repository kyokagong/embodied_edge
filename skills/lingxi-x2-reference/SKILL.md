---
name: lingxi-x2-reference
description: "Lingxi X2 Ultra hardware, coordinate frame, OmniPicker claw, multi-camera perception, and AimDK mode-switching reference index."
license: Apache-2.0
robot: lingxi_x2
allowed-tools:
  - read_skill
  - list_skills
  - x2_get_robot_state
---

# 灵犀 X2 Ultra 本体与感知参考索引

本技能汇集灵犀 X2 Ultra（商超 Phase 1 `Business` 模式 + `x2-passthrough` 直通链路）的实机几何、传感与运动控制硬约束。需要核对精确数值、坐标系约定或模式切换边界时，按需调用 `read_skill` 读取下方对应子文档：

- `lingxi-x2-reference/references/robot-reference.md`：`base_link` 骨盆坐标系方向、双 7-DOF 臂工作空间、OmniPicker 夹爪 TCP 偏移与 `[0.0, 1.0]` 开合语义。
- `lingxi-x2-reference/references/perception-reference.md`：头部中眼、双目鱼眼（`58.2mm` 基线）、手腕 D405 微距、俯视 RGB-D 与胸部 3D LiDAR 的职责与盲区说明。
- `lingxi-x2-reference/references/motion-control.md`：`STAND_DEFAULT` / `UPPERBODY_REMOTE_SPLIT` / `HEAD_ONLY` 互斥切换、平地行走启动门限、速度限幅、遥控抢占与急停收敛语义。
