---
name: x2-locomotion
description: "High-level flat-ground locomotion primitives (move forward/backward, strafe left/right, turn left/right, stop) for Lingxi X2 via control-core /v1/skills/locomotion with TTL renewal and deadman protection."
license: Apache-2.0
robot: lingxi_x2
required_capabilities:
  - locomotion
allowed-tools:
  - x2_locomotion_move
  - x2_set_mode
  - robot_stop
tools:
  - name: x2_locomotion_move
    command: ["python3", "skills/x2-locomotion/scripts/move_primitive.py"]
    description: "按指定方向与时长/距离在平地移动或原地转向（自动切回 stand 模式并按 TTL 续租，完成后发零速停步）"
---

# X2 平地移动原语 Skill 操作手册

1. 移动前确保处于 `stand`（`STAND_DEFAULT`）模式；如当前在 `upper_body`，需先调用 `x2_set_mode(mode="stand")`。
2. 每次下发速度严格不超过 `speed_bounds`（默认前进 `<= 0.35 m/s`，转向 `<= 0.40 rad/s`），`ttl_ms = 300`。
3. 到达目标距离或收到中断信号后立即发送零速并停稳。
