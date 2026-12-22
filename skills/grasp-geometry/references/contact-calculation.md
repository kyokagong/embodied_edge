# OmniPicker 接触几何与支撑面间隙计算参考（Contact Calculation）

## 1. 关键标定尺寸（源自 `ik_config.yaml`）
- **TCP 偏移**：`left/right_tcp_offset_m = [0.0, 0.0, -0.14]`（夹爪指垫抓取中心相对 `wrist_roll_link` 沿局部 `-Z` 延伸 `14 cm`）。
- **预抓取回退**：`pre_grasp_backoff_m = 0.10m`（默认沿 `-X` 回退 10 cm 再直线细分逼近）。
- **默认抬起高度**：`lift_height_m = 0.08m`，**避障安全余量**：`safety_margin_m = 0.025m`，**桌面保留偏置**：`surface_keep_offset_m = 0.020m`。

## 2. 支撑面与层板净空核对
1. **底部净空（防碰桌面/底板）**：
   - 目标抓取点 `z` 应至少高于支撑台面 `0.04m ~ 0.06m`。
   - 若定位得到的 `z` 与周围桌面点云高度差小于 `0.025m`，体素避障器会把台面视为刚性障碍并触发 `collision_blocked`。
2. **顶部净空（防撞货架上层板）**：
   - `x2_ik_run_grasp` 完成后默认会垂直抬升 `8 cm` 且进入高位携带（`clearance_lift_above_surface_m = 0.16m`）。
   - 如果商品位于**有顶板的封闭货架隔层内**，且商品顶部距上层板净空不足 `15 cm`，直接垂直高抬可能碰撞上层板。此时若遇到高位碰撞阻断，改用 `x2_arm_reach_pose` 规划低幅抬升（`+0.02~0.04m`）+ 水平后撤（`delta_base=[-0.10.. -0.15, 0, 0]`）将商品平稳拉出货架。
3. **指垫闭合余量判断**：
   - `open_value = 1.0`，`close_value = 0.15`，`grasp_success_min_closure = 0.05`。
   - 正常夹持标准矿泉水瓶（直径 ~6.5 cm）或中等纸盒时，`claw_feedback` 往往显著大于 `0.15`（被物体机械限位撑住）；若 `claw_feedback` 落到接近闭合极限且无阻力特征，极大概率未夹住物体。
