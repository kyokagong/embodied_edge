# 灵犀 X2 商超具身操作技能路由索引

按需查阅原则：不要猜测异常原因或凭想象盲目重试。遇到以下具体场景或未解决的物理证据时，调用 `read_skill(path)` 加载对应指南；不确定有哪些文档时，先调用 `list_skills()`。

## 1. 任务总纲与核心操作流程
- `x2-supermarket-fetch/SKILL.md`：商超商品拿取 5 步端到端 SOP（查记忆 → 移动站位 → 视觉定位与抓取 → 证据核验 → 复位与结束）。
- `evidence-driven-gripper/SKILL.md`：**必守操作纲领**——区分“对齐 / 接触 / 抓取附着”、抬起验证后再搬运、轻量证据账本、双臂分工与停止边界。
- `x2-ik-manipulation/SKILL.md`：视觉定位 → 避障 IK 求解 → `control-core` 执行标准操作手册。
- `x2-locomotion/SKILL.md`：平地移动与转向原语（启步门限、模式切换与停稳约束）。

## 2. 商超操作专项技能（按当前问题按需读取）
| 遇到的问题 / 当前阶段 | 优先读取路径 | 配套深度参考（按需） |
|---|---|---|
| 决定看自带画面还是调用定位/转头，或遇到透明瓶/反光/重投影误差 | `tool-selection/SKILL.md` | `tool-selection/references/rgb-grounding.md`<br/>`tool-selection/references/depth-grounding.md` |
| 不同包装形态（瓶/盒/罐/带提手）选抓取点，或到位后抓空/抬起滑落 | `grasp-geometry/SKILL.md` | `grasp-geometry/references/shape-based-grasping.md`<br/>`grasp-geometry/references/contact-calculation.md` |
| `reachable == false`、超臂展、选左/右臂、需要移步调整站位 | `reachability-and-recovery/SKILL.md` | — |
| 多件相似商品区分、验证是否真正抓稳/放稳、避免假成功 | `state-verification/SKILL.md` | — |
| 放回货架层板、放入购物篮或放到收银台/柜面 | `placement-and-engagement/SKILL.md` | — |
| 遇到 IK 求解失败、关节跳变拒绝、`collision_blocked` 或限位阻断 | `motion-recovery/SKILL.md` | — |
| 任务收尾复位、空臂归位或持物准备切回站立行走 | `return-to-start/SKILL.md` | — |

## 3. 灵犀 X2 本体与传感契约（`lingxi-x2-reference/`）
- `lingxi-x2-reference/SKILL.md`：X2 Ultra 本体能力与安全边界速查。
- `lingxi-x2-reference/references/robot-reference.md`：`base_link` 骨盆坐标系、工作空间边界、14 轴双臂与 OmniPicker 夹爪标定语义。
- `lingxi-x2-reference/references/perception-reference.md`：5 路 RGB、双目鱼眼（`58.2mm` 基线）、手腕微距、俯视 RGB-D 与 3D LiDAR 的视角职责边界。
- `lingxi-x2-reference/references/motion-control.md`：`STAND_DEFAULT` / `UPPERBODY_REMOTE_SPLIT` / `HEAD_ONLY` 互斥切换、启动门限与急停恢复规则。
