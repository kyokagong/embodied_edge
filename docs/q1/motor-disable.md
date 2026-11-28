# Q1 无阻尼失能与阻尼停止

当前停止语义按用户提供的板载参考实现核对：先停止 policy，等待真实关节状态与 HAL 订阅者，再发送一帧全 22 轴命令。参考工程仅被读取，未修改、导入或调用其中脚本。

| 页面操作 | stiffness | damping | velocity / effort | position |
| --- | --- | --- | --- | --- |
| 无阻尼失能 | 0 | 0 | 0 / 0 | 本次真实关节位置 |
| 阻尼停止 | 0 | 5 | 0 / 0 | 本次真实关节位置 |

两种停止都保持电机电源、厂商驱动和关节反馈运行。“无阻尼失能”表示退出位置保持和阻尼，不等于电机供电关闭，也不把电机使能位当作确认依据。阻尼停止不会主动保持某个位置；单帧命令也不能压制仍在写入的其他控制器。

实现位于 `crates/robot-runtime/src/adapters/q1/joint_stop.py`。它独立构造官方 `JointCommandArray`，保留真实消息的 frame_id 和 meas_stamp，检查完整且唯一的 22 个 Q1 关节及有限位置。没有新鲜实测状态、HAL 订阅者或仍有竞争 publisher 时拒绝发送。发送后单独检查至少两个递进的关节反馈时间戳；这不等于机械停止或硬件 ACK。

页面仍沿用同源 token、操作会话、固定停止模式及请求幂等检查。可写项目中先撤销 policy，暂时释放 SDK writer，适配器取得原 owner 锁并发布一帧，随后恢复原 SDK/policy 服务至待命，不自动恢复任务。只读 SDK 不创建 HAL publisher，可保留采集。整个流程不关闭厂商驱动；浏览器断开也不会取消已接受的停止和结果记录。

无阻尼操作前确认可靠支撑已经承重。异常时优先现场物理急停，不能等待脚本完成，也不能依靠单帧命令覆盖另一个控制器。

## 2026-11-16 修正与验证

之前的厂商 `SetJointPower(POWER_OFF)` / CAN 失能实现已撤回，不再作为页面停止入口。它会在本次设备版本中锁存停止关节反馈；单独 POWER_ON 未解除。其历史记录已保留于 `artifacts/q1/controller/2026-11-16-motor-disable/historical-design.md`，不作为当前操作方法。

为恢复旧状态，通过厂商标准应用管理 API 对现有 device_manager 做了一次停止/启动，未修改其代码、配置、固件或开机项，MC 始终保持未运行。22 轴反馈已恢复。新无阻尼停止通过实际浏览器点击验证，发布全22轴 stiffness=0、damping=0 后反馈继续递进；不以策略 disarmed 代替停止命令证据。

证据见 `artifacts/q1/controller/2026-11-16-standing/`：`passive-page.json`、`passive-page.png`、`restore-driver-feedback.jsonl` 和各构建/回归记录。两种模式的完整22轴参数、拒绝竞争writer/缺失反馈及发布后反馈中断场景均有本地样本回归。
