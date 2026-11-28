# 2026-11-21 Bumi 通用控制台补充部署

> 历史阶段记录：本文中的只读 profile/独立页面分支已由[统一业务链路](2026-11-21-unified-business.md)取代；当前操作见[操作页](operations.md)。

初次 Bumi 适配交付把 `control-core --robot bumi` 的首页做成 JSON 诊断，绕过了 `console-web`，遗漏了设计中的通用页面。未使能和只读执行范围不应导致省略控制台；本轮已修正。

## 当前页面与发布

- 入口 `/console`；首页 `/` 跳转到该页面，`/blinkmorph` 为兼容入口。
- Bumi 和 Q1 共用 `console-web/src/blinkmorph.html`、控制台样式及组件。页面不复制一套 Bumi HTML。
- 页面通过后端 profile 获取本体标签、关节数与能力。Bumi 的 `/v1/console/state` 将真实策略/SDK 状态投影为通用页面契约，原始 `/api/bumi/status` 保留。
- 当前 Bumi 显示 21 关节、SDK 接收年龄、IMU、电池、电机原始错误、模型/预热、真实推理及请求目标；实际 SDK 已发布目标独立显示，不用推理目标冒充已执行目标。
- 电机动作、PICO、恢复与页面进程管理尚未由 Bumi 后端开放，相关操作禁用或隐藏并显示原因。页面加载只发送 GET，未使能、无电机目标发布。Q1 原有命令流程保持兼容。
- 测量数据会按服务接收年龄与浏览器经过时间独立过期；过期清空实测值。重复收到同一反馈序号不会刷新其本地有效期。关节表保持稳定 DOM，不随轮询重建。

代码包：`72c7975f6d78011e7d75ce2e9bf0df9516d09b37f68329806f6ec2ed1b41dbec`。

最终发布：`/opt/embodied_edge/releases/24324a2f223f57c48c52cfc480d8985b296d285b7b66d160c5ec53fe9f18917c`。

active 仍为 `/home/user/embodied_edge/config/onboard-active.json`，模型与日志使用既定根目录；仍为三个普通进程，不修改厂商服务或开机配置。原模型和 SDK 在板上装配，没有传出模型文件。

## 访问

机器人本机：`http://127.0.0.1:8772/console`。

开发机通过 SSH 转发访问：

```bash
ssh -p 2222 -N -L 18772:127.0.0.1:8772 noetix@192.168.54.58
```

随后打开 `http://127.0.0.1:18772/console`。本轮已在当前开发机建立这一转发并验证 HTTP 200。`192.168.54.58:8772` 未验证可直连，不能把运控板 Wi-Fi 地址和 Jetson 的页面监听地址等同。

## 本轮验证与限制

- Bumi 本机检查：HTML 及五个共享资源均 HTTP 200，资源 SHA256 与开发仓库一致。
- `/v1/console/state` 连续 20 次采样确认 21 关节、SDK 连接、推理计数增加、`published=0` 和 `read_only=true`。板上报告：`/home/user/embodied_edge/state/console-verification-2026-11-21.json`。
- Chrome 本地样本：1440 / 390 宽度通过；21 关节和独立的 7 关节本体均使用同一页面/组件；过期清空和新反馈恢复通过；关节表 DOM 稳定；无 JavaScript 异常，无 POST 请求。
- Q1 四项既有前端回归通过；control-core 两项原有二进制测试、两项新增页面/状态投影测试通过；ARM64 正式包构建通过。
- 本机 Chrome 对真实 SSH 转发页面的自动化导航超时，未完成真实页面的浏览器渲染验收；HTTP 页面/资源、板上连续状态与本地浏览器样本已分别核验，不把这些写成真实浏览器验收通过。

原始电机 `error=1` 继续显示，含义尚未核实。Bumi 真机动作与长期稳定性仍未验收。未执行 Git 提交。
