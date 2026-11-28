# 2026-11-21 Bumi 统一业务链路与部署记录

截至用户关机充电前，统一模式/动作目录、任务准备/预览/取消、参考结束和失鲜恢复已经在正式目录的真实 Bumi 反馈上验证。全程没有使能或执行真机动作，SDK 发布数为 0。关机后停止设备访问，后续开发和检查均为本地工作。

## 实现

- 移除 Bumi 专用只读 Controller 与页面轮询分支。两种本体使用同一个 HTML、`blinkmorph.js` Controller、ControlService、RemotePolicyBackend、HTTP 去重/代际和 policy RPC；`console.js` 只负责展示，不发业务命令。Bumi HTTP 模块仅保留本体遥测。
- 公共命令、模式、模型、动作、配置与 BackendSnapshot 放入 `edge-core/src/controller.rs`。`/v1/control/state`、`/v1/control/commands` 与原兼容路由共用处理器。业务拒绝不会被 RemotePolicyBackend 错标成 RPC 断连。
- Bumi 策略适配读取密封动作目录与参考，执行共享 SelectMotion、Prepare、Preview、SwitchMode、Cancel/Stop。请求代际、任务标识和参考进度贯通，软件任务收据不冒充机械完成。
- 改为板上现有的570维参考动作模型 `bumi-mimic-reference`，校验关节顺序、默认位姿、action scale、warmup及参考四元数/帧率/摘要。完整342帧与前171帧是同一真实参考的两个目录项，不是两套舞蹈。模型、参考和原始输入输出均未导出到开发机。
- motion模式可用；H1在统一目录内明确标注缺少兼容模型。没有伪造H1实现、动作或已验证配置。硬件动作、PICO、恢复、Debug开关和页面进程管理不冒充已联通能力。
- 显示500ms期限与runtime150ms推理资格分别判断；反馈序号不变不会刷新本地期限。显式支持localhost临时SSH转发端口，Origin仍须匹配Host。

## 关机前正式部署及证据

程序目录：`/opt/embodied_edge/releases/7e2ec3423a6e14ca3188998921b032e385e5b831545c69e648e740cc1d99c6cf`。

对应代码包：`684e05af08daba54944b3a443882b8a636a031af769f52058bf8c265933d5704`。

active：`/home/user/embodied_edge/config/onboard-active.json`。仍为三个普通项目进程，既定模型/配置/日志根目录，无systemd和厂商服务改动。设备关机后不推测其当前进程状态。

板上摘要：`/home/user/embodied_edge/state/unified-business-verification-2026-11-21.json`。开发机只保留聚合证据：[业务验证摘要](../../artifacts/bumi/unified-business/2026-11-21/verification-summary.json)、[Chrome Controller结果](../../artifacts/bumi/unified-business/2026-11-21/chrome-controller.json)。

真实部署HTTP业务检查通过：

1. 同一状态/命令API读取模型、模式、动作、不可变配置。
2. 选择与准备；重复请求返回相同收据，复用request_id冲突与旧代际请求拒绝。
3. 真实Start拒绝；不可用H1和未知动作明确报错，策略RPC连接仍正常。
4. Preview推进参考；切换模式撤销旧任务；另一片段准备、预览、取消并清空历史。
5. 完整参考结束进入completed，机械完成保持unobserved。
6. 在预览活动期间，仅短暂停顿已识别的本项目SDK回调子进程：失鲜停止推理、撤销任务；恢复为disarmed且不恢复旧任务。
7. 板上独立numpy特征构造与Python ONNX Runtime输出对比：20组，特征最大误差0，输出最大绝对误差约`1.91e-6`。
8. 每步检查`armed=false`、`published=0`；结束为disarmed。

板上验收通过时使用了临时上传的修正版验证脚本；该正式包自带的早期脚本把重复请求HTTP状态错误预期为202。最新版已修正为既有共享API的200，并明确在活动预览中做失鲜检查，需下次部署纳入正式包。

## 浏览器证据边界

实际Chrome渲染了正式部署返回的同一HTML/CSS/JavaScript，在1440和390宽度检查21关节、2个动作项、1个配置、H1禁用原因与硬件按钮禁用。实际点击准备/预览/取消，收到正式部署共享API结果，调用序列为select_motion、prepare、preview、cancel；自动POST、硬件POST、JavaScript异常均为0。

本环境Chrome直接导航本地HTTP监听器超时，因此该项通过CDP binding转发HTTP请求：Chrome运行真实页面和Controller，Node访问真实部署服务。结果明确记录`direct_chrome_network_verified=false`，不将其写成Chrome原生网络导航通过。HTTP认证/Host/Origin另由正式部署工具及单元测试验证。

## 关机后本地补充与待部署

源码复核发现runtime会话更换时旧task_id可能残留在新推理记录，已统一补齐任务撤销：runtime更换、反馈故障及任务审计写入失败清空活动任务身份、最新推理、参考游标、action/观测历史与对齐信息。新回归覆盖会话更换/故障，确认重复故障不反复分配代际。此修复仅完成本地检查，尚未在关机后的Bumi上部署。

最终本地待部署代码包：`abf3d8a383bc36abb13140b9d29e494538a01f6f70ffa914ee15870b1b5471c0`。它包含上述身份清理和最新版验收脚本；不可将其称为已部署或已做板上回归。

本地验证：

- `cargo check --workspace --offline --locked`、control-core supermimic兼容检查、ARM64正式包构建通过。
- control-core库63项、二进制2项；Bumi特征/任务4项；service_rpc集成7项通过。
- 共享任务DOM与Q1既有四项前端检查通过；Bumi部署工具4项通过。
- JavaScript语法、Python编译和`git diff --check`通过。

充电后继续：核对设备连接和active → 停止旧项目进程 → 正式安装待部署包 → 启动三服务 → 运行release自带verify-onboard.py复核不使能业务链路，追加新release和结果。当前没有物理动作、停止/watchdog、H1或长期运行验收；没有Git提交。
