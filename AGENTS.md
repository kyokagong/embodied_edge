# 项目开发指南

适用于整个仓库。这里维护项目背景、开发入口和长期约束；详细架构与操作知识统一放在 `docs/`。用户后续明确要求可以调整任务范围；沿用会话已有授权，不为常规工作重复询问。更新本文件时核对实际源码，不把某次设备在线状态或临时环境写成长期事实。

## 项目概况与模块边界

`embodied_edge` 是以 Rust 为主的多本体控制与遥操平台，使用根目录 Cargo workspace。当前工作重点是 Q1、BlinkMorph 6000 模型和 PICO 4 Ultra；Bumi EDU、G1、元点小桥属于后续接入范围，不默认已具备控制能力。

| 目录 | 职责 |
| --- | --- |
| `crates/edge-core/` | 共享控制、执行、策略 RPC、动捕、模型及日志契约 |
| `crates/control-core/` | 控制 API、操作会话、请求代际、编排、页面服务和状态聚合 |
| `crates/policy-runner/` | 独立模型服务、观测构造、ONNX 推理、策略任务与推理日志 |
| `crates/robot-runtime/` | 本体 SDK、执行、最终目标处理、停止与硬件反馈；Q1 位于 `src/adapters/q1/` |
| `crates/mocap-service/` | PC 侧 PICO 采集、接收、标定、预览、录制与回放 |
| `crates/edge-deploy/` | 离线部署配置工具 |
| `console-web/` | 统一 HTML/CSS/JavaScript 前端 |
| `config/`、`resources/` | 服务装配配置、输入配置、模型、URDF 和参考资源 |
| `scripts/`、`deploy/` | 构建、打包、部署和项目内进程管理 |
| `vendor/`、`toolchains/` | 固定版本第三方接口/适配及本地构建环境 |
| `tests/`、`console-web/tests/` | 集成、部署工具与前端检查 |
| `artifacts/` | 密封发布包、验证报告、日志及历史归档 |
| `crates/q1-legacy/`、`legacy/q1-python/` | 历史入口和对照实现，不作为新增功能默认入口 |

必须保持以下边界：

- `policy-runner` 是统一的独立服务，不按模型新建专属进程。兼容契约的模型版本通过资源和配置切换；当前契约支持范围以源码为准，不能声称任意 ONNX 都可直接加载。
- `control-core` 通过策略 RPC 获取结果与状态，不在统一部署路径中加载 ONNX 或直接写 HAL。旧 `blinkmorph-console` 等入口仍可能存在，不代表当前部署架构。
- Q1/Bumi/G1 等 SDK 差异属于 `robot-runtime` 的本体适配层；公共能力进入共享契约，可配置差异进入配置/资源。
- 统一前端由服务提供，浏览器可在 PC 打开；页面放在 Q1 不代表 PICO 采集也应迁到 Q1。
- 不重新创建顶层 `q1/` 代码工程，不将公共文档散落到本体目录。

## 如何寻找架构和已验证知识

先读 [README.md](README.md) 和 [docs/README.md](docs/README.md)，再按任务查阅：

| 任务 | 首选文档 |
| --- | --- |
| 服务职责、进程边界、通信关系 | [实际服务架构](docs/architecture/services.md) |
| 本地构建、ARM64 打包、部署、启停 | [构建与部署](docs/deployment/build-and-deploy.md) |
| Q1 页面操作、站姿准备、日志位置 | [Q1 操作](docs/q1/operations.md) |
| SDK、HAL 话题、关节坐标、控制与停止语义 | [SDK 与底层契约](docs/q1/sdk-and-lowlevel-integration.md) |
| 重构时必须继承的行为 | [已验证基线](docs/q1/verified-baseline.md) |
| PICO 的 PC/头显/机器人接线与能力边界 | [PICO PC 接线](docs/teleoperation/pico-pc.md) |
| 实时表格、连接状态、故障原因与展示验证 | [控制台遥测](docs/console/telemetry.md) |
| 文档范围、证据和历史维护 | [知识维护](docs/maintenance.md) |

文档不足时沿调用链查源码：

- 页面/命令/会话：`console-web/src/components/blinkmorph.js` → `crates/control-core/src/blinkmorph.rs`。
- 策略通信：`crates/control-core/src/policy_remote.rs`、`crates/edge-core/src/policy_rpc.rs`、`crates/policy-runner/src/service_rpc.rs`。
- 模型与任务：`crates/policy-runner/src/adapters/blinkmorph/` 中的 `service.rs`、`model.rs`、`features.rs`、`standing.rs`。
- Q1 执行与数据源：`crates/robot-runtime/src/adapters/q1/` 中的 `execution_v3.rs`、`sdk_entry.rs`、`sdk_source.rs`。
- 遥测投影：`crates/control-core/src/telemetry.rs`、`telemetry_http.rs` 和 `console-web/src/components/telemetry.js`。
- 普通进程部署：`scripts/q1/deploy-onboard.py` 与 `deploy/q1/onboard/{install,manage,processes}.py`。

优先使用 `rg` / `rg --files` 搜索上述目录。避免一开始递归扫描大型模型、发布包和工具链。历史文档归档及旧发布包用于追溯，不作为当前架构依据；旧基线可通过文档指向的 Git 历史只读核对。

## 如何开发和验证

1. 先检查工作区已有修改，明确本次涉及的模块、契约与配置，保留用户和其他任务的改动。
2. 优先复用现有服务、适配层与配置入口。重构路径或模块时同步修改脚本、测试、资源引用和文档。
3. 按变更范围执行必要检查。普通文档修改核对链接、路径和事实即可，不必启动服务或访问机器人。
4. 汇报改了什么、实际检查了什么、尚未验证什么；不要将历史报告当作本次运行结果。

### Rust 与构建环境

- 工具链由 `rust-toolchain.toml` 固定：Rust `1.90.0`，edition `2021`，组件含 rustfmt/clippy。依赖以根 `Cargo.lock` 为准。
- 在仓库根执行命令，保留 `--locked`；已缓存依赖的环境优先使用 `--offline`。
- 示例基础检查：`cargo check --workspace --offline --locked`；按需运行相关包的测试，例如 `cargo test -p edge-core -p control-core --lib --offline --locked`。
- 完整工作区测试需匹配环境。`policy-runner/supermimic` 需要 ONNX Runtime/模型资源；`robot-runtime/ros2` 需要 ROS2/r2r 环境；`mocap-service/native` 需要原生 SDK。不要把无环境的 `--all-features` 失败当成基础代码回归。
- Q1 ARM64 构建使用 `bash scripts/q1/build-sdk-arm64.sh` 与 `bash scripts/q1/build-onboard-arm64.sh`，依赖 `toolchains/q1/` 和构建脚本指定的库。完整环境说明见部署文档；不要依赖某次会话的 `/tmp` 包装脚本。
- 构建输出位置由 Cargo 和 `CARGO_TARGET_DIR` 决定，脚本通过 `scripts/cargo-paths.sh` 解析，不硬编码已有开发机的 target 路径。
- `vendor/primebot_sdk/` 是固定的官方消息/接口资料；`vendor/r2r_common_cross/` 是 Rust 交叉构建补丁，不是机器人 SDK 或运行时驱动。修改 vendor 时维护来源与补丁说明。

### 前端和部署工具检查

前端目前是原生 HTML/CSS/JavaScript。部分资源通过 Rust `include_str!` 编译嵌入 `control-core`；仅修改源码不会更新线上页面，需要重新构建并部署密封服务包。

按任务选择以下现有检查，不必每次全跑：

```bash
# 前端状态、命令与遥测（本地样本，无真机写入）
node tests/check_blinkmorph_status.cjs
node tests/check_blinkmorph_console_dom.cjs
node console-web/tests/check_policy_service_dom.cjs
node console-web/tests/check_q1_telemetry.cjs

# 部署工具回归（先确认新增测试仍是本地样本范围）
python3 -m unittest discover -s tests -p 'test_q1_*.py'

# 布局变更：需本机 Chrome，使用变化的数据样本
node tests/integration/q1_telemetry_layout.cjs
```

不要盲跑所有 `tests/integration/` 脚本；先阅读各脚本的设备、网络、模型和写入范围。纯模型能力评估、物理仿真不属于既定 SDK 接入范围，除非用户另有要求。

## 部署、真机与数据约束

- 正常部署使用项目内普通进程管理，不调用 systemd，不修改厂商服务、固件或开机配置。历史三个项目 unit 的一次性清理已经结束，不是后续操作授权。
- Q1 程序位于 `/opt/embodied_edge/`，模型与配置位于 `/home/user/embodied_edge/`，日志位于 `/robot/persist/log/embodied_edge/`；当前发布入口为 `/home/user/embodied_edge/config/onboard-active.json`。以 active 和实际 PID/接口为准，不把文档中的旧摘要写死到新脚本。
- 服务启动不自动执行动作。部署、进程启停和动作执行是不同操作；沿用当前会话明确授权的范围，不因普通代码/文档任务自动启动真机动作。
- 保持唯一 SDK writer；不并行启动旧 q1-rt、厂商 MC 或额外 SDK publisher。避免复用 PID 误杀，不删除/替换既有 owner 锁 inode。
- 已授权的真实可写部署不能静默退化为只读交付。SDK 权限必须来自实际配置和服务；不能通过前端布尔值伪装可写，也不能用“模型已加载”证明机器人可执行。
- 机械目标限位、无效/过期数据拒绝、停止和失联处理需要继承；目录重构、模块化或换模型不应夹带未要求的控制限制。Q1 历史软处理、起身准备及原始 action 历史语义先查已验证基线。
- 区分原始模型输出、请求目标、SDK 实际发布目标与关节反馈。SDK 发布收据不是机械动作完成或设备 ACK。未知的采样时间、IMU 安装、watchdog 和原始单位保持未知，不填写虚假的 verified。
- 页面分别显示 HTTP、策略服务、SDK、调度器、操作权和模型状态。故障列出来源、原始错误与解释；不能用初始化文案掩盖故障，不能将没有推理证据的错误记录当作推理结果。保留固定表格布局、独立数据过期及滚动状态。
- 原始反馈、模型输入/输出、实际目标、操作和故障日志分开保留。清理旧目录/发布前确认用途、引用和备份，不删除用于复核的唯一历史证据。
- PICO 的四点配置为双手柄加双踝 Tracker，骨盆来自 SDK 估算；不能标成实测腰部。原生采集、预览、录制、回放与真机跟随分别验证，避免重复订阅同一个 SDK 流。

## 协作和文档基本约束

- 不提交 Git；未获用户新指示时不执行提交、推送或破坏性恢复，不擅自暂存/清理已有修改。
- 不使用 superpowers。常规实现和检查直接推进，不引入额外技能审批流程。
- 项目说明、架构、执行计划、接线知识和运维文档统一放 `docs/`，并维护索引。根 `AGENTS.md` 是开发导航入口；本体专有文档放 `docs/q1/` 等对应子目录。
- 维护已验证知识；过时说明先保留可追溯归档，再从当前入口移除。区分源码事实、软件回归、只读真机观测与真实动作验收。
- 模型加载、SDK 写入配置和一次成功采样不证明长期稳定；进程恢复不代表通信故障根因已解决。历史模型动作成功不能替代新模型的验收。
- 不在文档、日志、测试样本或输出中写入私钥、认证 token 等秘密；连接参数与密钥路径从实际部署配置或会话授权获取。
- Bumi/G1 接入、视频回传、手指控制及新增语音/表情引擎不属于当前既定实施范围；不要因概念上属于统一平台就自动扩展任务。
