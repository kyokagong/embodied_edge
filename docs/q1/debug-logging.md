# Q1 详细 Debug 日志

在 Controller 中开启「详细 Debug 日志」。控制台、策略、SDK 分别报告记录状态。收到三个「记录中」后播放，可以捕获动作起点。运行中启停按各进程确认时间生效，三路可能相差一个配置轮询周期。设置默认关闭，保存在 `/home/user/embodied_edge/config/diagnostics.json`，重启后沿用。关闭后，已提交的数据继续写入。日志故障在控制台显示为「记录不完整」，控制和保护照常执行。

板载进程管理器提供路径。开发机也可以在三个进程的环境中指定同一对绝对路径，变量为 `EMBODIED_DEBUG_CONFIG` 和 `EMBODIED_DEBUG_ROOT`。测试使用临时目录和合成执行器。

```text
/robot/persist/log/embodied_edge/debug/<debug_session_id>/
  session.json
  session-events/<component>/<service_instance_id>/
    startup.json
    part-000000.jsonl
  tasks/<trace_id>/
    task.json
    control-core/<service_instance_id>/part-000000.jsonl
    policy-runner/<service_instance_id>/part-000000.jsonl
    robot-runtime/<service_instance_id>/part-000000.jsonl
    summary.json
```

各服务只写自己的实例目录。出现故障时，服务在自己的实例目录保存 `first-fault.json`。达到停止、故障或首条回站目标发布等结束点时保存 `end.json`。策略写入任务摘要 `summary.json`。没有结束标记的目录可能只覆盖一段播放，例如运行中关闭日志、进程突然退出或写入失败。结束标记记录软件结果，完整性需结合各服务的事件序号、丢失计数及起止时间判断。

各分卷使用 UTF-8 JSONL，每行一个完整事件。约 128 MiB 分卷，单条记录可以超过分卷大小。Debug 记录不会因单条体积被截断或主动降采样。旧任务目录由用户保留或清理，普通日志轮转不会删除这些目录。

| 字段 | 用法 |
| --- | --- |
| `trace_id` | 播放实例，由 SDK 会话、控制代际和任务代际得出。再次播放同一片段会生成新 ID。控制台支持复制。 |
| `task_id` | 动作资源名。回站时变为站立资源名，首条回站发布仍归入原播放。 |
| `request_id` | 控制台操作与策略收到的同一请求。没有独立操作请求的事件可为空。 |
| `target_sequence` | 将策略推理、目标变换、发布和回执对齐。请求尚未产生目标时为空。 |
| `observation_sequence`、`sdk_sample_sequence` | 分别标识策略使用的观测与 SDK 发布前实际使用的采样。 |
| `boot_id`、`logged_mono_ns` | 同一开机周期的 Linux 单调时钟，以提交日志时刻对齐三路记录。原事件时刻保留在 `data` 内，可能使用不同进程的单调时钟。 |
| `event_seq`、`service_instance_id` | 排查实例内记录顺序和队列丢失。实例切换和不同目录之间需要一起查看。 |

策略记录完整输入张量、原始输出、参考帧和转换后的请求。SDK 的 `target_transform` 包含 22 轴逐级处理结果，以及发布前使用的关节和 IMU 反馈。逐轴布尔字段区分位置、步长、跟踪和力矩阶段是否修改了值，速度处理另有缩放系数。实际发布的目标与增益在 `publish_return` 中查看。角度使用 rad，PD 估计使用 Nm。HAL 原始 effort 与 PD 估计分开保存。

排查时先复制 trace ID 或日志目录。可在该任务目录内筛选目标序号，然后对照策略观测、发布前 SDK 采样和各级处理值。

```bash
rg '"target_sequence":"3988"' '/robot/persist/log/embodied_edge/debug/<session>/tasks/<trace>'
```

Debug 使用独立后台写入线程。队列暂时积压或落盘失败时，后端显式报告丢失和错误。日志用原始反馈保留离线验算条件，足底接触和真实力矩仍依赖现场测量。普通运行日志独立保留，见[运行日志与单版本发布](../deployment/q1-nonblocking-logging.md)。
