# Q1 重启后恢复服务与重新部署

2026-11-18更新：正常部署默认可写，不再传`--hoisted-sdk`或`--sensor-only`；启动不执行动作。当前入口与恢复语义以[服务就绪说明](../q1/service-readiness.md)为准。下文旧选项说明仅供历史追溯。
适用：Q1 已开机，准备在统一控制台查看状态或操作。流程使用项目普通进程，不配置开机自启、不操作 systemd、不修改厂商服务。服务启动不自动执行站姿、舞蹈或遥操任务。

## 1. 先确认连接与当前发布

以下命令在 mini-kyoka 的仓库根目录执行。密钥使用本机已有、已授权的 Q1 私钥，不复制私钥内容到文档或日志。

```bash
cd /home/kyokagong/code/embodied_edge
export Q1_SSH_KEY=/home/kyokagong/code/QY01BAL2610000105/id_ed25519_QY01BAL2610000105.lf
ssh -o BatchMode=yes -o ConnectTimeout=8 -o IdentitiesOnly=yes \
  -i "$Q1_SSH_KEY" run@192.168.54.41
```

登录 Q1 后只读检查：

```bash
python3 - <<'PY'
import json
from pathlib import Path
p = Path('/home/user/embodied_edge/config/onboard-active.json')
c = json.loads(p.read_text())
for name in ['release', 'sdk_release', 'publisher_enabled', 'listen']:
    print(name, c[name])
session = Path(c['sdk_config']).parent / 'session.json'
if session.exists():
    value = json.loads(session.read_text())
    print('session_expires_unix_s', value['expires_unix_s'])
PY

q1_active=/home/user/embodied_edge/config/onboard-active.json
q1_release=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["release"])' "$q1_active")
python3 "$q1_release/tools/processes.py" --active "$q1_active" status
```

`status`同时核对 PID、启动时间、程序路径和 active 摘要。退出码3表示进程栈未完整运行或配置不匹配，不等于脚本本身无法执行；要看其输出。重启后全部显示`running=false`是预期现象，不能把磁盘中旧PID或旧遥测缓存当作在线证明。

返回 mini-kyoka 后执行下一节的部署命令。若正在运行任务，先通过控制台停止任务；不要直接覆盖活动任务或杀死未确认身份的进程。

## 2. 重启后推荐恢复方式

使用现有发布包重新部署即可，无源码变化时不需要重新编译。部署脚本会复用远端已有包，在启动前验证密封包和配置，保存旧active/配置，按SDK→policy-runner→control-core顺序启动。

部署过程先启动传感bootstrap，核对数据与模型加载，再建立新的本地SDK会话并启用已授权的真实写入。暂时的bootstrap只读状态不代表最终部署状态；完成后必须检查真实接口。

本地会话和证据有有效期，重启进程不会自动续期。旧会话即使尚未到期，重启后按本流程重新装配和核对也能避免沿用旧运行状态。

2026-11-15本次使用的发布包如下。未来有新构建时，按active记录或构建输出替换这两个变量，不按文件夹排序猜版本，也不把本次摘要永久写死到新脚本。

```bash
q1_console_id=beac10492193fc9dd6004381b6616fc5abd76307bda9815e3d513bc11be55356
q1_sdk_id=b71302b35d1438ba34f71efe1f798396533e7b0f43ae2241c9765ef91b63a965

python3 scripts/q1/deploy-onboard.py \
  --host 192.168.54.41 \
  --user run \
  --console-package "artifacts/q1/onboard-services/arm64/$q1_console_id" \
  --sdk-package "artifacts/q1/sdk/arm64/$q1_sdk_id" \
  --ssh-key "$Q1_SSH_KEY"
```

默认普通配置启动不发送Target；不是机械站立或模型效果已验收的声明。现场条件和实际动作仍按[Q1操作说明](../q1/operations.md)执行。

参数区别：

| 参数 | 用途 |
| --- | --- |
| 不传模式选项 | 建立默认可写服务，不自动动作 |
| 旧模式选项 | 普通部署拒绝`--sensor-only`/`--hoisted-sdk`，避免模式残留 |
| `--stage-only` | 仅处理发布包，不启动服务或刷新运行会话 |

可写配置不能直接用`--sensor-only`覆盖。不要通过更改前端布尔值、延长旧证据时间或伪造verified状态来恢复控制。

## 3. 如何确认部署完成

打开：

- [统一控制台](http://192.168.54.41:8772/blinkmorph)
- [22轴、IMU、模型输出与日志状态](http://192.168.54.41:8772/telemetry)
- [PICO接入页](http://192.168.54.41:8772/pico/setup)

预期检查项彼此独立：

| 检查 | 预期 |
| --- | --- |
| 项目进程 | sdk、policy、console均running，configuration_matches=true |
| 服务连接 | control-core、policy-runner和SDK均已连接 |
| 模型 | 6000已加载、预热完成，Motion预览持续推理；不代表已执行动作 |
| SDK写入配置 | `publisher_enabled=true`、`runtime_read_only=false` |
| 执行能力 | `execution_available=true`；同时检查调度器和故障表，不能只看此布尔值 |
| 待命 | `phase=disarmed`，无任务；未执行操作时发布数为0 |
| 反馈与日志 | 22轴反馈新鲜，SDK与策略日志健康 |

页面的“SDK已连接”与“调度器fault”可能同时出现：连接已经恢复，但策略仍保留故障记录。应查看具体错误，不宣称待命正常。故障表解释的是已报告的错误含义，不能代替根因定位。

下面的只读检查在 mini-kyoka 执行，认证token仅在内存使用，不打印或保存：

```bash
python3 - <<'PY'
import json, re, urllib.request
base = 'http://192.168.54.41:8772'
opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
with opener.open(base + '/blinkmorph', timeout=5) as response:
    page = response.read().decode()
token = re.search(r'name="blinkmorph-token" content="([^"]+)"', page).group(1)
def get(path):
    request = urllib.request.Request(base + path, headers={'X-BlinkMorph-Token': token})
    with opener.open(request, timeout=5) as response:
        return json.load(response)
b = get('/v1/blinkmorph/state')['backend']
t = get('/v1/robots/q1/telemetry')
print(json.dumps({
    'connected': b['connected'], 'phase': b['phase'], 'task': b.get('task'),
    'runtime_read_only': b['runtime_read_only'],
    'execution_available': b['execution_available'], 'blockers': b['blockers'],
    'policy_service': b['metrics']['inference_service'],
    'published': b['metrics']['published'],
    'joint_count': len(t['joints']['position_rad']),
    'joint_quality': t['joints']['quality'], 'logging': t['logging'],
}, ensure_ascii=False, indent=2))
PY
```

该检查不申请浏览器操作会话、不准备任务、不发送按住许可。API读取失败、反馈过期、日志异常或故障项非空时，不能仅凭页面可打开就宣布控制链路正常。

## 4. 进程启停、日志与失败处理

在Q1本机重新读取当前发布位置后执行：

```bash
q1_active=/home/user/embodied_edge/config/onboard-active.json
q1_release=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["release"])' "$q1_active")
python3 "$q1_release/tools/processes.py" --active "$q1_active" stop
python3 "$q1_release/tools/processes.py" --active "$q1_active" start
```

这适用于当前配置/会话仍有效时的进程管理；会话过期、重启后恢复或需要重新核对写入配置时，优先使用第2节重新部署。它不会续期授权，也不会自动恢复旧动作。页面“停止”只终止动作，和停止服务进程不同。

| 位置 | 内容 |
| --- | --- |
| `/home/user/embodied_edge/config/onboard-active.json` | 当前发布及配置指针 |
| `/home/user/embodied_edge/state/processes/{sdk,policy,console}.json` | 进程身份和本次log_file路径 |
| `/robot/persist/log/embodied_edge/processes/<启动时间>/` | sdk.log、policy.log、console.log及ROS日志 |
| `/robot/persist/log/embodied_edge/sdk-flight/` | SDK反馈、实际发布、停止与故障记录 |
| `/robot/persist/log/embodied_edge/policy-flight/` | 策略输入/输出、操作与故障记录 |
| `/home/user/embodied_edge/state/process-upgrade-<时间>/` | 升级前active和配置备份 |
| `/opt/embodied_edge/admin/sdk-sessions/<会话>/` | SDK授权、preflight、启用/退出结果 |

常见失败：

- `stop the current task before upgrade`：先读实际状态。可能存在任务，也可能策略服务失联使任务状态无法确认；不要删掉检查来强制更新。按进程记录核对SDK/策略是否存活及是否存在其它writer，再决定恢复方式。
- PID身份或active摘要不匹配：核对实际进程和发布配置，不按旧PID强杀，也不删除owner锁来绕过占用。
- SDK会话过期：使用第2节建立新会话，不直接修改旧配置的有效期。
- SDK/模型加载失败：查看本次启动目录的错误和会话结果；启用失败可能恢复只读active并停止进程，必须重新检查，不能假定仍可写。
- `policy_service_unavailable`：检查策略进程、私有socket和RPC日志。进程存在不保证RPC在线。
- `failed to fill whole buffer`、`os error 11`、时钟映射错误：保存SDK与策略同一时段日志，页面保留原始错误；重启成功不等于根因已解决。

不使用systemctl/journalctl管理本项目，不配置系统自启或自动动作。SSH断开不应停止已启动的普通进程；Q1再次关机/重启后需要再次恢复服务。

## 5. 更新源码或模型时

源码发生变化才需要在匹配的交叉构建环境中重新生成服务包；SDK代码变化时同时生成SDK包。前端通过Rust嵌入，修改HTML/CSS/JS也需要重新构建服务包。详细环境和命令见[构建与部署](build-and-deploy.md)。

PICO采集仍在mini-kyoka。恢复Q1三个服务不等于头显已发送、PC原生采集在线或反向链路已恢复；这些能力需按[PICO接线](../teleoperation/pico-pc.md)分别核对。

## 本次执行记录

2026-11-15本次重启后重新部署，复用第2节所列服务/SDK包，无源码重建。初始检查三个项目进程均未运行；旧会话尚未到期，但按恢复流程重新建立会话。部署与只读采样证据保存于`artifacts/q1/service-start/2026-11-15/redeploy/`，不把这次恢复视为模型动作验收。

本次完成后实测：三个普通进程均运行且配置匹配；连续读取10次状态，最终为`disarmed`、故障项为空、`runtime_read_only=false`、`execution_available=true`，6000加载/预热完成；22轴反馈新鲜，SDK/策略日志健康。读取期间无任务、发布数为0，未发送动作命令。记录分别为`deploy.log`、`process-status.json`、`verification.json`。

## 单个服务启停

页面的服务表支持`robot-runtime / SDK`、`policy-runner`、`control-core / 页面`单独启动、关闭。先停止动作并确认SDK失能，再关闭策略服务；保留当前页面即可重新启动。关闭页面服务后浏览器断开，需要SSH执行下面的项目CLI。

以下命令在Q1以部署账号`run`运行，不能用sudo切换所有者；工具会验证配置归属、密封包、PID及进程启动时间。单服务启动不续期SDK会话，也不自动动作。

```bash
q1_active=/home/user/embodied_edge/config/onboard-active.json
q1_release=$(python3 -c 'import json; print(json.load(open("/home/user/embodied_edge/config/onboard-active.json"))["release"])')
python3 "$q1_release/tools/processes.py" --active "$q1_active" status
# 按需执行其中一个动作；停止操作前必须确认SDK失能
python3 "$q1_release/tools/processes.py" --active "$q1_active" stop-policy
python3 "$q1_release/tools/processes.py" --active "$q1_active" start-policy
# 如果关闭了control-core，用这个命令恢复页面
python3 "$q1_release/tools/processes.py" --active "$q1_active" start-console
```

CLI还支持`start-sdk`/`stop-sdk`/`stop-console`。启动policy前SDK必须在运行。页面请求有现有会话与失能检查；CLI是运维入口，不能用于绕过活动任务的停止流程。策略关闭期间若刷新页面导致操作会话失效，先SSH运行`start-policy`，再回到页面。

启动/关闭“请求接受”不是完成证明；以服务表中实际进程、SDK连接、模型预热、`sdk_binding_validated`及`preview_ready`为准。日志位置为`/home/user/embodied_edge/state/service-actions.log`及active指定进程日志目录。停掉策略服务不会停掉SDK反馈采集，SDK失联时页面仍将反馈独立判为过期。

本次修复升级判断：故障策略可能保留任务名称，只有策略连接正常、SDK认证诊断确认为disarmed且发布数为0时，才允许从该故障状态升级。SDK状态未知、活动中或有发布记录时不能仅凭任务名称判定安全。相关回归在`tests/test_q1_ordinary_processes.py`。
