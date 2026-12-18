# 使用指南 / Usage guide

> 当前公开版本的 `RoadTailBench/` 仅保留目录结构，核心指标、场景和地图尚未提供。下述评测操作以补齐这些资源为前提；当前可独立使用的是[介绍网站](https://l-show.github.io/RoadTailBench-work/RoadTailBench_Intro/)。
>
> The public `RoadTailBench/` directory currently contains placeholders only; core metrics, scenes and maps are not supplied. Evaluation instructions below require those resources. The [introduction website](https://l-show.github.io/RoadTailBench-work/RoadTailBench_Intro/?lang=en) works independently.


## 网页测试流程 / Web evaluation workflow

1. 启动服务后访问 `http://127.0.0.1:8767`，选择中文或英文。 / Start the service, open the local URL and select Chinese or English.
2. 在“创建测试”中选择模型、GPU、场景、重复次数及 CARLA 模式；新场景先用调试队列验证配置。 / In Create tests, select models, GPUs, scenes, repetitions and CARLA mode; check new scene setups in the debug queue first.
3. 加入队列并手动开始；在“队列与实时状态”中观察进度。暂停停止派发新任务，停止/取消用于结束对应任务。 / Add jobs and start explicitly; monitor the queue view. Pause prevents new dispatches, while stop/cancel acts on the corresponding jobs.
4. 在“结果与论文图”中选择模型、场景和运行，生成报告、均值及图表；正式与调试结果分别浏览。 / Select models, scenes and attempts in Results to create reports, means and plots; browse formal and debug results separately.
5. 需要检查模型输入时，创建任务时开启输入图像保存；结果中按相机查看。 / Enable input-image capture when creating jobs to inspect saved camera inputs in results.

## 安装检查 / Installation checks

在项目根目录执行命令。参考 `config/system.example.json` 配置本机 `config/system.json`：Conda、CARLA PythonAPI、UE 编辑器、CARLA 工程及 Vulkan ICD。六模型环境分别列于 `config/baselines/`，不能用单一共享环境替代。模型资产见[下载说明](MODELS_AND_WEIGHTS.md)，原生二进制依赖见[依赖说明](INSTALLATION.md)。

Run commands from the workspace root. Configure local `config/system.json` from its example with Conda, CARLA PythonAPI, UE editor/project and Vulkan ICD paths. Use each model's registered environment. See [downloads](MODELS_AND_WEIGHTS.md) and [dependencies](INSTALLATION.md). Successful local checks do not establish clean-host reproducibility.

```bash
python3 -B rtb.py models
python3 -B rtb.py gpus
python3 -B rtb.py check --model uniad
python3 -B tools/check_environment.py --model uniad
```

`models` 列出已注册模型及单独的 `expert_replay`。`check` 仅检查隔离导入和资产路径，不执行 CUDA 推理。

`models` lists registered models plus the separate expert evaluator. `check` tests isolated imports and asset paths without CUDA inference.

## Web 服务与队列 / Web service and queues

```bash
python3 -B tools/rtb_web.py --port 8767
```

浏览器访问本地服务地址。服务启动时队列暂停，场景选择初始为空；明确加入任务并恢复后才运行。正式/调试队列独立保存任务与结果，共享 GPU 和端口排他，同一 GPU 同时只运行一次尝试。Web 只调用 native。

Open the local service in a browser. Queues start paused and scene selection starts empty. Add tasks and explicitly resume. Formal/debug queues have separate state and results, sharing GPU/port exclusion with one attempt per GPU. Web invokes native only.

正常有观测算法失败占重复名额；基础设施或无效尝试补同一槽位。每批次/模型/场景连续五次无效后，记录跳过及未完成槽位并继续其他任务。运行或调度错误不会自动暂停队列。手动暂停、停止和取消仍有效；停止记录不可纳入有效均值。

Observed algorithm failures occupy repetition slots. Invalid/infrastructure attempts retry the same slot. Five consecutive invalid attempts per batch/model/scene record skipped/unfilled slots and continue other tasks. Errors never automatically pause the queue. Manual pause/stop/cancel remain effective; stopped attempts are excluded from valid means.

已有用户编辑器不会被终止或重启。启动检查涵盖显存、磁盘、GPU UUID 与 main/+1/+4 端口组；检查不等于向外部进程预留资源。只读遥测不会 tick 世界。

User-owned editors are never terminated or restarted. Checks cover VRAM, disk, GPU UUID and main/+1/+4 port groups, without reserving them against external programs. Read-only telemetry never ticks the world.

结果页支持按模型/场景选择运行、报告、均值和可恢复删除。报告使用显式选中的运行集合，保持实验政策分组与场景等权；算法失败不能被当作基础设施异常排除。目录按钮复制本地路径。输入图像按保存的相机内容自动显示。

Result views support explicit model/scene/run selection, reports, means and recoverable deletion. Reports preserve policy isolation and equal scene weights. Observed algorithm failures must not be discarded as infrastructure errors. Directory buttons copy local paths; captured camera inputs render automatically.

正式结果位于 `RoadTailBench/outputs/<model>/`，调试结果位于 `RoadTailBench/debug_outputs/<model>/`。专家为独立评测器，参与队列与报告，但不是第七个神经模型。维护或升级服务前保存队列状态，不自动恢复任务。

Formal and debug results remain in their respective model directories. Experts use the same queue/report facilities but are not a seventh neural model. Preserve queue state during maintenance and never automatically resume tasks.


## 可选命令行 / Optional CLI

```bash
# 先预检 / Preview first
python3 -B rtb.py run --model transfuser_garage --scenes RTB099,RTB085 --dry-run
# 自动管理模拟器 / Managed simulator
python3 -B rtb.py run --model transfuser_garage --scenes RTB099 --gpu 0 --port 11800
# 可见窗口 / Visible managed window
python3 -B rtb.py run --model transfuser_garage --scenes RTB099 --gpu 0 --port 11800 --windowed
# 已启动的本地 CARLA / Existing local CARLA
python3 -B rtb.py run --model uniad --scenes RTB099 --gpu 0 --port 2000 --existing-carla
# 专家原始脚本 / Authored expert script
python3 -B rtb.py run --model expert_replay --scenes RTB099 --gpu 0 --port 11800
# 截短诊断，不计入正式统计 / Truncated diagnostic, excluded from formal scoring
python3 -B rtb.py run --model transfuser_garage --scenes RTB099 --gpu 0 --port 11800 --diagnostic-ticks 20 --output-root /tmp/rtb-diagnostic
```

两个 CLI 入口完全共用 native。已有服务器必须已加载目标地图且处于干净状态；运行器不会终止或重启用户编辑器。自动管理模式每次尝试重新启动目标地图。默认追尾观察视角；`--no-follow-ego` 保留手动观察。辅助脚本为 `tools/manual_test_native.sh`。

Both CLI entries share native. Existing servers must already expose the target map and a clean world; user-owned editors are never stopped or restarted. Managed attempts boot the target map separately. Chase view is enabled by default; `--no-follow-ego` leaves the spectator under manual control. A shell helper is available as `tools/manual_test_native.sh`.

## 参数与实验政策 / Parameters and experimental policies

| 参数 / Option | 当前行为 / Behavior |
|---|---|
| `--ego-stabilization-ticks` | 默认 5，范围 0–200；模型准备后按道路限速设一次初速，再稳定控制 / Default 5, range 0–200; one initial road-speed assignment after model preparation, then stabilization |
| `--max-speed-kmh` | 默认 150，三维速度模；0 关闭 / Default 150, 3D speed norm; 0 disables |
| `--max-reference-distance-m` | 默认 20，参考 XY 线段最近距离；0 关闭 / Default 20, nearest reference XY segment; 0 disables |
| `--goal-tolerance-m` | 默认 10，必须大于 0；配置任务终点的 XY 到达容差 / Default 10, strictly positive; XY arrival tolerance at configured task endpoint |
| `--save-input-images` | 保存模型已声明的全部 RGB，相机原分辨率 JPEG 95、4:4:4、同步编码 / Save all declared RGB inputs at native resolution, JPEG 95, 4:4:4, synchronous encoding |
| `--render-mode` | auto/offscreen/no-rendering；auto 下专家无需渲染，视觉模型使用 offscreen / Experts use no rendering in auto; camera models use offscreen |
| `--min-free-memory-mib` | CLI 默认 10240 / CLI default 10240 |
| `--max-used-memory-mib` | CLI 与新建 Web 任务默认 0（关闭上限），已有队列使用保存值 / CLI and new Web jobs default to 0 (disabled); existing jobs retain saved values |
| `--wall-timeout` | 默认 2400 秒 / Default 2400 seconds |
| `--output-root` | 独立结果根目录，其下保留模型子目录 / Separate result root with model subdirectories |

算法越限记为有观测失败，不作为基础设施重试；保留终帧和几何证据。专家保留脚本原有初速与控制。不同起步、终点或越限政策不能混算。输入保存不增加相机，不改变模型输入。原生观察视频录制尚未提供。

Algorithm limit violations are observed failures, not infrastructure retries; terminal frames and geometric evidence are retained. Expert scripts keep authored speeds and controls. Do not mix different start, completion or limit policies. Input capture adds no cameras and does not change inputs. Native observer-video recording is not provided.

## 结果与排错 / Results and troubleshooting

每次尝试独占结果目录。先看 `exit.json` 和 `leaderboard_run_summary.json`，再看 `leaderboard_metrics.json`、逐帧 JSONL、碰撞/失败证据。故障日志为 `evaluator.log`、`background.log` 和 `runtime/carla/stdout.log`。无帧、手动中断及诊断记录不可作为有效正式运行。

Each attempt has an exclusive directory. Read exit/summary files before metrics, frame logs and collision/failure evidence. Inspect evaluator, background and simulator logs for failures. Empty, interrupted and diagnostic attempts are not valid formal runs.

旧实验记录只读；旧框架批次不能自动恢复为新政策。新增运行均使用 native。统计入口见[结果索引](../reports/README.md)，Web 操作见本页。

Historical attempts remain read-only. Legacy-framework batches cannot silently resume under native policies. New runs use native. See the [results index](../reports/README.md) and [Web manual](USAGE.md).

## 可选多 GPU 命令行 / Optional multi-GPU CLI

```bash
python3 -B rtb.py batch --assign 0=transfuser_garage --assign 1=uniad --scenes RTB099,RTB085 --dry-run
python3 -B rtb.py batch --gpus 0,1 --models transfuser_garage,uniad --scenes RTB099,RTB085
python3 -B rtb.py batch --resume RoadTailBench/outputs/batches/native_TIMESTAMP_ID --dry-run
```

`--assign` 将模型固定到 GPU；`--gpus/--models` 使用共享队列，二者互斥。GPU 索引或完整 UUID 均可，端口组不得重叠。每条 GPU 通道仅一个进程，默认基础端口 11800、通道间隔 100。`--fail-fast` 是批处理的显式选项，不影响 Web 的继续运行政策。

Assignments pin models to GPUs; the GPU/model lists use a shared queue. These modes are mutually exclusive. Use GPU indices or full UUIDs with nonoverlapping port groups, one process per lane. Defaults are base port 11800 and step 100. Explicit batch `--fail-fast` does not change Web's continue-on-error policy.

批次保留任务、尝试、实际命令、日志和 PID 身份。恢复仍在运行的进程会被拒绝；只允许 native 批次恢复，不转换旧实验政策。dry-run 不创建结果，但仍检查可用资源和配置。运行选项见[手册](USAGE.md)。

Batches retain jobs, attempts, actual commands, logs and process identity. Concurrent resume of a live process is rejected. Only native batches can resume; legacy policies are never silently converted. Dry-runs create no attempts but still check resources/configuration. See the [manual](USAGE.md).
