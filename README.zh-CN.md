# RoadTailBench

<p><a href="README.md"><kbd>EN</kbd></a> <a href="README.zh-CN.md"><kbd>中文 / ZH</kbd></a></p>

**[打开交互式项目介绍网站](https://l-show.github.io/RoadTailBench-work/RoadTailBench_Intro/?lang=zh)** · [English website](https://l-show.github.io/RoadTailBench-work/RoadTailBench_Intro/?lang=en)

面向 CARLA 长尾道路风险场景的自动驾驶测试基准，支持网页操作、自定义模型接入和统一指标评测。基准包含 **100 个基础场景和 8 个消融场景**。独立专家脚本评测器与六个神经模型分别统计。

## 当前提供内容

| 组件 | 发布状态 |
|---|---|
| 交互式介绍、场景目录与冻结结果表 | 可直接访问网站，也可本地打开 [`RoadTailBench_Intro/`](RoadTailBench_Intro/) |
| 网页与运行框架源码、配置模板、环境参考、通用模型接口 | 已提供，位置见下表 |
| `RoadTailBench/` 内的核心场景、元数据和规范指标 | 已提供场景脚本、参考轨迹、元数据、规范指标与配套工具 |
| 六模型源码副本、专用适配器、权重和依赖覆盖包 | 不分发；[`RoadTailBench-zoo/`](RoadTailBench-zoo/) 仅提供路径占位与获取说明 |
| RTB 地图和 RoadRunner 场景文件 | 单独提供，获取地址尚未公布 |

评测核心与网页控制台已提供。运行仿真还需要 CARLA、RTB 地图和至少一个已配置的驾驶模型；地图与六模型运行组件单独获取。介绍网站可以独立使用，无需模拟器。

[安装与环境](docs/INSTALLATION.md) · [网页使用](docs/USAGE.md) · [模型接入](docs/MODEL_ADAPTERS.md) · [模型与权重](docs/MODELS_AND_WEIGHTS.md) · [指标](docs/METRICS.md) · [许可](docs/LICENSES.md)

## 文件在哪里

| 路径 | 用途 |
|---|---|
| [`RoadTailBench_Intro/`](RoadTailBench_Intro/) | 支持 EN／ZH 切换的项目介绍网站，不需要模拟器 |
| [`rtb_web/`](rtb_web/) | 本地评测网页、持久化任务队列和结果界面 |
| [`rtb_native/`](rtb_native/) | 模拟器执行、传感器与通用模型接口 |
| [`RoadTailBench/`](RoadTailBench/) | 核心场景、参考轨迹、元数据、评分及配套工具 |
| [`RoadTailBench-zoo/`](RoadTailBench-zoo/) | 外部模型、适配器、依赖与权重的预留位置 |
| [`config/`](config/) | 本机配置示例、模型注册、来源与下载清单 |
| [`environments/`](environments/) | Web 环境和各模型独立环境的版本参考 |
| [`examples/custom_model/`](examples/custom_model/) | 模型适配器、策略配置及注册示例 |
| [`tools/`](tools/) | 网页启动、环境检查与结果工具 |
| [`tests/`](tests/) | 框架与网页控制台的自动化回归检查 |
| [`docs/`](docs/) | 双语安装、使用、模型接口、指标与许可说明 |
| [`reports/`](reports/) | 实验统计说明；不分发原始实验归档 |
| [`rtb.py`](rtb.py)、[`rtb_batch.py`](rtb_batch.py)、[`rtb_resources.py`](rtb_resources.py) | 可选命令行入口、批次执行与资源协调 |

## 查看介绍网站

点击顶部网站链接，用 **EN／ZH** 按钮切换语言。场景目录展示 108 个场景定义及参考轨迹；结果来自冻结评测，不是实时排行榜。介绍网站不会启动 CARLA，也不连接本机测试队列。

也可以在项目根目录运行：

```bash
python3 -m http.server 18765 --bind 127.0.0.1 --directory RoadTailBench_Intro
```

然后访问 `http://127.0.0.1:18765/`。网站不需要 Node.js 构建或外部 JavaScript 依赖。

## 配置网页评测

**运行评测前需要取得 RTB 地图并配置模型。** 推荐 Linux x86-64、兼容的 NVIDIA 驱动、CARLA 0.9.15 和对应 UE 4.26 工程。每个被测模型使用自己的独立环境。

```bash
git clone https://github.com/l-show/RoadTailBench-work.git
cd RoadTailBench-work
conda env create -f environments/web.yml
conda activate rtb_web
cp -n config/system.example.json config/system.json
```

编辑 `config/system.json`，填写实际 `conda_root`、`carla_root`、`ue_editor`、`carla_project` 和 `boot_map` 路径。模型解释器从 `conda_root/envs/<conda_env>/` 查找，Web 环境不包含驾驶模型。

在地图和至少一个模型适配器配置好后：

```bash
python -B rtb.py check --model my_model
python -B tools/rtb_web.py --port 8767
```

打开 `http://127.0.0.1:8767`，选择模型、GPU、场景和重复次数。先在调试队列验证一次完整运行，再提交正式评测。队列初始暂停，需要手动开始。结果页可查看记录并导出报告。对照实验中应保持各模型的传感器及控制设置一致。

`check` 只检查导入与声明资产，不执行模型推理，也不证明完整路线可运行。详见[安装说明](docs/INSTALLATION.md)和[网页流程](docs/USAGE.md)。

## 接入自己的模型

自定义接入使用公开接口，不需要六模型专用适配器；使用仓库内的评测核心，另需配置模拟器与 RTB 地图。

1. 准备模型独立环境、依赖和权重。Python、Torch、CUDA 与自定义算子版本按模型作者要求配置。
2. 基于 [`ModelAgent`](rtb_native/model_api.py) 实现 [`examples/custom_model/agent.py`](examples/custom_model/agent.py)。示例只是接口骨架，不是可直接驾驶的策略。
3. 注册适配器：

```bash
mkdir -p config/models
cp -n examples/custom_model/registration.json config/models/my_model.json
```

将 `constructor` 设为 `rtb`，填写 `conda_env`、`entry_file`、`agent_config`、`python_paths` 和 `required_assets`。`${WORKSPACE}` 代表项目根目录。使用新模型 ID，不与六模型预设或 `expert_replay` 重名。新增注册后重启 Web 服务。

| 方法 | 需要实现的行为 |
|---|---|
| `get_entry_point()` | 返回适配器类名 |
| `setup(config)` | 读取配置、加载权重并初始化模型 |
| `sensors()` | 声明实际传感器及唯一 ID |
| `run_step(input_data, timestamp)` | 根据同步观测返回 `carla.VehicleControl` |
| `destroy()` | 释放模型资源 |

观测格式为 `{sensor_id: (frame_number, value)}`；RGB 相机输出 BGRA、`uint8`、`H×W×4` 数组。轨迹预测模型需在适配器中转换为油门、制动和转向。模型不得自行推进仿真世界。导航、坐标、时序和生命周期规则见[完整接口说明](docs/MODEL_ADAPTERS.md)。

## 六模型获取与授权

参考模型为 **TransFuser++、SparseDriveV2、LMDrive、UniAD-b2d、VAD-b2d 和原版 UniAD 的本地 CARLA 适配**。最后一种使用 nuScenes 权重、理想仿真定位及外部控制器，不代表官方 UniAD CARLA 闭环结果。

这些模型实现和专用适配器涉及不同的许可及修改版本分发条件，本仓库不提供其实际代码。需要相关组件或受限适配的授权时，请通过 [zoo 说明](RoadTailBench-zoo/README.md)和[模型获取指南](docs/MODELS_AND_WEIGHTS.md)列出的官方仓库，**自行联系相应作者，确认获取方式及使用、修改、分发权限**。已有合适开源授权的材料可按其条款获取，不代表所有模型具有同样的限制。上游作者不一定提供 RoadTailBench 的本地适配器，仍可能需要通过通用接口自行实现。

[`config/baselines/`](config/baselines/) 记录已有模型注册，不负责安装模型；[`config/model_sources.json`](config/model_sources.json) 提供来源与权重位置。环境快照只是版本参考，不是一键复现包：其中不包含私有覆盖包、源码补丁或已编译算子。请遵循上游构建说明，在所选模型环境中验证算子导入。详见[环境说明](docs/INSTALLATION.md)。

## 地图与许可

RTB 场景需要对应自定义地图，不能用默认 CARLA Town 地图代替。RoadRunner 场景文件和 CARLA 地图资产单独提供，获取地址待公布；素材原有许可仍然适用。

项目自有内容采用 [Apache-2.0](LICENSE)，归属与适用范围见 [NOTICE](NOTICE)。第三方模型、依赖、权重和资产保留各自许可，根目录协议不对它们重新授权。详见[组件许可说明](docs/LICENSES.md)。

## 评测输出

[`RoadTailBench/outputs/`](RoadTailBench/outputs/) 保存正式评测记录；[`RoadTailBench/debug_outputs/`](RoadTailBench/debug_outputs/) 保存试运行与诊断记录。仓库中的两个目录仅包含使用说明，运行时在本地生成结果文件。已有批量实验归档、图片、视频和逐帧日志不随源码分发；介绍网站保留已公布的汇总结果快照。

## 更新记录

**2026-12-18** — 发布评测主体，包含 100 个基础场景、8 个消融变体、元数据、评分实现及配套工具。补充两个结果目录的使用说明、网页运行步骤和自定义模型接入文档，上线双语介绍网站。模型实现、专用适配器、权重和地图资产仍单独获取。
