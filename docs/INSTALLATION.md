# 安装与环境 / Installation and environments

> 当前公开版本的 `RoadTailBench/` 仅保留目录结构，核心指标、场景和地图尚未提供。下述评测操作以补齐这些资源为前提；当前可独立使用的是[介绍网站](https://l-show.github.io/RoadTailBench-work/RoadTailBench_Intro/)。
>
> The public `RoadTailBench/` directory currently contains placeholders only; core metrics, scenes and maps are not supplied. Evaluation instructions below require those resources. The [introduction website](https://l-show.github.io/RoadTailBench-work/RoadTailBench_Intro/?lang=en) works independently.

## Web 服务 / Web service

推荐 Linux x86-64。Web 服务使用独立 Python 3.10 环境，队列启动模型时会调用各模型自己的 Python，不需要把六模型依赖安装到 Web 环境。

Linux x86-64 is recommended. The Web service uses a separate Python 3.10 environment and launches each model with its registered interpreter. Model dependencies do not belong in the Web environment.

```bash
conda env create -f environments/web.yml
conda activate rtb_web
cp config/system.example.json config/system.json
# 编辑实际安装路径 / Set actual installation paths
python -B tools/rtb_web.py --port 8767
```

Web 核心使用 Python 标准库；可选图表依赖位于 `environments/requirements-web.txt`。网页服务启动成功只说明界面可用，不代表模型和地图已安装。控制台绑定本机 `127.0.0.1`；远程使用可通过 SSH 端口转发访问。

The Web core uses the Python standard library; optional plotting dependencies are in `environments/requirements-web.txt`. A working console does not establish that models or maps are installed. The console binds to `127.0.0.1`; remote access can use SSH port forwarding.

## 模拟器和路径 / Simulator and paths

使用 [CARLA 0.9.15](https://github.com/carla-simulator/carla/releases/tag/0.9.15) 与匹配的 Python API。自动启动模式使用 Unreal Engine 4.26 编辑器和包含 RTB 地图的 CARLA 工程；普通 CARLA 安装包不含 RTB 自定义地图。CARLA 源码构建按[官方说明](https://carla.readthedocs.io/en/0.9.15/build_linux/)进行。

Use [CARLA 0.9.15](https://github.com/carla-simulator/carla/releases/tag/0.9.15) with a matching Python API. Managed startup uses Unreal Engine 4.26 and a CARLA project containing RTB maps. A standard CARLA package does not include the custom RTB maps. Follow the [official build instructions](https://carla.readthedocs.io/en/0.9.15/build_linux/) for source builds.

| 配置 / Setting | 值 / Value |
|---|---|
| `conda_root` | Conda 根目录，模型 Python 位于 `envs/<conda_env>/bin/python` / Conda root containing model interpreters |
| `carla_root` | CARLA 根目录，含 `PythonAPI/carla` / CARLA root with its Python API |
| `ue_editor` | `UE4Editor` 可执行文件 / Editor executable |
| `carla_project` | 含 RTB 地图的 `.uproject` 文件 / Project containing RTB maps |
| `vulkan_icd` | 可选 NVIDIA Vulkan ICD JSON / Optional NVIDIA Vulkan ICD JSON |

`config/system.json` 为本机配置；共享配置时使用 `system.example.json`。引擎缓存与项目插件目录由编辑器和工程路径计算，无需在 INI 中填写本机用户名。RTB 地图、演员网格和资产包目前没有公开获取地址，不能用默认 CARLA Town 地图替代。需先从项目提供方取得匹配资产，再运行场景。

`config/system.json` is host-specific; use the example for shared configuration. Engine cache and project plugin directories are derived from the configured editor and project paths, without embedding a local username in the INI files. RTB maps, actor meshes and asset packages currently have no public acquisition URL. Default CARLA Town maps are not substitutes; obtain matching assets from the project provider before running scenes.

## 六模型环境 / Six-model environments

公开框架的安装与自定义模型接入步骤见[项目主页](../README.md)。以下六模型清单用于理解已有部署；六模型专用适配器不随框架提供。自行安装上游模型后，通过 `config/models/<新模型ID>.json` 注册自己的 `constructor: rtb` 适配器，不必重建本地 zoo。

Follow the [project homepage](../README.md) for public framework installation and custom integration. The six-model manifests below describe the existing deployment; its specific adapters are not supplied. After installing an upstream model, register your own `constructor: rtb` adapter under `config/models/<new_model_id>.json`; recreating the local zoo is not required.

每个模型有单独的注册配置；当前 UniAD-b2d 与 VAD-b2d 共享同一兼容环境，其余模型独立。下面是已有部署版本，不表示所有新机器都能直接复现。

Each model has a separate registration. UniAD-b2d and VAD-b2d currently share a compatibility environment; the other models use separate environments. Versions below describe the recorded deployment, not a guarantee of installation on every host.

| 模型 / Model | Conda 环境 / Environment | Python | Torch / CUDA |
|---|---|---|---|
| `transfuser_garage` | `transfuser_garage_official` | 3.10 | 2.5.0 / 12.4 |
| `sparsedrive_v2` | `sparsedrive_v2_official` | 3.8 | 2.0.1 / 11.8 |
| `lmdrive` | `lmdrive_official` | 3.9 | 2.0.1 / 11.7 |
| `uniad` | `bench_py38` | 3.8 | 覆盖包 / Overlay 2.3.0 / 12.1 |
| `vad_b2d` | `bench_py38` | 3.8 | 覆盖包 / Overlay 2.3.0 / 12.1 |
| `original_uniad` | `uniad2_official` | 3.9 | 2.0.1 / 11.8 |

`environments/snapshot_20261113/<环境名>/` 提供 `environment-conda.yml`、`requirements-base.txt`、`requirements-pip.txt` 和 `conda-explicit.txt`。YAML 只恢复 Conda 层；base 清单不含单独安装的 Torch/CUDA 算子及源码扩展；pip 清单提供完整版本参考，不能取代扩展构建。按各模型的[官方安装说明](MODELS_AND_WEIGHTS.md)安装对应 Torch/CUDA 和扩展，再核对这些清单。

Each snapshot directory contains a Conda YAML, base and full pip manifests, and explicit Conda package URLs. The YAML restores only the Conda layer. Base requirements exclude separately installed Torch/CUDA and source extensions; the full pip manifest is a version reference, not an extension build recipe. Follow the model's [upstream installation instructions](MODELS_AND_WEIGHTS.md) for matching Torch/CUDA and extensions, then compare the manifests.

```bash
# 示例：恢复 Conda 层 / Example: restore the Conda layer
conda env create -f environments/snapshot_20261113/transfuser_garage_official/environment-conda.yml
# 安装上游所需依赖后检查 / Check after installing upstream dependencies
python3 -B rtb.py check --model transfuser_garage
```

场景执行环境需要 CARLA、NumPy、NetworkX 和 pandas；输入图像保存还需要 Pillow。TransFuser 环境的补充包列于 `environments/requirements-scene-transfuser.txt`，不要把该版本约束套用到其他模型。独立专家评测器默认使用 TransFuser 环境。

Scene execution requires CARLA, NumPy, NetworkX and pandas; input-image capture additionally requires Pillow. The TransFuser supplement is listed in `environments/requirements-scene-transfuser.txt`; do not apply its constraints to other model environments. The standalone expert evaluator uses the TransFuser environment by default.

六模型本地部署还依赖下列组件。环境清单记录包名和版本；它不包含已经编译好的扩展、源码补丁或完整安装步骤。公开框架支持自定义模型接入，现有六模型的私有适配部署不随框架提供。

The local six-model deployment also depends on the components below. Package manifests record names and versions, not compiled extensions, source patches or a complete installation procedure. The public framework supports custom integrations; the existing private six-model deployment is not included.

| 组件 / Component | 本机用途 / Local purpose | 新机器所需 / Required on another host |
|---|---|---|
| UniAD-b2d / VAD-b2d `dependencies/b2d_torch` | Torch 2.3.0+cu121 覆盖包与 FX 补丁 / Torch overlay and FX patch | 相同版本来源、补丁及验证步骤 / Matching package source, patch and verification |
| UniAD-b2d / VAD-b2d `models/Bench2DriveZoo/mmcv` | Python 3.8 编译算子 / Compiled Python 3.8 operators | 匹配 Torch/CUDA 的 wheel 或源码构建 / Compatible wheel or source build |
| SparseDrive `projects/mmdet3d_plugin/ops` | 可变形聚合 CUDA 算子 / Deformable aggregation CUDA operators | 对应源码、工具链及编译命令 / Matching source, toolchain and build commands |
| `dependencies/spatial`、`dependencies/uniad_evaluator` | 空间索引和评估辅助库 / Spatial index and evaluation helpers | 明确的包安装方法及二进制依赖 / Explicit package installation and native dependencies |

这些路径均在本地 `RoadTailBench-zoo/` 中。Python ABI、Torch、CUDA、编译器和 GPU 架构需兼容；现成 `.so` 不能视为通用安装包。仅创建 Conda 环境或下载权重不足以重建原六模型部署。网页服务和自定义模型接口可独立安装。

All paths above are within the local `RoadTailBench-zoo/`. Python ABI, Torch, CUDA, compiler and GPU architecture must be compatible; existing `.so` files are not universal installers. Creating a Conda environment or downloading weights alone cannot reconstruct the six-model deployment. The Web service and custom model interface can be installed independently.

仅在另行取得原本地适配实现、复建既有 `original_uniad` 部署时，才需复制并配置 `config/model_templates/original_uniad.example.json` 为 `RoadTailBench-zoo/configs/original_uniad.json`，将 `/absolute/path/to/RoadTailBench` 改为实际绝对路径。配置中的模型路径、权重和标定须与本机一致；标定来源另有数据许可范围，框架源码包不含该文件。环境检查只执行导入与路径检查，不执行 GPU 推理；地图、显存及完整路线需在实际运行中验证。

Recreating the existing original UniAD deployment, after separately obtaining its local adapter implementation, requires a host configuration copied from `config/model_templates/original_uniad.example.json` to `RoadTailBench-zoo/configs/original_uniad.json`, replacing `/absolute/path/to/RoadTailBench` with the actual absolute path. Set matching source, checkpoint and calibration paths; the calibration has separate data provenance and is excluded from the framework source bundle. Environment checks test imports and file paths without GPU inference; maps, memory capacity and complete routes require actual execution.

[网页使用 / Web usage](USAGE.md) · [模型获取 / Model downloads](MODELS_AND_WEIGHTS.md)

## 可选接口验证 / Optional interface verification

`tests/` 是回归测试代码，正常网页运行不依赖它。模型接入或安装核验时，可安装 `environments/requirements-test.txt` 并运行测试；前端测试还需要系统中有 `node`。外部模型文件、本机环境或元数据源工作簿缺失时，对应集成检查会跳过。

`tests/` contains regression checks and is not required for ordinary Web operation. For integration or installation verification, install `environments/requirements-test.txt` and run the tests; frontend checks additionally require `node` on PATH. Checks requiring absent external model files, host environments or the source metadata workbook are skipped.

```bash
python -m pip install -r environments/requirements-test.txt
PYTHONPATH="$PWD/RoadTailBench:$PWD" python -B -m pytest tests --import-mode=importlib -p no:cacheprovider -q
```
