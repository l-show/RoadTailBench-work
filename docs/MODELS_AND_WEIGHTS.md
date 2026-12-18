# 模型与权重 / Models and weights

六模型的实现、专用适配、权重、标定及依赖集中存放在本地 `RoadTailBench-zoo/`，公开仓库仅保留该目录的路径占位与说明，不分发实际组件。公开的 `config/baselines/` 仅描述六模型注册信息，`config/model_sources.json` 提供来源和资产清单。模型可见于网页列表，不表示其本地实现已经安装。

Six-model implementations, specific adapters, checkpoints, calibration and dependencies are kept together in the local `RoadTailBench-zoo/`, whose actual contents are excluded; the public repository provides layout placeholders and guidance only. Public `config/baselines/` files describe registrations, and `config/model_sources.json` records sources and assets. A model appearing in the console does not mean its implementation is installed.

下列下载由上游发布方提供；按对应条款使用，并保留分片、tokenizer、锚点及标定。自定义模型可通过[模型接入接口](MODEL_ADAPTERS.md)独立使用框架。

Downloads below are supplied by upstream publishers and retain their terms. Preserve required shards, tokenizers, anchors and calibration. Custom models can use the framework independently through the [integration interface](MODEL_ADAPTERS.md).

| 模型 / Model | 官方获取 / Publisher download | 本地位置 / Local location |
|---|---|---|
| `transfuser_garage` | [下载 1 / Download 1](https://s3.eu-central-1.amazonaws.com/avg-projects-2/garage_2/models/pretrained_models.zip) | `RoadTailBench-zoo/checkpoints/transfuser_garage/all_towns` |
| `sparsedrive_v2` | [下载 1 / Download 1](https://huggingface.co/wenchaosun/SparseDriveV2) | `RoadTailBench-zoo/checkpoints/sparsedrive_v2/sparsedrive_small_b2d_stage2.pth` |
| `lmdrive` | [下载 1 / Download 1](https://huggingface.co/liuhaotian/llava-v1.5-7b) · [下载 2 / Download 2](https://huggingface.co/OpenDILabCommunity/LMDrive-vision-encoder-r50-v1.0) · [下载 3 / Download 3](https://huggingface.co/OpenDILabCommunity/LMDrive-llava-v1.5-7b-v1.0) | `RoadTailBench-zoo/checkpoints/lmdrive` |
| `uniad` | [下载 1 / Download 1](https://huggingface.co/rethinklab/Bench2DriveZoo/blob/main/uniad_base_b2d.pth) | `RoadTailBench-zoo/checkpoints/uniad_b2d/uniad_base_b2d.pth` |
| `vad_b2d` | [下载 1 / Download 1](https://huggingface.co/rethinklab/Bench2DriveZoo/blob/main/vad_b2d_base.pth) | `RoadTailBench-zoo/checkpoints/vad_b2d/vad_b2d_base.pth` |
| `original_uniad` | [下载 1 / Download 1](https://huggingface.co/OpenDriveLab/UniAD2.0_R101_nuScenes/blob/main/ckpts/uniad_base_e2e.pth) | `RoadTailBench-zoo/checkpoints/original_uniad/uniad_base_e2e.pth` |

如需未分发的模型实现、权重或受限适配授权，请通过下列官方仓库联系相应作者，确认获取方式与许可范围。已有合适公开授权的材料按其条款获取；上游作者未必提供本项目的本地适配器，可按通用接口自行实现。路径与分发范围见 [zoo 说明](../RoadTailBench-zoo/README.md)。

For undistributed implementations, weights or permission for restricted adaptations, contact the respective authors through the official repositories below. Obtain publicly licensed components under their terms. Upstream authors may not provide this project's local adapters; implement the generic interface when needed. See the [zoo guide](../RoadTailBench-zoo/README.md) for layout and scope.

## 源码与安装 / Source and installation

下列链接对应模型源码和上游安装说明。注册文件位于 `config/baselines/`；源码版本记录在 `config/model_sources.json`。

These links identify model sources and upstream installation instructions. Registrations are under `config/baselines/`, with source revisions in `config/model_sources.json`.

| 模型 / Model | 源码与分支 / Source and branch | 安装 / Installation |
|---|---|---|
| `transfuser_garage` | [源码 / Source](https://github.com/autonomousvision/carla_garage/tree/leaderboard_2) | [安装说明 / Setup](https://github.com/autonomousvision/carla_garage/tree/leaderboard_2#setup) |
| `sparsedrive_v2` | [源码 / Source](https://github.com/swc-17/SparseDriveV2/tree/bench2drive) | [安装说明 / Setup](https://github.com/swc-17/SparseDriveV2/tree/bench2drive/docs) |
| `lmdrive` | [源码 / Source](https://github.com/opendilab/LMDrive) | [安装说明 / Setup](https://github.com/opendilab/LMDrive#installation) |
| `uniad / vad_b2d` | [源码 / Source](https://github.com/Thinklab-SJTU/Bench2DriveZoo) | [安装说明 / Setup](https://github.com/Thinklab-SJTU/Bench2DriveZoo/blob/uniad/vad/docs/INSTALL.md) |
| `original_uniad` | [源码 / Source](https://github.com/OpenDriveLab/UniAD/tree/v2.0) | [安装说明 / Setup](https://github.com/OpenDriveLab/UniAD/blob/v2.0/docs/INSTALL.md) |

TransFuser++ 需 all_towns 三个 model_0030 种子及 args/config；SparseDrive 需 stage2 权重和 kmeans 锚点；LMDrive 需两个语言分片、索引/tokenizer、视觉编码器和适配权重；UniAD/VAD 需对应模型及运动锚点。original_uniad 还需当前传感器标定。

TransFuser++ requires three all_towns seeds and args/config. SparseDrive requires stage2 weights and kmeans anchors. LMDrive requires language-model shards/index/tokenizer, vision encoder and adapter weights. UniAD/VAD require corresponding checkpoints and motion anchors; original UniAD also uses its sensor calibration.

original_uniad 为 nuScenes 权重的本地 CARLA 适配，使用理想仿真定位及外部控制器。不能描述为官方 CARLA 闭环结果。

Original UniAD is a local CARLA adaptation of nuScenes weights using idealized localization and an external controller, not an official CARLA closed-loop result.

配置与历史文件校验值见 [model_sources.json](../config/model_sources.json)，源码版本同列于该清单。校验日期属于记录本身；不能把历史校验值说成重新下载验证。

See the machine-readable asset manifest and source identities above. A historical checksum is not proof of a fresh publisher download.

Bench2DriveZoo Hugging Face 权重卡标为 Apache-2.0；本地模型**源码** LICENSE 则为 CC BY-NC-ND 4.0。二者不能相互替代，其他权重也须分别检查模型卡。

The Bench2DriveZoo Hugging Face checkpoint card declares Apache-2.0, whereas the local **source-code** LICENSE is CC BY-NC-ND 4.0. These scopes are separate; review other checkpoint terms individually.

[环境说明 / Environments](INSTALLATION.md) · [许可边界 / Licensing](LICENSES.md)

框架源码包不含六模型专用适配器及依赖覆盖包。上游仓库安装说明不包含本项目的全部本地适配，不能仅凭这些链接重建现有六模型部署。Bench2DriveZoo 来源记录还标明其运行树与记录的源码基线并非完全一致；使用对应修改版本前需落实分发权利。

The framework bundle excludes model-specific adapters and dependency overlays. Upstream setup guides do not reproduce every local integration, so these links alone cannot rebuild the existing six-model deployment. Bench2DriveZoo provenance also records a runtime tree differing from its source baseline; distribution rights for the modified material must be established separately.
