# RoadTailBench model zoo / 模型目录

公开仓库仅提供本说明和空目录占位，不包含模型源码、专用适配器、权重、依赖覆盖包、标定或运行快照。目录名说明组件的预期位置，并不表示组件已经安装。

The public repository contains only this guide and empty directory placeholders. It does not include model source, model-specific adapters, weights, dependency overlays, calibration or runtime snapshots. Directory names identify expected locations, not installed components.

## 路径 / Layout

| 路径 / Path | 预期内容 / Intended contents |
|---|---|
| `models/autonomousvision-carla_garage/` | TransFuser++ / CARLA Garage |
| `models/swc-17-SparseDriveV2-bench2drive/` | SparseDriveV2 的 Bench2Drive 分支 / Bench2Drive branch |
| `models/opendilab-LMDrive/` | LMDrive |
| `models/Bench2DriveZoo/` | UniAD-b2d、VAD-b2d |
| `models/OpenDriveLab-UniAD-v2/` | 原版 UniAD v2 / Original UniAD v2 |
| `runtime/`、`roadtailbench_zoo/` | 模型专用适配、预处理与控制 / Model-specific adapters, preprocessing and control |
| `checkpoints/<model>/` | 模型权重与配套资产 / Model weights and associated assets |
| `dependencies/` | 模型所需覆盖包与编译扩展 / Model dependency overlays and compiled extensions |
| `configs/`、`assets/` | 配置、标定及辅助数据 / Configuration, calibration and auxiliary data |

模型注册在 [`../config/baselines/`](../config/baselines/)；公开注册信息不会自动安装这些目录中的组件。自定义模型可以使用自己的路径，不必复制本地 zoo 的部署方式。

Baseline registrations are in [`../config/baselines/`](../config/baselines/); registrations do not install these components. Custom models may use their own locations without reproducing the local zoo setup.

## 获取与许可 / Acquisition and permissions

不同模型及适配组件的许可、权重条款和修改版本分发条件并不相同。为遵守这些边界，本项目不发布上述实际组件。需要相关代码、权重或受限适配授权时，请通过下列官方仓库**联系相应作者**，确认获取及使用方式；已按合适开源许可公开的部分可直接遵循该许可获取。

Models and integration components have different code licenses, weight terms and redistribution conditions for modifications. Those actual components are not distributed here. For required code, weights or permission for restricted adaptations, **contact the respective authors** through the official repositories below. Components already available under a suitable open-source license may be obtained under those terms.

| 模型 / Model | 官方项目与联系入口 / Official project and contact route |
|---|---|
| TransFuser++ | [CARLA Garage](https://github.com/autonomousvision/carla_garage/tree/leaderboard_2) |
| SparseDriveV2 | [SparseDriveV2](https://github.com/swc-17/SparseDriveV2/tree/bench2drive) |
| LMDrive | [LMDrive](https://github.com/opendilab/LMDrive) |
| UniAD-b2d / VAD-b2d | [Bench2DriveZoo](https://github.com/Thinklab-SJTU/Bench2DriveZoo) |
| Original UniAD v2 | [UniAD](https://github.com/OpenDriveLab/UniAD/tree/v2.0) |

上游项目不一定提供 RoadTailBench 的本地适配器；取得模型源码与权重后，仍可能需要按[通用接口](../docs/MODEL_ADAPTERS.md)自行接入。框架的 Apache-2.0 不改变第三方条款。尤其不能将权重的授权自动视为模型源码及修改适配器的分发授权。

Upstream projects may not provide RoadTailBench's local adapters; obtaining model code and weights may still require implementing the [generic interface](../docs/MODEL_ADAPTERS.md). The framework's Apache-2.0 license does not change third-party terms. A weight license does not automatically authorize redistribution of model source or modified adapters.

模型与权重地址见[下载指南](../docs/MODELS_AND_WEIGHTS.md)，环境与算子构建要求见[安装说明](../docs/INSTALLATION.md)。`RoadTailBench/` 核心文件和地图未提供时，仅补齐 zoo 也不能启动完整评测。

See [model downloads](../docs/MODELS_AND_WEIGHTS.md) and [environment/operator requirements](../docs/INSTALLATION.md). Supplying the zoo alone does not enable full evaluation while the `RoadTailBench/` core files and maps remain unavailable.
