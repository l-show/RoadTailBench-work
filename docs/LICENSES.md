# 许可与外部组件 / Licenses and external components

RoadTailBench 自有框架代码按根目录 [Apache-2.0](../LICENSE) 许可使用，适用声明见 [NOTICE](../NOTICE)。与上游项目的关系属于被测模型及其必要适配、依赖。

RoadTailBench project-owned framework code uses the root [Apache-2.0 license](../LICENSE), with applicable statements in [NOTICE](../NOTICE). Upstream relationships concern evaluated models and their required adapters/dependencies.

| 组件 / Component | 许可范围 / License scope |
|---|---|
| carla_garage、SparseDriveV2 | 仓库主许可为 MIT，嵌套组件按随附条款 / Main repository license: MIT; nested components retain their own terms |
| LMDrive、UniAD v2、LAVIS | 仓库主许可为 Apache-2.0，基础模型资产单独检查 / Main repository license: Apache-2.0; base-model assets have separate terms |
| Bench2DriveZoo 源码及衍生模型适配 / Source and derived model adapters | 本地源码随附 CC BY-NC-ND 4.0，嵌套文件可能不同；修改版本不能按顶层 Apache 任意分发 / Local source carries CC BY-NC-ND 4.0, with possible nested exceptions; modified material is not covered by the framework's Apache grant |
| `config/carla/DefaultEngine.ini` | 基于 CARLA 0.9.15 的 MIT 配置；[版权与许可](../config/carla/LICENSE)、[来源与修改说明](../config/carla/NOTICE) / CARLA-derived MIT configuration with retained notices |
| 权重 / Weights | 按各发布方模型卡获取和使用，不随本项目上传 / Obtain and use under publisher model-card terms; excluded from this project's upload |
| 原生二进制、CARLA、Unreal、地图及网格 / Binaries, simulator, maps and meshes | 分别适用供应方条款，不能从框架许可推定再分发权 / Supplier-specific terms; framework licensing does not establish redistribution rights |

本地 `RoadTailBench-zoo/` 整体不随公开框架分发，公开注册表位于 `config/baselines/`。模型源码与许可证位于 `RoadTailBench-zoo/models/`，修改记录位于本地 `provenance/model_sources/`；版本与下载来源见 [model_sources.json](../config/model_sources.json)。使用或分发第三方部分时保留其 LICENSE、版权、NOTICE 和修改说明。不要用根目录协议替换这些文件。

The entire local `RoadTailBench-zoo/` is excluded from the public framework; public registrations live in `config/baselines/`. Model source and licenses remain in model trees, with modification records in the local provenance directory; source revisions are listed in the linked manifest. Preserve applicable licenses, copyright, notices and modification statements when using or distributing third-party components; do not replace them with the root license.

本地依赖中的编译文件不是通用安装包；安装要求见[安装说明](INSTALLATION.md)。公开传感器图像或视频时，也需遵守所用地图和渲染素材的条款。权重下载与辅助文件见[模型说明](MODELS_AND_WEIGHTS.md)。

Compiled local dependencies are not portable installation packages; see [installation](INSTALLATION.md). Published sensor images/videos also remain subject to the underlying map/rendered-asset terms. See [models and weights](MODELS_AND_WEIGHTS.md) for downloads and auxiliary files.

## Bench2Drive 相关范围 / Bench2Drive-related scope

[Bench2Drive](https://github.com/Thinklab-SJTU/Bench2Drive/blob/0.0.4/LICENSE) 与 [Bench2DriveZoo](https://github.com/Thinklab-SJTU/Bench2DriveZoo/blob/uniad/vad/LICENSE) 源码仓库的顶层许可均为 CC BY-NC-ND 4.0。依其[条款](https://creativecommons.org/licenses/by-nc-nd/4.0/legalcode.en)，非商业使用也不自动允许公开分发构成改编材料的修改版本；需要额外许可或其他适用权利依据。具体文件若有独立许可，应按其范围另行判断。

The top-level source licenses of Bench2Drive and Bench2DriveZoo are CC BY-NC-ND 4.0. Under the linked terms, noncommercial use does not itself authorize sharing modified versions that constitute adapted material; additional permission or another applicable rights basis is required. Independently licensed files require a separate scope assessment.

相关范围不仅是 `models/`：`RoadTailBench-zoo/runtime/uniad_b2d_agent_hqj6sfbb.py`、`vad_b2d_agent_hqj6sfbb.py` 含上游模型适配代码；`provenance/model_sources/*.patch` 可包含上游源码片段；`dependencies/` 和 `roadtailbench_zoo/official_uniad/` 也需各自核查来源及随附声明。这些不随框架源码包分发。

The scope extends beyond `models/`: the UniAD/VAD runtime adapters contain upstream model adaptation code; provenance patches can contain upstream source fragments. Dependency overlays and `roadtailbench_zoo/official_uniad/` also require their own provenance and notice checks. These components are excluded from the framework source bundle.

框架中的 `leaderboard.autoagents`、`srunner` 兼容模块名用于对接模型 API，不代表加载了上游评测器。许可范围以实际代码来源与文件声明为准，不能只根据模块名或文件所在目录判断。模型作者、许可证及必要修改说明必须保留。

Compatibility module names such as `leaderboard.autoagents` and `srunner` connect model APIs and do not imply that upstream evaluators are loaded. Licensing follows actual source provenance and file notices, not module or directory names. Retain model authorship, licenses and required modification notices.

`RoadTailBench-zoo/configs/original_uniad_sensor_contract.json` 的固定标定来源于 MMDetection3D 分发的 nuScenes 测试样本，需另核数据许可与来源；框架包不包含该文件。模型仓库的代码许可不自动覆盖数据集样本。

The fixed calibration in `RoadTailBench-zoo/configs/original_uniad_sensor_contract.json` comes from a nuScenes test fixture distributed with MMDetection3D. Its data terms and provenance require separate assessment, and the framework bundle excludes it. A model repository's code license does not automatically cover dataset samples.

## 历史许可与研究使用 / Historical licensing and research use

Bench2Drive 在 [2024-11-02 的提交](https://github.com/Thinklab-SJTU/Bench2Drive/commit/fd3009a16f551c6d36139c831a4a172f17b74419)中将顶层 Apache-2.0 替换为 CC BY-NC-ND 4.0；[此前版本](https://github.com/Thinklab-SJTU/Bench2Drive/blob/a3a1e76e3490a239bbd69f36d6108bb981e563b5/LICENSE)需按其原有授权和文件范围判断。Apache-2.0 第 2 条的版权授权为不可撤销授权，但不能据此把后来新增代码或 Bench2DriveZoo 的其他版本一并认定为 Apache。引用历史授权时须锁定实际源码版本及对应声明。

Bench2Drive replaced its top-level Apache-2.0 license with CC BY-NC-ND 4.0 in the linked 2024-11-02 commit. Earlier versions require assessment under their original grants and file scope. Apache-2.0 section 2 grants irrevocable copyright permissions; this does not automatically cover later additions or other Bench2DriveZoo versions. Reliance on historical grants requires the actual source revision and corresponding notices.

CC BY-NC-ND 4.0 第 2(a)(1)(B) 条允许为非商业目的制作、复制改编材料，但不允许分享该改编材料。仅发表独立分析、实验数值或原创论文，不等于分发改编源码；论文附带源码、图片、数据和模型时仍分别适用对应条款。引用论文不代替需要的分发授权。

CC BY-NC-ND 4.0 section 2(a)(1)(B) permits producing and reproducing adapted material for noncommercial purposes, but not sharing it. Publishing independent analysis, numerical results or an original paper is distinct from distributing adapted source. Accompanying code, images, datasets and models retain their own terms. Citation is not a substitute for required distribution permission.

## RTB 地图与场景资产 / RTB maps and scene assets

RoadRunner 场景源文件的发布范围为作者创建的道路布局、对象位置、参数及素材引用，不包含 RoadRunner Asset Library 模型、FBX 或纹理。打开场景需要匹配的 RoadRunner 版本和接收方自行取得的素材库；缺失素材引用不代表源文件损坏。场景下载地址尚未发布。

The RoadRunner scene-source distribution is limited to authored road layouts, object placements, parameters and asset references. It excludes RoadRunner Asset Library models, FBX files and textures. Opening scenes requires a compatible RoadRunner release and assets obtained by the recipient. Missing asset references do not imply a corrupt scene file. A scene download URL is not yet published.

CARLA 可运行地图与 RoadRunner 场景源文件是不同交付物。CARLA 自有代码采用 MIT，自有资产采用 CC-BY，Unreal Engine 按其自身条款使用，见 [CARLA 0.9.15 许可说明](https://github.com/carla-simulator/carla/blob/0.9.15/README.md#licenses)。地图包如包含第三方网格、纹理或插件，仍需保留并遵循各自条款；不能将其全部改标为框架 Apache-2.0。

Runnable CARLA maps and RoadRunner scene sources are different deliverables. CARLA-specific code uses MIT, its assets use CC-BY, and Unreal Engine has separate terms, as documented in the linked CARLA release. Any included third-party meshes, textures or plugins retain their own terms and cannot all be relabeled under the framework's Apache-2.0 license.


### CARLA 迁移资产 / Migrated CARLA assets

包含 3D 模型不意味着不能分发。受 CARLA 资产 CC BY 4.0 授权覆盖的网格、纹理等可以复制、修改和分享，包括随 RTB 地图分发；应保留原有作者、版权和许可声明，链接来源及许可，并说明实际修改。保留迁移资源的相对目录和依赖引用是安装要求，不会改变资源许可。正式权利范围见 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/legalcode.en)。

Including 3D models does not itself prevent redistribution. Meshes, textures and other material covered by CARLA's CC BY 4.0 asset grant may be copied, modified and shared, including with RTB maps. Retain supplied creator, copyright and license notices, link the source and license, and identify actual changes. Preserving migrated relative directories and dependency references is an installation requirement, not a change of license. See the linked CC BY 4.0 terms for the grant's scope.

许可按原始来源判断。自行创建的场景布局、CARLA 原生素材、从 RoadRunner 导出的素材、Epic/Marketplace 素材和其他外部素材应分别标明来源。将文件迁移到 CARLA 工程或转换成 `.uasset`，不使其自动获得 CARLA 的许可。RoadRunner scene 源文件与包含其导出网格的 CARLA 地图包也应分别说明范围。具体资产包应包含相应许可、署名和来源清单。

Licensing follows original provenance. Identify authored layouts, CARLA-native content, RoadRunner exports, Epic/Marketplace content and other external assets separately. Migration into a CARLA project or conversion to `.uasset` does not automatically apply CARLA's license. Distinguish RoadRunner scene sources from CARLA map packages containing exported meshes. Each asset package should carry the applicable licenses, attribution and provenance inventory.
