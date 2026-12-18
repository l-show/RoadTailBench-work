# RoadTailBench

**面向 CARLA 长尾道路风险场景的自动驾驶测试基准，支持网页操作、自定义模型接入和统一指标评测。**

**An autonomous driving benchmark for long-tail road risks in CARLA, with a Web console, custom model integration and common evaluation metrics.**

## 当前提供内容 / Current availability

本仓库当前提供项目介绍、许可声明与目录结构。子目录中的 `.gitkeep` 仅用于保留目录；评测源码、配置、环境清单、使用文档和地图资源尚未随本次目录结构发布提供，当前内容不能直接运行评测。

This repository currently provides the project overview, license notices and directory structure. Files named `.gitkeep` preserve otherwise empty directories. Evaluation source code, configurations, environment manifests, usage guides and map resources are not included in this structure-only release; the current contents cannot run evaluations.

## 项目介绍 / Overview

RoadTailBench 包含 100 个基础场景和 8 个消融场景（E 变体），共 108 个场景。评测使用已有模型进行推理，不要求重新训练；独立专家脚本评测器与神经模型分开统计。

RoadTailBench comprises 100 base scenarios and eight ablation scenarios (E variants), for 108 scenarios in total. Evaluation uses existing models without requiring retraining. The authored-script expert evaluator is reported separately from neural models.

8 个消融场景 / Eight ablation scenarios: `RTB002E`、`RTB007E`、`RTB026E`、`RTB034E`、`RTB071E`、`RTB082E`、`RTB085E`、`RTB099E`。

评测主要通过网页完成：选择模型与场景、安排测试队列、查看运行状态，并分析或导出结果。运行需要匹配的 CARLA 安装、RTB 自定义地图，以及被测模型各自的环境、权重和适配器。

The primary workflow uses the Web console to select models and scenarios, schedule evaluations, monitor runs, and inspect or export results. Running evaluations requires a compatible CARLA installation, RTB custom maps, and each evaluated model's environment, weights and adapter.

## 自定义模型 / Custom models

模型通过通用接口声明传感器、接收同步观测并返回车辆控制。接入者需要准备自己的模型环境、权重与适配器，再通过注册配置加入网页测试。目录中的接口实现、接入示例及具体使用说明尚未发布。

Models integrate through a generic interface that declares sensors, receives synchronized observations and returns vehicle controls. Integrators supply their own model environment, weights and adapter, then register the model for Web evaluation. The interface implementation, examples and detailed instructions are not yet included here.

六个参考模型为 TransFuser++、SparseDriveV2、LMDrive、UniAD-b2d、VAD-b2d 和原版 UniAD 的本地 CARLA 适配。模型源码副本、专用适配器、权重和本地依赖覆盖包不随本仓库分发。原版 UniAD 的本地适配不代表官方 CARLA 闭环结果。

The six reference models are TransFuser++, SparseDriveV2, LMDrive, UniAD-b2d, VAD-b2d and a local CARLA adaptation of original UniAD. Model source copies, specific adapters, weights and local dependency overlays are not distributed with this repository. The local original-UniAD adaptation does not represent official CARLA closed-loop results.

## 项目结构 / Project layout

下表说明各目录在项目中的用途；当前子目录仅为占位。

The table describes each directory's role in the project; subdirectories currently contain placeholders only.

| 路径 / Path | 用途 / Purpose |
|---|---|
| `RoadTailBench/` | 场景、参考轨迹、元数据与规范评分 / Scenarios, reference routes, metadata and canonical scoring |
| `rtb_web/` | 网页控制台、队列与结果界面 / Web console, queues and result views |
| `rtb_native/` | 模拟器交互、模型接口与评测执行 / Simulator interaction, model interface and evaluation runtime |
| `config/` | 配置模板与模型注册信息 / Configuration templates and model registrations |
| `environments/` | 环境清单与版本参考 / Environment manifests and version references |
| `examples/` | 自定义模型接入示例 / Custom model integration examples |
| `tools/` | 启动、检查与结果处理工具 / Launch, validation and result utilities |
| `tests/` | 框架自动化回归检查，普通网页使用无需执行 / Framework regression checks, optional for ordinary Web use |
| `docs/` | 双语安装、使用、模型接口、指标与许可说明 / Bilingual installation, usage, model API, metric and licensing guides |
| `RoadTailBench_Intro/` | 项目介绍网站 / Project introduction website |
| `reports/` | 实验统计说明 / Evaluation result documentation |

## 许可与资源 / License and resources

RoadTailBench 自有内容采用 [Apache-2.0](LICENSE)，归属与范围声明见 [NOTICE](NOTICE)。第三方模型、依赖、权重和地图资产保留各自许可，不由本仓库重新授权。

Project-owned RoadTailBench material uses [Apache-2.0](LICENSE); see [NOTICE](NOTICE) for attribution and scope. Third-party models, dependencies, weights and map assets retain their own terms and are not relicensed by this repository.

RoadRunner 场景文件与 CARLA 地图资产不包含在本次发布中，获取地址待公布。

RoadRunner scene files and CARLA map assets are not included in this release. Download locations have not yet been published.
