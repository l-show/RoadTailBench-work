# 场景与评测核心 / Scenarios and evaluation core

本目录包含 RoadTailBench 的场景定义、任务元数据、参考轨迹及评分实现。日常测试从项目根目录启动 [Web 控制台](../docs/USAGE.md)，模型通过[通用接口](../docs/MODEL_ADAPTERS.md)接入。

This directory contains RoadTailBench scene definitions, task metadata, reference routes and scoring. Start the [Web console](../docs/USAGE.md) from the repository root and connect models through the [public interface](../docs/MODEL_ADAPTERS.md).

| 路径 / Path | 用途 / Purpose |
|---|---|
| `scenarios/` | 100 个基础场景及场景表 / 100 base scenarios and the scenario workbook |
| `scene_ego/` | 作者控制的自车与场景执行脚本，包含 8 个消融变体 / Authored ego and scene scripts, including 8 ablation variants |
| `agent_ego/` | 外部模型控制自车时使用的场景脚本 / Scene scripts for externally controlled ego vehicles |
| `metadata/` | 108 个场景的任务、参考轨迹、隐患和标签 / Tasks, reference routes, hazards and labels for 108 scenes |
| `leaderboard/metrics/` | 规范评分与完成判定 / Canonical scoring and completion policies |
| `leaderboard/core/`、`runtime/`、`cli/`、`scenarios/` | `leaderboard/` 内的数据读写、记录、离线工具与场景发现 / Data I/O, recording, offline tools and discovery within `leaderboard/` |
| `scripts/` | 元数据生成、场景变体同步和模拟器辅助工具 / Metadata generation, variant synchronization and simulator helpers |
| `tests/` | 自动化回归检查 / Automated regression checks |
| [`outputs/`](outputs/) | 正式评测输出，仓库仅保留说明 / Formal outputs; guide only in the repository |
| [`debug_outputs/`](debug_outputs/) | 试运行与诊断输出，仓库仅保留说明 / Trial and diagnostic outputs; guide only in the repository |

`run_leaderboard.py` 等入口和 `leaderboard/cli/` 保留独立场景运行与离线处理工具。网页评测和模型接入统一使用项目根目录的 `rtb.py` 与 `tools/rtb_web.py`，其参数见[使用指南](../docs/USAGE.md)。

The `run_leaderboard.py` entry points and `leaderboard/cli/` provide standalone scene and offline processing tools. Web evaluation and model integration use the root `rtb.py` and `tools/rtb_web.py`; see the [usage guide](../docs/USAGE.md) for their options.

场景脚本引用 RTB 地图和 CARLA 资产，不包含模型、纹理或地图二进制。地图和驾驶模型须单独取得并配置。自有代码采用 [Apache-2.0](LICENSE)，范围见 [NOTICE](NOTICE)。

Scene scripts reference RTB maps and CARLA assets; they do not bundle meshes, textures or map binaries. Obtain and configure maps and driving models separately. Project-owned code uses [Apache-2.0](LICENSE); see [NOTICE](NOTICE) for scope.
