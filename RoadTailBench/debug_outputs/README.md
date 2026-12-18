# 试运行与诊断输出 / Trial and diagnostic outputs

本目录用于保存模型接入验证、场景试运行和故障诊断记录，与正式评测输出分开。

This directory stores model-integration trials, scene checks and diagnostic runs separately from formal evaluation outputs.

仓库仅保留本说明，不包含已有批量结果、图片、视频、逐帧日志或任务状态文件。运行评测后，程序会在本地创建模型、批次和场景对应的输出目录。

Only this guide is distributed. Existing batch results, images, videos, per-frame logs and task state files are not included. Evaluation creates local output directories for the selected models, batches and scenes.

先检查每次尝试的 `exit.json` 与 `leaderboard_run_summary.json`，再读取存在的 `leaderboard_metrics.json` 和逐帧日志。退出失败或无有效观测的记录不能仅凭输出目录存在就判为有效完成。

Inspect each attempt's `exit.json` and `leaderboard_run_summary.json` before reading available `leaderboard_metrics.json` files and frame logs. A directory alone does not establish valid completion, especially after execution failures or missing observations.

调试或中断记录不能直接计入正式评测汇总；如某项离线统计引用了特定记录，应同时说明选择范围与统计政策。

Diagnostic or interrupted runs are not automatically part of formal aggregates. Any offline analysis using selected records must document its selection and statistical policy.

运行和结果查看方式见[网页使用指南](../../docs/USAGE.md)，指标定义见[指标说明](../../docs/METRICS.md)。

See the [Web usage guide](../../docs/USAGE.md) for running and viewing results, and the [metric guide](../../docs/METRICS.md) for score definitions.
