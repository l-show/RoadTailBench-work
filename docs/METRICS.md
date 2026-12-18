# 指标与实验政策 / Metrics and experimental policies

规范实现仅位于 `RoadTailBench/leaderboard/metrics/`，当前机器标识为 `roadtailbench.metrics.v4`。名称相同不代表不同实验政策的结果可直接合并。

The canonical implementation is `RoadTailBench/leaderboard/metrics/`, identified by `roadtailbench.metrics.v4`. Identical metric names do not imply policy compatibility.

## 当前在线运行 / Current online runs

新 native 运行使用 `native_configured_goal.v1`，配置任务终点 XY 容差由 `--goal-tolerance-m` 指定，默认 10 m。到达依据、碰撞、算法越限、终止原因与有效观测应共同读取。普通清理、销毁、异常退出不等于到达成功。算法默认速度/偏离限制为 150 km/h 和 20 m，专家脚本不套用算法越限政策。

New native runs use `native_configured_goal.v1`, with configurable XY arrival tolerance at the task endpoint (default 10 m). Interpret arrival, collisions, algorithm limits, termination and observation validity together. Generic cleanup/destruction/error is not successful arrival. Algorithm limits default to 150 km/h and 20 m; expert scripts retain their separate policy.

| 显示 / Display | 机器字段 / Machine key | 含义 / Meaning |
|---|---|---|
| RC | route_completion | 任务路线完成 / Route completion |
| PA | trajectory_adherence | 参考轨迹一致性 / Trajectory adherence |
| CF | collision_penalty | 车辆/行人碰撞项；环境接触另列 / Vehicle/pedestrian collisions; environment contacts separate |
| DE | driving_efficiency | 驾驶效率 / Driving efficiency |
| PS | proximity_risk | 接近风险 / Proximity risk |
| CO / CS | comfort / control_stability | 舒适性、控制稳定性 / Comfort and control stability |
| EE | energy_efficiency | 能量效率估计 / Estimated energy efficiency |
| HR | long_tail_hazard_response | 对预设隐患区域的覆盖与响应 / Authored hazard coverage and response |
| DS | leaderboard_driving_score | 规范综合驾驶分数 / Canonical composite driving score |

连续能力字段与场景通过率 SP 是不同指标。`tools/metrics_v4.py aggregate` 的历史标签宏平均政策与下述离线场景 SP 不同，应保留其输出版本和配置，不混用。

Continuous capability fields and scenario pass rate (SP) measure different properties. Historical label-macro aggregation in `tools/metrics_v4.py aggregate` differs from the offline scenario SP below; retain output versions/configuration and do not mix them.

## 冻结离线统计 / Frozen offline statistics

`paper_arrival_window_10m.v1` 使用各运行配置任务终点、固定 10 m 容差及首次到达/更早失败截止窗口，同帧失败优先。保留事件帧及无帧事件的推定依据；没有增加严格道路边界判定。该版本包含 4,480 条唯一记录，其中正式 3,780、被引用调试 700。

The frozen offline policy uses each attempt's configured endpoint, fixed 10 m tolerance and a window ending at first arrival or an earlier applicable failure, with same-frame failure taking precedence. Event frames and inferred terminal timing are retained. No new strict road-boundary rule is introduced. It contains 4,480 unique attempts: 3,780 formal and 700 cited debug attempts.

先计算场景内重复均值，再按场景等权汇总；专家单列。主评测为 4,200 条，八对算法比较为 480 条，含已计入主评测的 240 条原始侧记录，不能相加为总样本量。解读历史结果时应使用对应的政策版本。

Average repetitions within each scene before equal-scene aggregation; report experts separately. The main evaluation has 4,200 attempts. The eight-pair algorithm comparison has 480 rows, including 240 baseline attempts already in the main evaluation; these totals are not additive. Preserve historical policy versions.

离线复算见本页 / See offline reproduction below · [结果索引 / Results](../reports/README.md)

## 场景元数据 / Scene metadata

冻结评估选取 100 个基础场景和 8 个隐患修正对照场景，共 108 个；城市、高速、山区、郊区各有 2 个对照场景。网页场景目录与此范围一致。权威工作簿为 `场景元文件Ultra.xlsx`。场景标签用于评估与统计。

The frozen evaluation selects 100 base scenes and 8 hazard-corrected comparison scenes, 108 in total, with two comparison scenes each in urban, highway, mountain and suburban environments. The Web scene catalog uses this same scope. The authored Ultra workbook remains the metadata source. Scenario labels support evaluation and aggregation.

| 字段 / Field | 用途 / Meaning |
|---|---|
| schema_version, scenario_id, town | 格式版本、场景身份、地图 / Schema version, identity and map |
| ego_start, ego_end, ego_spawn | 任务起终点及可选绝对生成姿态 / Task endpoints and optional absolute spawn pose |
| reference_trajectory, reference_trajectory_format | 评分参考轨迹及列格式 / Scoring reference and coordinate format |
| road_speed_limit_kmh | 算法滚动起步速度依据 / Rolling-start road speed |
| ego / ego_role_names | 自车识别条件 / Ego identity matching |
| behavior/hazard labels and regions | 标签统计与隐患评估 / Label statistics and hazard evaluation |

参考轨迹、配置任务终点、脚本清理位置与导航端点不是同一个字段。native 导航配置位于 `config/native_scenes.json`；不再使用旧 XML。评分标签不应自动送入模型作为输入。原始生成器和工作簿保留供核对。

The scoring reference, task endpoint, script cleanup location and navigation endpoints are distinct. Native navigation uses `config/native_scenes.json`, not legacy XML. Evaluation labels must not be implicitly injected into model inputs. Keep the original generator/workbook for verification.

[运行手册 / Manual](USAGE.md) · [指标 / Metrics](METRICS.md)

## 离线统计复现 / Offline statistics reproduction

完整实验归档中的此入口处理已有实验记录，不启动模拟器、不改写原始分数。当前冻结结果位于 `reports/evaluation/arrival_window_10m_20261215/`；旧版本位于 `reports/history/`。

In a complete experiment archive, these commands process existing evidence without a simulator or overwriting original scores. The frozen evaluation lives under `reports/evaluation/arrival_window_10m_20261215/`; older versions are under `reports/history/`.

```bash
# Verify existing numerical results and evidence / 核验现有结果与证据
python3 -B tools/verify_paper_results.py --output reports/evaluation/arrival_window_10m_20261215
# Reproduce into a NEW directory / 复算到新目录
python3 -B tools/recompute_paper_results.py --manifest reports/history/paper_results_20261208/00_共享数据与标准/data/all_runs_nested.jsonl --output /tmp/rtb-recompute --phase baseline --workers 8
python3 -B tools/recompute_paper_results.py --manifest reports/history/paper_results_20261208/00_共享数据与标准/data/all_runs_nested.jsonl --output /tmp/rtb-recompute --phase rescore --workers 8
python3 -B tools/summarize_paper_results.py --output /tmp/rtb-recompute
```

保留 `runs/` 逐次计算、`baseline/` 原窗口复现、`data/` 表格源数据和 `provenance/` 计算证据。历史清单可能含原机器绝对路径；本机原始实验目录未移动。异机复现需按原工作区根映射路径，不能将路径变化当作实验内容变化。

Retain per-attempt computations, baseline reproduction, source tables and calculation provenance. Historical manifests can contain original absolute paths; original attempt directories have not moved on this host. On another host, map the original workspace root without changing experimental evidence.

框架源码包不包含冻结实验归档和离线复算工具；网页可对新运行的结果生成报告。上述历史复算命令需要另行取得完整实验归档。

The framework source bundle excludes frozen experiment archives and offline reproduction tools. Web reports work with newly produced results; the historical reproduction commands above require the complete experiment archive.
