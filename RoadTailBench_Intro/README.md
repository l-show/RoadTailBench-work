# RoadTailBench 介绍网站 / Introduction website

**[在线中文网站 / Chinese site](https://l-show.github.io/RoadTailBench-work/RoadTailBench_Intro/?lang=zh)** · **[English site / 英文网站](https://l-show.github.io/RoadTailBench-work/RoadTailBench_Intro/?lang=en)** · [项目仓库 / Repository](https://github.com/l-show/RoadTailBench-work)

网站提供 108 个场景的筛选与参考轨迹、六模型介绍、冻结结果表和命令生成。它是静态介绍，不启动 CARLA，也不连接本地评测队列。当前仓库的核心 `RoadTailBench/` 与模型 zoo 仅提供目录占位；生成的评测命令需要完整核心、地图和模型环境才能执行。

The static introduction provides a 108-scene atlas and reference routes, six model profiles, frozen result tables and a command builder. It does not launch CARLA or connect to a local evaluation queue. The current repository's `RoadTailBench/` core and model zoo contain placeholders; generated evaluation commands require the complete core, maps and model environments.

## 语言 / Languages

点击顶部 **EN / ZH** 按钮切换。`?lang=en` 与 `?lang=zh` 可直接选择语言；没有参数时沿用浏览器保存的选择。切换保留当前筛选、模型、场景和命令参数。

Use the **EN / ZH** buttons. Links with `?lang=en` or `?lang=zh` select a language directly; otherwise the saved browser preference is used. Switching preserves filters, models, scenes and command parameters.

## 本地查看 / Local preview

在项目根目录运行以下命令，并打开 `http://127.0.0.1:18765/`。无需 Node.js 或模拟器。

Run this from the repository root and open the URL above. No Node.js or simulator is required.

```bash
python3 -m http.server 18765 --bind 127.0.0.1 --directory RoadTailBench_Intro
```

保留同目录的 `index.html`、`styles.css`、`app.js` 和 `data.js`；网页还附有自身的 `LICENSE` 与 `NOTICE`。不要只复制 HTML 文件。

Keep `index.html`, `styles.css`, `app.js` and `data.js` together, with the site's `LICENSE` and `NOTICE`. Copying HTML alone is insufficient.

## GitHub Pages

本站从 `l-show/RoadTailBench-work` 的 `gh-pages` 分支根目录发布，网站文件保留在 `RoadTailBench_Intro/` 子目录中。仓库首页链接直接进入该路径。该发布分支仅包含网站文件；框架源码、模型和实验目录不作为网站资源发布。

The site is published from the root of the `gh-pages` branch in `l-show/RoadTailBench-work`, preserving the `RoadTailBench_Intro/` subdirectory. The repository README links directly to it. The publishing branch contains only website files, not framework source, models or experiment directories.

## 数据与范围 / Data and scope

场景范围为 100 个基础场景和 8 个消融场景。消融场景为 `RTB002E`、`RTB007E`、`RTB026E`、`RTB034E`、`RTB071E`、`RTB082E`、`RTB085E`、`RTB099E`。

The atlas contains 100 base scenes and the eight ablation scenes listed above.

`data.js` 为静态快照，包含相对来源路径与校验值；对应原始数据文件不全部随本次部分源码发布提供。SVG 来自参考 XY 几何，不是实测轨迹或地图图片。主表为 100 个基础场景 × 6 次 × 7 个评测器，共 4,200 条；完整 4,480 条记录与成对比较有重叠，专家参照单独展示。

`data.js` is a static snapshot with relative source paths and checksums; not all underlying source data are included in this partial release. SVGs represent reference XY geometry, not recorded trajectories or map images. The main table covers 4,200 records (100 base scenes × 6 repetitions × 7 evaluators). The complete 4,480-record set overlaps with paired comparisons; the expert reference is displayed separately.

## 许可 / License

网站仅使用项目元数据生成的 SVG、CSS 与系统字体；不含第三方图片、图标包、模型标志或远程脚本。网站自有代码使用 Apache-2.0，保留 [LICENSE](LICENSE) 与 [NOTICE](NOTICE)。模型、权重、地图和二进制不在网站中，其各自许可另行适用。

The site uses metadata-derived SVGs, CSS and system fonts, without third-party photos, icon packs, model logos or remote scripts. Its own code uses Apache-2.0; retain [LICENSE](LICENSE) and [NOTICE](NOTICE). Model code, weights, maps and binaries are not included and retain their own terms.
