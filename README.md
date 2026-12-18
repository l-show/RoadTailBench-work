# RoadTailBench

<p><a href="README.md"><kbd>EN</kbd></a> <a href="README.zh-CN.md"><kbd>中文 / ZH</kbd></a></p>

**[Open the interactive project website](https://l-show.github.io/RoadTailBench-work/RoadTailBench_Intro/?lang=en)** · [中文网页](https://l-show.github.io/RoadTailBench-work/RoadTailBench_Intro/?lang=zh)

An autonomous driving benchmark for long-tail road risks in CARLA, with a Web console, custom model integration and common evaluation metrics. The benchmark comprises **100 base scenarios and 8 ablation scenarios**. The authored-script expert evaluator is reported separately from the six neural models.

## What is available

| Component | Current availability |
|---|---|
| Interactive introduction, scenario atlas and frozen result tables | Available on the website and in [`RoadTailBench_Intro/`](RoadTailBench_Intro/) |
| Web/runtime source, configuration templates, environment references and custom model interface | Included in the directories below |
| Core scenes, metadata and canonical metrics in `RoadTailBench/` | Included: authored scenes, reference routes, metadata, metric implementations and supporting tools |
| Six-model source copies, specific adapters, weights and dependency overlays | Not distributed; [`RoadTailBench-zoo/`](RoadTailBench-zoo/) contains only layout placeholders and acquisition guidance |
| RTB maps and RoadRunner scene files | Separate resources; download locations have not yet been published |

The evaluation core and Web console are included. Running simulations requires CARLA, the RTB maps and a configured driving model. Maps and the six-model deployment are obtained separately. The introduction website works independently of the simulator.

[Installation](docs/INSTALLATION.md) · [Web usage](docs/USAGE.md) · [Model interface](docs/MODEL_ADAPTERS.md) · [Model downloads](docs/MODELS_AND_WEIGHTS.md) · [Metrics](docs/METRICS.md) · [Licensing](docs/LICENSES.md)

## Where to find things

| Path | Purpose |
|---|---|
| [`RoadTailBench_Intro/`](RoadTailBench_Intro/) | Standalone EN/ZH introduction website; no simulator required |
| [`rtb_web/`](rtb_web/) | Local evaluation console, persistent task queue and result views |
| [`rtb_native/`](rtb_native/) | Simulator execution, sensors and generic model interface |
| [`RoadTailBench/`](RoadTailBench/) | Core scenes, reference routes, metadata, scoring and supporting tools |
| [`RoadTailBench-zoo/`](RoadTailBench-zoo/) | Reserved external model, adapter, dependency and checkpoint locations |
| [`config/`](config/) | Host configuration example, baseline registrations and source/download manifest |
| [`environments/`](environments/) | Web environment and separate baseline environment/version references |
| [`examples/custom_model/`](examples/custom_model/) | Minimal model adapter, policy configuration and registration example |
| [`tools/`](tools/) | Web launcher, environment checks and reporting utilities |
| [`tests/`](tests/) | Automated regression checks for the framework and Web console |
| [`docs/`](docs/) | Bilingual setup, usage, model interface, metric and license guides |
| [`reports/`](reports/) | Result documentation; raw experiment archives are not distributed |
| [`rtb.py`](rtb.py), [`rtb_batch.py`](rtb_batch.py), [`rtb_resources.py`](rtb_resources.py) | Optional CLI entry, batch execution and resource coordination |

## Open the introduction website

Use the website link above and the **EN / ZH** buttons to switch language. The atlas displays the 108 scenario definitions and reference geometry; result tables describe a frozen evaluation, not a live leaderboard. It does not start CARLA or connect to a local test queue.

To view it locally, run from the repository root:

```bash
python3 -m http.server 18765 --bind 127.0.0.1 --directory RoadTailBench_Intro
```

Open `http://127.0.0.1:18765/`. The site has no Node.js build or external JavaScript dependency.

## Set up Web evaluation

**Obtain the RTB maps and configure a model before running evaluation.** Use Linux x86-64, compatible NVIDIA drivers, CARLA 0.9.15 and the matching UE 4.26 project. Each evaluated model runs in its own environment.

```bash
git clone https://github.com/l-show/RoadTailBench-work.git
cd RoadTailBench-work
conda env create -f environments/web.yml
conda activate rtb_web
cp -n config/system.example.json config/system.json
```

Edit `config/system.json` with actual `conda_root`, `carla_root`, `ue_editor`, `carla_project` and `boot_map` paths. The model interpreter is resolved from `conda_root/envs/<conda_env>/`. The Web environment does not contain the driving models.

After configuring the maps and at least one model adapter:

```bash
python -B rtb.py check --model my_model
python -B tools/rtb_web.py --port 8767
```

Open `http://127.0.0.1:8767`. Select a model, GPU, scenarios and repetition count. First validate a complete attempt in the debug queue, then submit formal runs. The queue starts paused and must be started explicitly. View runs and export reports in the results page. Keep each model's sensor and control settings consistent across comparisons.

`check` validates imports and declared assets; it does not run model inference or prove that a full route can finish. Details: [installation](docs/INSTALLATION.md) and [Web workflow](docs/USAGE.md).

## Connect your own model

A custom integration uses the public interface and does not require the six-model adapters. It uses the included evaluation core and requires the simulator and RTB maps.

1. Prepare a separate model environment, its dependencies and weights. Match Python, Torch, CUDA and custom operators to the model publisher's requirements.
2. Implement [`examples/custom_model/agent.py`](examples/custom_model/agent.py), based on [`ModelAgent`](rtb_native/model_api.py). The example is a skeleton, not a working driving policy.
3. Register the adapter:

```bash
mkdir -p config/models
cp -n examples/custom_model/registration.json config/models/my_model.json
```

Set `constructor` to `rtb`; configure `conda_env`, `entry_file`, `agent_config`, `python_paths` and `required_assets`. `${WORKSPACE}` expands to the repository root. Use a new model ID, without reusing a baseline ID or `expert_replay`. Restart the Web service after adding a registration.

| Method | Required behavior |
|---|---|
| `get_entry_point()` | Return the adapter class name |
| `setup(config)` | Read configuration, load weights and initialize the model |
| `sensors()` | Declare the actual sensors and unique sensor IDs |
| `run_step(input_data, timestamp)` | Return `carla.VehicleControl` from synchronized observations |
| `destroy()` | Release model resources |

Observations use `{sensor_id: (frame_number, value)}`. RGB cameras deliver BGRA `uint8` arrays of shape `H×W×4`. Trajectory policies must convert predictions into throttle, brake and steering within the adapter. Models must not tick the simulation world. See [the full model API](docs/MODEL_ADAPTERS.md) for navigation, coordinates, timing and lifecycle rules.

## Six-model acquisition and permissions

The references are **TransFuser++, SparseDriveV2, LMDrive, UniAD-b2d, VAD-b2d and a local CARLA adaptation of original UniAD**. The last uses nuScenes weights, idealized localization and an external controller; it is not an official UniAD CARLA closed-loop result.

The model implementations and specific adapters are omitted because their components have separate licensing and redistribution conditions. To obtain required components or permission for restricted adaptations, **contact the respective authors through their official project repositories**, listed in the [zoo guide](RoadTailBench-zoo/README.md) and [model download guide](docs/MODELS_AND_WEIGHTS.md). Material already offered under a suitable license can be obtained under those terms; not every model has the same restrictions. An upstream author may not provide RoadTailBench's local adapter, so an independently implemented adapter may still be needed.

[`config/baselines/`](config/baselines/) records the existing baseline setup; entries do not install the models. [`config/model_sources.json`](config/model_sources.json) lists sources and weight locations. Environment snapshots are version references, not one-command reconstruction packages: private overlays, patches and compiled operators are not included. Follow upstream build instructions and validate operators in the selected model environment. See [environment details](docs/INSTALLATION.md).

## Maps and licensing

RTB scenarios depend on custom RTB maps; default CARLA Town maps are not substitutes. RoadRunner scene sources and CARLA map assets are separate resources, with download locations pending. Their original asset terms remain applicable.

Project-owned material uses [Apache-2.0](LICENSE), with attribution and scope in [NOTICE](NOTICE). Third-party models, dependencies, weights and assets retain their own licenses. The root license does not relicense them. See [component licensing](docs/LICENSES.md).

## Evaluation outputs

[`RoadTailBench/outputs/`](RoadTailBench/outputs/) stores formal evaluation runs; [`RoadTailBench/debug_outputs/`](RoadTailBench/debug_outputs/) stores trial runs and diagnostics. Both directories contain only a usage note in this repository. Runs create their own files locally; the existing batch archives, images, videos and per-frame logs are not distributed. The introduction site retains the published aggregate result snapshot.

## Release notes

**2026-12-18** — Released the evaluation core, including 100 base scenes, 8 ablation variants, metadata, scoring and supporting tools. Added output-directory guides and completed the Web setup and custom-model documentation. Published the bilingual introduction site. Model implementations, specific adapters, weights and map assets remain separate resources.
