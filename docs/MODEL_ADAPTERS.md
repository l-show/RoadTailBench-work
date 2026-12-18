# 接入其他模型 / Integrating other models

> 当前公开版本的 `RoadTailBench/` 仅保留目录结构，核心指标、场景和地图尚未提供。下述评测操作以补齐这些资源为前提；当前可独立使用的是[介绍网站](https://l-show.github.io/RoadTailBench-work/RoadTailBench_Intro/)。
>
> The public `RoadTailBench/` directory currently contains placeholders only; core metrics, scenes and maps are not supplied. Evaluation instructions below require those resources. The [introduction website](https://l-show.github.io/RoadTailBench-work/RoadTailBench_Intro/?lang=en) works independently.

自定义模型使用独立 Conda 环境和 Python 入口，可加入同一个 Web 队列。接口示例位于 `examples/custom_model/`；它是需要实现模型加载与推理的骨架，不是可报告成绩的驾驶模型。现有六模型仍使用各自专用桥接。

Custom models use an isolated Conda environment and a Python entry point, and appear in the same Web queue. `examples/custom_model/` provides a skeleton requiring model loading and inference implementation; it is not an evaluated driving baseline. The six existing integrations retain their specific bridges.

## 注册 / Registration

1. 按模型要求创建 Conda 环境，安装 CARLA 0.9.15、NumPy、NetworkX、场景所需 pandas 和模型依赖。环境必须位于 `config/system.json` 的 `conda_root/envs/` 下。 / Create the model's Conda environment with CARLA 0.9.15, NumPy, NetworkX, pandas for scene scripts and its own dependencies, under the configured `conda_root/envs/`.
2. 复制 `examples/custom_model/registration.json` 到 `config/models/my_model.json`，修改名称、环境、入口、配置和必需资产。文件名 `my_model` 是模型 ID；不得重复六模型 ID 或 `expert_replay`。 / Copy the registration into `config/models/my_model.json` and set its label, environment, entry, config and required assets. The filename is its model ID; existing IDs and `expert_replay` are reserved.
3. 实现 `agent.py`，将额外源码目录加入 `python_paths`。路径支持 `${WORKSPACE}` 展开；相对路径从项目根目录解析。 / Implement the agent and declare additional source directories in `python_paths`. `${WORKSPACE}` expands to the project root; relative paths resolve from that root.
4. 执行入口与资产检查，重启 Web 服务后选择新模型。新注册不会自动加入正在运行的 Web 进程。 / Check the entry and assets, then restart the Web service to select the model. Registrations are not hot-reloaded.

```bash
mkdir -p config/models
cp examples/custom_model/registration.json config/models/my_model.json
# 修改配置并实现模型后 / After configuring and implementing the model
python3 -B rtb.py check --model my_model
python3 -B tools/rtb_web.py --port 8767
```

| 字段 / Field | 含义 / Meaning |
|---|---|
| `constructor` | 设为 `rtb`，使用独立接口 / Set to `rtb` for the direct interface |
| `entry_file` | 导出 `get_entry_point()` 的 Python 文件 / Python file exporting `get_entry_point()` |
| `conda_env` | 模型解释器所在环境 / Environment containing the model interpreter |
| `agent_config` | 原样传给 `setup()` 的配置字符串 / Config string passed unchanged to `setup()` |
| `python_paths` | 显式依赖目录；工作进程不执行环境 `.pth` 钩子 / Explicit source directories; workers do not execute environment `.pth` hooks |
| `required_assets` | 预检必须存在的文件或目录；空列表不检查权重 / Assets whose existence preflight verifies; an empty list does not check weights |
| `ego_blueprint` | CARLA 自车蓝图 / CARLA ego blueprint |
| `sensor_timeout_s` | 传感器等待配置，运行器目前使用至少 30 秒等待 / Sensor wait setting; runtime currently waits at least 30 seconds |

## 生命周期 / Lifecycle

入口函数返回类名字符串；类继承 `rtb_native.model_api.ModelAgent`。运行器构造 `Agent(host, port)`，先调用 `set_global_plan(gps_plan, world_plan)`，再调用 `setup(agent_config)`，之后按 `sensors()` 创建传感器并调用 `run_step(input_data, timestamp)`。结束时调用 `destroy()` 释放模型资源。

The entry function returns the class name. Subclass `rtb_native.model_api.ModelAgent`. The runner constructs `Agent(host, port)`, calls `set_global_plan(gps_plan, world_plan)` before `setup(agent_config)`, creates the declared sensors, and invokes `run_step(input_data, timestamp)`. `destroy()` releases model resources at completion.

默认基类将导航计划按 50 m 及转向变化抽样；如模型需要完整计划，可覆盖 `set_global_plan` 并保存收到的两个列表。导航计划不等于评分参考轨迹。时间戳为仿真经过秒数，若模型需要从零计时，可记录首次调用时间。世界步长为 0.05 秒；低频模型可在适配器中保存上次控制，但应声明推理频率。

The base class samples plans at 50 m intervals and command changes. Override `set_global_plan` to retain both complete input lists when required. Navigation plans are distinct from scoring references. Timestamps are elapsed simulation seconds; store the first timestamp for a zero-based model clock. Physics steps are 0.05 seconds; lower-frequency policies can hold their previous control but should declare their inference cadence.

## 输入与输出 / Inputs and outputs

输入格式为 `{sensor_id: (frame_number, value)}`，同次调用使用同一帧。传感器 ID 必须唯一，位置单位米、角度单位度，相对自车坐标遵循 CARLA。相机图像不是预先归一化的 RGB，转换由模型适配器完成。

Inputs have the form `{sensor_id: (frame_number, value)}` with synchronized frame IDs. IDs must be unique. Positions are meters and angles degrees in CARLA's ego-relative coordinates. Camera images are not normalized RGB tensors; the adapter performs preprocessing.

| 类型 / Type | 数据 / Data |
|---|---|
| `sensor.camera.rgb` | H×W×4、uint8、BGRA |
| `sensor.lidar.ray_cast` | N×4、float32、x/y/z/intensity |
| `sensor.other.radar` | N×4、float32、解析后的列顺序为 depth/altitude/azimuth/velocity / decoded column order |
| `sensor.other.gnss` | latitude/longitude/altitude |
| `sensor.other.imu` | acceleration xyz、gyroscope xyz、compass |
| `sensor.speedometer` | `{"speed": signed_forward_speed_m_s}` |
| `sensor.opendrive_map` | `{"opendrive": OpenDRIVE_XML}` |

相机声明 `width/height/fov`；其他传感器使用框架固定采集配置，任意新增传感器属性不会自动生效。当前接口不支持远程 HTTP 推理注册、动态传感器变化或直接输出轨迹；轨迹模型需在自己的适配器内转成控制量。

Cameras declare `width/height/fov`. Other sensors use the framework's fixed acquisition profiles; arbitrary additional attributes are not automatically applied. Remote HTTP inference registration, dynamic sensor changes and direct trajectory outputs are not provided. Trajectory models must convert their predictions to controls inside their adapters.

返回 `carla.VehicleControl`，`throttle/brake ∈ [0,1]`、`steer ∈ [-1,1]`，数值必须有限。模型不得自行 tick 世界或修改评分、背景车辆和场景终点。预检不会调用 `setup` 或执行推理；通过预检后，仍需在 Web 调试队列验证实际输入、延迟与控制，再进行正式测试。

Return a finite `carla.VehicleControl` with throttle/brake in [0,1] and steer in [-1,1]. Models must not tick the world or alter scoring, background actors or task endpoints. Preflight does not call setup or inference; validate actual inputs, latency and controls in the Web debug queue before formal evaluation.

旧 `roadtailbench_zoo/protocol` 和占位 adapter 不用于此接口。模型源码、权重及衍生适配器各自适用的许可见[许可说明](LICENSES.md)。

The older generic zoo protocol and placeholder adapters are not used by this interface. See [licenses](LICENSES.md) for model source, weights and derived adapters.
