# TranSimHub 3.0

TranSimHub runs ground traffic, signal controllers, aircraft and V2X communication on a shared simulation clock. Define tasks in YAML, run a policy in Python, and record decisions for offline analysis.

[Examples](examples/README.md) · [中文使用指南](docs/source/interactions.rst) · [Task configuration](examples/config_reference.tshub.yaml)

## License / 许可协议

> **All TranSimHub Pro content requires a separate paid license.** You must obtain prior written authorization from the rights holders for any use, including trials, evaluation, academic research and teaching. **Unauthorized use or use beyond the scope of authorization is strictly prohibited. The rights holders will hold violators accountable.**
>
> **TranSimHub Pro 的全部内容均须单独付费授权。** 任何使用均须事先取得权利人的书面许可，包括试用、评估、学术研究和教学。**严禁未经授权或超出授权范围使用，违者必究。**

The [TranSimHub Research License 1.0](LICENSE) permits free use of covered **Community** materials for noncommercial academic research and teaching. Commercial use requires a separate written license. Neither permission grants access to or use of Pro content. Third-party terms remain in effect.

[TranSimHub 研究许可协议 1.0](LICENSE) 允许免费使用本协议涵盖的**社区版**内容开展非商业性学术研究和教学。商业用途须另行取得书面许可。上述社区版许可均不授予访问或使用 Pro 版内容的权利。第三方组件遵循各自的许可条款。

[Contact Traffic-Alpha for licensing / 联系 Traffic-Alpha 申请授权](https://github.com/Traffic-Alpha/TranSimHub/issues)

## Installation

Use Python 3.12. From the repository root, install the library and SUMO.

```sh
python -m pip install -e .
```

The [sample scenes](examples/sample_scenes/README.md) include the networks and routes for a single junction and a Berlin district. Run the examples from the repository root.

## Run a task from one YAML file

Each task selects its own traffic demand through `ground.config`. Paths are relative to the file that declares them. A [task file](examples/sim/traffic_light/decision_timing.tshub.yaml) can also set timing, modules, aircraft, events and recording.

```python
from tshub import TSHub

with TSHub("examples/sim/traffic_light/decision_timing.tshub.yaml") as control:
    obs, info = control.reset()
    while not info["done"]:
        obs, info = control.step()
```

## Record an air-ground task

```python
from tshub import AircraftConfig, Recorder, Scenario, TSHub
from tshub.data import EpisodeReader

scenario = Scenario.load("examples/sample_scenes/single_junction/scene.tshub.yaml")
recorder = Recorder("outputs", metadata={"source": "example"})
with TSHub(
    scenario, traffic_light=True, lane=True,
    aircraft={"observer": AircraftConfig(position=(100, 100, 60))},
    recorder=recorder, end_time=30,
) as signal_control:
    state, info = signal_control.reset(seed=42)
    while not info["done"]:
        commands = {key: 1 for key in info["ready"]["traffic_light"]}
        state, info = signal_control.step({"traffic_light": commands})

for before, after in EpisodeReader(recorder.directory).transitions():
    if after["accepted"]:
        print(before["time_s"], after["accepted"], after["time_s"])
```

Use the [human demonstration](examples/data/recording/signal_demonstration.py) to record decisions and the [dataset exporter](examples/data/recording/read_transitions.py) to extract training samples. The [closed-loop example](examples/sim/traffic_light/closed_loop.py) runs an external policy on the same junction. Training, rewards and task-specific termination belong to the wrapper.

| Package | Responsibility |
| --- | --- |
| `scenario` | Static road geometry and topology, demand, detectors, event definitions |
| `sim` | Clock, live lane and edge conditions, aircraft, vehicles, people, signals, events and V2X |
| `data` | Record interactions, read decisions and analyze traffic statistics |

## Development

```sh
python -m pip install -e ".[dev]"
python -m pytest
ruff check tshub tests examples
pyright
sphinx-build -b html docs/source docs/build/html
python -m build
```

## Citation

If you use TranSimHub in your research, please cite our paper ([arXiv:2510.15365](https://arxiv.org/abs/2510.15365)):

```bibtex
@article{wang2025transimhub,
  title={TranSimHub: A Unified Air-Ground Simulation Platform for Multi-Modal Perception and Decision-Making},
  author={Wang, Maonan and Chen, Yirong and Cai, Yuxin and Pang, Aoyu and Xie, Yuejiao and Ma, Zian and Xu, Chengcheng and Jiang, Kemou and Wang, Ding and Roullet, Laurent and others},
  journal={arXiv preprint arXiv:2510.15365},
  year={2025}
}
```
