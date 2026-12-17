# TranSimHub 3.0

TranSimHub runs ground traffic, signal controllers, aircraft and V2X communication on a shared simulation clock. Define tasks in YAML, run a policy in Python, and record decisions for offline analysis.

[Examples](examples/README.md) · [中文使用指南](docs/source/interactions.rst) · [Task configuration](examples/config_reference.tshub.yaml)

**TranSimHub Pro** adds 3D rendering. [Contact Traffic-Alpha](https://github.com/Traffic-Alpha/TranSimHub/issues) for evaluation access or commercial licensing.

## License

The [TranSimHub Research License 1.0](LICENSE) permits free noncommercial academic research and teaching with newly licensed code. Commercial use of that code requires written permission. Previously released Apache 2.0 material retains its original permissions. Third-party components retain their own terms.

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
