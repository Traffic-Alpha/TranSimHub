# 共用的示例场景

每个场景都提供普通版和事件版。两份配置都开启车辆观测，唯一区别是事件版多了一段 `events`。对照实验请使用相同的随机种子。

| 场景 | 无事件 | 有事件 | 第 10 秒插入的事件 |
| --- | --- | --- | --- |
| 单路口 | [普通版](single_junction/scene.tshub.yaml) | [故障版](single_junction/scene_with_events.tshub.yaml) | 车辆故障，车道 `gsndj_s4_2`，位置 120 米，持续 20 秒 |
| 柏林 | [普通版](osm_berlin/scene.tshub.yaml) | [施工版](osm_berlin/scene_with_events.tshub.yaml) | 道路施工，车道 `-1105574288#1_0`，位置 120 米，持续 30 秒 |

在仓库根目录运行下面的代码，查看第 15 秒的车辆 ID。改用同目录的 `scene.tshub.yaml` 即可运行普通版。

```python
from tshub import TSHub

with TSHub("examples/sample_scenes/single_junction/scene_with_events.tshub.yaml") as monitoring:
    obs, info = monitoring.reset(seed=42)
    while info["time"] < 15:
        obs, info = monitoring.step()
    print(list(obs["vehicle"]))
```

## 自定义场景

[完整配置参考](../config_reference.tshub.yaml) 包含各模块的可选参数。复制到别的目录时，请按新文件的位置调整相对路径。

将 `scene.tshub.yaml` 放在自己的交通配置旁边。纯仿真只需填写 `version`、`name` 和 `ground.config`。

```yaml
version: "3.0"
name: single_junction
ground:
  config: single_junction.sumocfg

```

YAML 中的相对路径以该文件所在目录为准。`.sumocfg` 中的路网、交通需求和检测器路径以 `.sumocfg` 所在目录为准。
每个任务使用独立 YAML，在 `ground.config` 中指定对应方案。示例见[单路口行人任务](single_junction/pedestrians.tshub.yaml)。
需要调整步长、结束时间时直接传入 `step_length`、`end_time`。其他运行参数可传入 `sumo=SumoConfig(...)`。
参见[加载场景](../scenario/load_scenario.py)和[导出统计](../data/analysis/export_statistics.py)。

## 在同一份 YAML 中配置任务

一个任务只读一份 `*.tshub.yaml`，不需要先加载另一个场景 YAML。把下面的片段加到上面单路口的配置中，就可以同时模拟车辆、控制信号灯并记录故障事件。

```yaml
simulation:
  begin_time: 0
  step_length: 0.1
  end_time: 60
  seed: 42

modules:
  vehicle: true
  traffic_light:
    action_type: next_or_not
    decision_interval: 5

events:
  - type: breakdown
    lane: gsndj_s4_2
    position: 120
    begin: 10
    duration: 20

record:
  output: _outputs/incident
```

| 字段 | 用法 |
| --- | --- |
| `simulation` | 起止时刻和步长以秒计。省略步长沿用交通配置。默认结束时刻为 3600 秒。 |
| `modules` | `vehicle`、`person`、`traffic_light`、`v2x` 支持布尔值或对应配置类的参数。`lane` 和 `edge` 使用布尔值开启实时观测。未指定时关闭。 |
| `ground.network` | 静态拓扑从 `scenario.network` 读取。`with_internal: true` 同时为静态路网和实时观测加入路口内部车道。可选的建筑文件见柏林任务。 |
| `aircraft` | 每个飞行器 ID 对应一份 `AircraftConfig` 参数，必填 `position: [x, y, z]`。 |
| `events` | 填写事件列表。省略、写 `null` 或空列表表示没有事件。 |
| `record` | `output` 是录制目录，每次 reset 创建一个新回合。 |

### 事件时间与位置

`begin` 为仿真绝对时间。上例中故障车在第 10 秒进入车道 `gsndj_s4_2`，`position` 为从车道起点量起的米数，`duration` 是事件持续秒数。车辆的实际停靠时刻还取决于行驶和制动。可以在列表中继续添加其他事件。

支持 `breakdown`（故障）、`roadworks`（施工）、`accident`（事故）、`major_accident`（重大事故）、`temporary_stop`（临停）、`emergency_vehicle`（应急车辆）和 `jaywalk`（行人过街）。行人事件使用 `crossing` 代替车道和位置，观测行人时开启 `modules.person`。

需要复用独立事件库时，在 Python 中用 `from tshub.scenario.events.config import load_events` 导入工具，再传入 `events=load_events(path)`。使用 `Recorder` 录制有事件的任务时，每个回合保存 `events.json`、`events.rou.xml` 和 `event_insertions.json`，可核对实际出发记录。

### 在 Python 中覆盖

```python
from tshub import TSHub

with TSHub("examples/sim/traffic_light/decision_timing.tshub.yaml", vehicle=True, step_length=0.5) as control:
    obs, info = control.reset(seed=7)
```

- 时间和种子逐项取值。`TSHub` 的显式参数优先于 YAML。`reset(seed=...)` 可以指定当次回合的种子。
- 模块配置按模块整体替换。例如 `vehicle=False` 关闭车辆模块，`aircraft={}` 清空机队。`events=[]` 关闭事件，也可以用 `events=[...]` 替换整张事件表。`recorder=False` 关闭录制。

## 共用场景

| 场景 | 内容 | 使用的例子 |
| --- | --- | --- |
| `single_junction` | 单个十字路口（信号灯 `htddj_gsndj`，4 个绿灯相位），每个方向的进口 / 出口道 200 m（车道约 180 m），限速 50 km/h，带人行道与人行横道；车辆 `routes/straight.rou.xml`（含 `ego` vType），行人 `routes/pedestrian.rou.xml`；e2 / e1_internal 检测器 | 信号灯、车辆（含碰撞 `vehicle_crash.py`）、行人、飞行器、v2x、SUMO 输出文件 |
| `osm_berlin` | 从 OSM 生成的柏林路网（6 个相连的信号灯路口，约 470 m × 400 m），建筑 poly（含 `building:levels`），原始 `network/berlin.osm`（已按路网范围过滤，只保留道路、建筑和绿地）；e2 检测器 | 多路口拓扑 / 邻接矩阵、车道 / 路段状态、建筑、OSM 建网、流量和检测器 |

目录约定：

```
<scenario>/
├── scene.tshub.yaml              # 普通版
├── scene_with_events.tshub.yaml  # 事件版
├── pedestrians.tshub.yaml        # 行人版，仅单路口
├── *.sumocfg           # 地面交通方案
├── network/            # *.net.xml (以及建筑 *.poly.xml, 原始 *.osm)
├── routes/             # *.rou.xml
└── detectors/          # 检测器 (信号灯模块的排队等特征需要 e2 检测器)
```
