# TSHub 3.0 功能示例

示例按 [tshub](../tshub) 的三个包分类。每个链接指向具体功能的脚本。各模块共享的路网和交通需求放在 [示例场景](sample_scenes/README.md)（`sample_scenes/`）。

[完整配置参考](config_reference.tshub.yaml) 按字段列出默认值、可选值、单位和使用条件，可直接复制其中需要的段落。

使用 Python 3.12，在仓库根目录运行以下命令。前两个示例分别演示加载场景和读取车辆状态，可以单独运行。

```bash
python -m pip install -e .
python examples/scenario/load_scenario.py
python examples/sim/vehicle/get_vehicle_state.py
```

| 想做什么 | 示例目录 | 对应源码 |
| --- | --- | --- |
| 读取路网，生成交通需求 | [scenario](#scenario) | [tshub/scenario](../tshub/scenario) |
| 观测和控制空地对象，传递消息 | [sim](#sim) | [tshub/sim](../tshub/sim) |
| 录制交互，分析结果 | [data](#data) | [tshub/data](../tshub/data) |

## scenario

| 功能 | 脚本 |
| --- | --- |
| 加载场景并对比有无事件的配置 | [场景加载](scenario/load_scenario.py) · [普通版与事件版](sample_scenes/README.md) · [单路口故障](sample_scenes/single_junction/scene_with_events.tshub.yaml) · [柏林施工](sample_scenes/osm_berlin/scene_with_events.tshub.yaml) |
| 查询静态路网 | [车道、路段与建筑](scenario/network/get_network_info.py) · [路段连接](scenario/network/get_edge_info.py) · [信号灯连接](scenario/network/get_tls_connections.py) |
| 分析和绘制路网 | [多路口拓扑](scenario/network/get_topology.py) · [路网绘图](scenario/network/plot_network.py) |
| 生成车辆出行需求 | [出行量](scenario/demand/trips.py) · [转向比例](scenario/demand/turndef.py) · [按进口流量生成路线](scenario/demand/routes.py) · [按起终点矩阵生成路线](scenario/demand/od_routes.py) |
| 平滑时段之间的变化 | [流量插值](scenario/demand/interpolation/flow.py) · [转向概率插值](scenario/demand/interpolation/turn_prob.py) |
| 添加行人和特殊事件 | [行人路线](scenario/demand/pedestrian_routes.py) · [道路事件](scenario/events/events.py) |
| 配置路侧观测 | [布设检测器](scenario/detectors/detectors.py) · [信号灯日志](scenario/detectors/tls_outputs.py) |
| 建模 | [从 OSM 建网](scenario/osm/osm_build.py) |

## sim

状态示例从 `obs` 读取对象信息。控制示例用 `info["ready"]` 找到当前可接收指令的对象。一个仿真步内可以给多个模块发送动作。

| 功能 | 脚本 |
| --- | --- |
| 查看实时路况 | [车道](sim/road/get_lane_state.py) · [路段](sim/road/get_edge_state.py) · [从路段定位到车道](sim/road/monitor_congestion.py) · [根据车辆位置查前方路口](sim/road/vehicle_context.py) |
| 车辆状态与控制权 | [读取车辆](sim/vehicle/get_vehicle_state.py) · [查找受控车辆](sim/vehicle/ego_vehicles/vehicle_ego.py) · [创建车辆并检测碰撞](sim/vehicle/ego_vehicles/vehicle_crash.py) |
| 车辆动作 | [离散车道动作](sim/vehicle/actions/vehicle_lane.py) · [速度](sim/vehicle/actions/vehicle_speed.py) · [变道与连续速度](sim/vehicle/actions/vehicle_lane_with_continuous_speed.py) · [轨迹跟踪与交还控制权](sim/vehicle/actions/waypoints.py) |
| 行人 | [读取行人](sim/person/get_person_state.py) · [创建行人并控制步速](sim/person/control_speed.py) · [人车混行过街](sim/pedestrian_crossing.py) |
| 信号灯状态 | [灯色与排队](sim/traffic_light/get_tls_state.py) · [决策间隔与黄灯](sim/traffic_light/decision_timing.py) · [配置](sim/traffic_light/decision_timing.tshub.yaml) |
| 信号灯相位 | [保持或切换](sim/traffic_light/actions/tls_nextornot.py) · [指定相位](sim/traffic_light/actions/tls_choosenextphase.py) · [同步决策](sim/traffic_light/actions/tls_choosenextphase_syn.py) |
| 信号灯时长 | [设置单个绿灯时长](sim/traffic_light/actions/tls_setPhaseDuration.py) · [调整整周期时长](sim/traffic_light/actions/tls_adjustCycleDuration.py) |
| 闭环验证 | [用当前观测调用策略](sim/traffic_light/closed_loop.py)。用自己的推理函数替换 `occupancy_policy`，返回 0 或 1。 |
| 飞行状态和覆盖 | [读取飞行器](sim/aircraft/get_aircraft_state.py) · [自定义覆盖半径](sim/aircraft/aircraft_custom_update_cover_radius.py) · [多机协同覆盖](sim/aircraft/multi_uav_coverage.py) |
| 飞行动作 | [离散方向](sim/aircraft/actions/aircraft_discrete.py) · [速度与动力学](sim/aircraft/actions/aircraft_velocity.py) · [按航点飞行](sim/aircraft/actions/aircraft_waypoints.py) · [按时间跟踪轨迹](sim/aircraft/actions/aircraft_trajectory.py) · [导航宏动作](sim/aircraft/actions/vln_macro.py) |
| 空地联合控制 | [同一步控制车辆、信号灯和飞行器](sim/air_ground_control.py) · [配置](sim/air_ground_control.tshub.yaml) |
| V2X 通信 | [发送和接收消息](sim/v2x/send_message.py) · [信道模型](sim/v2x/channel_models.py) · [空地协同感知](sim/v2x/cooperative_perception.py) · [多机通信](sim/v2x/multi_uav_comm.py) · [车路协同速度建议](sim/v2x/tsc_cav_glosa.py) |

## data

| 功能 | 脚本与输入 |
| --- | --- |
| 交互录制 | [人工信号灯决策](data/recording/signal_demonstration.py)。输入 `0` 保持、`1` 切换、`q` 结束。每次运行会打印新的回合目录。 |
| 导出训练样本 | [提取有效决策](data/recording/read_transitions.py)。传入交互录制的回合目录，生成 `signal_samples.jsonl`。 |
| 统计分析 | [多回合统计输出](data/analysis/export_statistics.py) 可独立运行。[生成分析用文件](data/analysis/simulate.py) 后，可分别运行 [读取结果](data/analysis/read_outputs.py) 和 [绘制图表](data/analysis/plot_outputs.py)。 |

下列命令假设输出目录为空。再次运行时，按录制脚本打印的实际目录替换 `episode_000001`。

```bash
python examples/data/recording/signal_demonstration.py --output outputs/signals
python examples/data/recording/read_transitions.py outputs/signals/episode_000001
```
