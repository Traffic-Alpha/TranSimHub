机动车
============

Vehicle（机动车）模块用于在 `SUMO` 中仿真车辆，例如：自动驾驶汽车、环境车等。
关于场景中创建和控制 Vehicle 的例子详细见 `TranSimHub Vehicle Example <https://github.com/Traffic-Alpha/TranSimHub/tree/main/examples/sim/vehicle>`_。
下面介绍 Vehicle 的状态（ `state`）， 动作类型（ `action type`）和使用例子:


状态定义
~~~~~~~~~~~~~

- **机动车 id** (str): 场景中每一个 vehicle 的唯一 ID，用于区分不同的 vehicle
- **车辆类型 vehicle_type** (str): vType 的 id
- **车辆长度 length** (float): 车辆的长度，单位是米（m）
- **车辆宽度 width** (float): 车辆的宽度，单位是（m）
- **车辆的朝向角 heading** (float): SUMO 角度，单位是度（°），正北为 0，顺时针
- **位置 position** (Tuple[float]): 车头中心的位置 (x, y)，``position_3d`` 为 (x, y, z)
- **速度 speed** (float): vehicle 当前车速
- **路 road_id** (str): vehicle 行驶道路的 ID，路口内部以 ``:`` 开头
- **车道 lane_id / lane_index / lane_position**: 所在车道、车道序号（0 为最右侧）、车头到车道起点的距离
- **路径 route** (list[str]) / **route_index** (int): vehicle 的路径（edge 列表）以及当前在路径中的位置
- **前方信号灯 next_tls** (List[Tuple]): ``(tls_id, link_index, 到停止线的距离, 信号状态)``，前方没有信号灯时为空
- **等待时间 waiting_time** (float): vehicle 的等待时间（由于信号灯或堵车等原因），一旦车辆开始行驶，等待时间清零
- **累积等待时间 accumulated_waiting_time** (float): vehicle 的累积等待时间
- **二氧化碳排放 co2_emission** (float): 在此时间步长内车辆的二氧化碳排放量（以 mg/s 为单位）
- **车辆的油耗 fuel_consumption** (float): 车辆在该时间步内的燃油消耗（以 mg/s 为单位）
- **不控制时的速度 speed_without_traci** (float): 返回车辆在没有被 traci 影响时候（setSpeed 或 SlowDown）的行驶速度
- **车辆的行驶距离 distance** (float): vehicle 的累积行驶距离
- **前车信息 leader** (Tuple[str, float]): 前车的 id 和距离（车头到前车车尾的距离再减去自车的 minGap），没有前车时为 ``None``
- **碰撞 collided** (bool): 这一步是否发生碰撞
- **是否受控 controlled** (bool) / **控制方式 control_mode** (str): ``sumo`` （由 SUMO 控制）、``behavior`` （行为级动作）、``waypoints`` （轨迹跟踪）

受控车辆还有两个字段：

- **plan_progress** (dict): 正在跟踪 Waypoints 时的进度，包括 ``status`` （``tracking`` / ``braking`` / ``stopped``）、
  ``remaining`` （还没有到达的 waypoint 个数）、``time_left``、``tracking_error`` （车头与当前时刻参考点的距离）、
  ``lateral_error`` （车头到轨迹的距离）
- **reference_path** (List[Tuple[float]]): 从车头沿当前车道和路径向前的车道中心线（默认 50 m，每 2 m 一个点，
  见 ``VehicleConfig.reference_path_length / reference_path_spacing``），可以直接作为规划器的参考线


受控车辆
~~~~~~~~~~~~~~

下面三类车辆是受控车辆，会出现在 ``info['ready']['vehicle']`` 中，其余车辆（背景车）由 SUMO 控制：

1. ``VehicleConfig.controlled_ids`` 中的车辆；
2. vType 在 ``VehicleConfig.controlled_vtypes`` 中的车辆（精确匹配，默认 ``('ego',)``）；
3. ``VehicleConfig.spawn`` 中 ``controlled=True`` 的车辆。``spawn`` 可以在 ``reset`` 时加入 route 文件中没有的车辆，
   例如在混合交通中加入一辆 CAV：

.. code-block:: python

    from tshub import Spawn, VehicleConfig

    vehicle = VehicleConfig(
        controlled_vtypes=(),  # route 文件中的车都是背景车
        spawn={'cav': Spawn(route=['gsndj_s4', '161701303#10'], depart=5.0, depart_speed='10')},
    )

受控车辆关闭了 SUMO 的速度安全检查（``speedMode = 0``，可能闯红灯或追尾，碰撞场景依赖这个设置），执行变道动作时也不检查安全间隙（``laneChangeMode = 1109``）；跟踪 Waypoints 时完全关闭 SUMO 的变道（``laneChangeMode = 0``）。


动作类型
~~~~~~~~~~~~~~

受控车辆可以接受行为级动作和轨迹级指令，同一步中不同的车辆可以使用不同的类型。
行为级动作的格式由 ``VehicleConfig.action_type`` 决定，底层仍然由 SUMO 执行：

1. **lane**：四个离散的动作，同时改变车辆的速度和变道：

  .. list-table::
    :header-rows: 1 

    * - 参数
      - 简短描述
      - 具体描述
    * - 0
      - keep_lane（str）
      - vehicle 保持当前车道，改变 vehicle 的速度, 速度增加 3 m/s，但小于最高限速 15 m/s（约等于 54km/h）
    * - 1
      - slow_down (str)
      - vehicle 保持当前车道，改变 vehicle 的速度, vehicle 速度减少 3 m/s，但要高于最低限速 2 m/s（约等于 7.2km/h）
    * - 2
      - change_lane_left (str)
      - vehicle 向左侧变道，改变 vehicle 的速度, vehicle 速度减少 2 m/s，但高于最低限速 2 m/s
    * - 3
      - change_lane_left (str)
      - vehicle 向右侧变道，改变 vehicle 的速度, vehicle 速度减少 2 m/s，但高于最低限速 2 m/s

2. **lane_continuous_speed**: 改变车道，并且可以连续控制速度。

  .. list-table::
    :header-rows: 1 

    * - 参数（变道，速度）
      - 变道 index
      - 描述
    * - (0, speed)
      - 0 -> keep_lane
      - 保持当前车道 
    * - (1, speed)
      - 1 -> change_lane_left
      - 向左侧变道 
    * - (2, speed)
      - 2 -> change_lane_right
      - 向右侧变道

  .. note::
    1. vehicle 分为受控车辆和背景车（background vehicle），背景车辆只能获得观测信息不可控制，见上面的「受控车辆」。
    2. 可以通过 `driving wrapper`，实现获取或控制部分车辆。
    3. 当 `speed` 设置为 -1 的时候，车辆速度不控制。这个动作退化为只进行变道的调整。
    4. 当 `lane_index` 设置为 -1 的时候，表示换道由 SUMO 进行控制。


3. **Waypoints（轨迹跟踪）**：规划器输出的一串未来位置，例如每 0.5 s 一个点：

  .. code-block:: python

    from tshub import Release
    from tshub.sim.vehicle import Waypoints

    actions = {'vehicle': {
        'cav_0': Waypoints([(x1, y1), (x2, y2), ...], dt=0.5),   # 第 i 个点是 (i + 1) * dt 秒后车头应在的位置
        'cav_1': Waypoints([(5, 0), (10, 0.5)], frame='body'),   # 自车坐标系: x 向前, y 向左
        'cav_2': Release(),                                      # 交还给 SUMO
    }}

  - 点为 ``(x, y)`` 或 ``(x, y, yaw)``，参考点是车头中心（与 ``position`` 一致）；
  - 新的 Waypoints 会替换旧的；没有新指令时继续跟踪旧的轨迹，轨迹走完后减速停车；
    轨迹末尾的点重合时表示「在这里停车」（例如红灯前）；
  - 跟踪器由 ``VehicleConfig.tracker`` 选择：``bicycle`` （默认，运动学自行车模型 + Stanley 横向控制 + 带速度前馈的纵向控制，
    有最大加减速度、最大转角和转角速度限制，参数见 ``BicycleParams``）或 ``ideal`` （完美跟踪，用于验证规划器）；
  - 每一步的位姿用 ``moveToXY(keepRoute=2)`` 写入 SUMO，车辆会被匹配到最近的车道上，背景车能看到它并在后面跟驰；
    离开原来的路径（例如在路口左转）时 SUMO 会自动更新路径；
  - ``Release()`` 恢复 SUMO 的跟驰和变道模型，并重新规划到原来的终点；之后车辆不再受控。
  - 完整的例子见 `waypoints.py <https://github.com/Traffic-Alpha/TranSimHub/blob/main/examples/sim/vehicle/actions/waypoints.py>`_：
    一个沿 ``reference_path`` 生成轨迹、在红灯和前车前停车的简单规划器。


车辆控制例子
~~~~~~~~~~~~~~~~~~

下面具体看一个车辆的控制的例子（完整代码见 `TranSimHub Vehicle Lane Control <https://github.com/Traffic-Alpha/TranSimHub/blob/main/examples/sim/vehicle/ego_vehicles/vehicle_ego.py>`_）。
我们在 `route` 中定义了两种不同类型的车辆，如下所示：

 .. code-block:: python

    <vType id="background" length="7.00" maxSpeed="15.00" color="155,89,182" tau="1.0"/>
    <vType id="ego" length="7.00" maxSpeed="17.00" color="26,188,156" tau="1.0"/>

    <vehicle id="-E9__0__background.0" type="background" depart="0.84" departLane="random">
        <route edges="-E9 E4"/>
    </vehicle>
    <vehicle id="E0__0__background.0" type="background" depart="3.58" departLane="random">
        <route edges="E0 E4"/>
    </vehicle>
    <vehicle id="-E4__0__ego.0" type="ego" depart="4.16" departLane="random">
        <route edges="-E4 -E0"/>
    </vehicle>

接着我们创建环境并开启车辆模块，指定车辆的控制动作。
vType 为 ``ego`` 的车辆（``controlled_vtypes`` 的默认值）会被设置为受控车辆，其余车辆仍然由 SUMO 控制：

.. code-block:: python

    from tshub import TSHub, VehicleConfig

    driving = TSHub(
        scenario="examples/sample_scenes/single_junction/scene.tshub.yaml", end_time=600,
        vehicle=VehicleConfig(action_type='lane'),
    )
    obs, info = driving.reset()


每一步的 ``obs['vehicle']`` 是所有车辆的状态，``info['ready']['vehicle']`` 是这一步可以控制的车辆：

.. code-block:: python

    "gsndj_n7__1.0": {
        "id": "gsndj_n7__1.0",
        "controlled": false,
        "vehicle_type": "car_2",
        "length": 5.0,
        "width": 1.8,
        "heading": 307.80342137935276,
        "position": [2328.08, 523.07],
        "position_3d": [2328.08, 523.07, 0.0],
        "speed": 8.775783075718211,
        "road_id": "gsndj_n7",
        "lane_id": "gsndj_n7_0",
        "lane_index": 0,
        "lane_position": 26.36,
        "route": ["gsndj_n7", "gsndj_n6"],
        "route_index": 0,
        "waiting_time": 0.0,
        "accumulated_waiting_time": 0.0,
        "distance": 26.36442383383401,
        "co2_emission": 5280.710440252024,
        "fuel_consumption": 1684.3056844797748,
        "speed_without_traci": 8.775783075718211,
        "leader": null,
        "collided": false,
        "control_mode": "sumo",
        "plan_progress": null,
        "reference_path": null,
        "next_tls": [["htddj_gsndj", 8, 666.575576166166, "r"]]
    },


这里我们设置的动作类型是 ``lane``，动作是 ``{'lane_change': i}``，
其中 0 保持，1 减速，2 向左换道，3 向右换道。
下面对所有受控车辆随机生成动作：

.. code-block:: python

    while not info["done"]:
        actions = {
            'vehicle': {veh_id: {'lane_change': np.random.randint(4)}
                        for veh_id in info['ready']['vehicle']}
        }
        obs, info = driving.step(actions)
    driving.close()


将 ``SumoConfig(gui=True)`` 可以打开 sumo-gui 查看仿真画面（仅用于调试）。
如下图所示，带圆圈的 ``vehicle`` 表示正在被控制（也就是 ``ego vehicle``，需要 ``VehicleConfig(highlight=True)``）。

.. image:: ../../../_static/object/vehicle_example.gif
   :alt: vehicle_sumo_example
