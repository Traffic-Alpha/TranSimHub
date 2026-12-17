飞行器
=================

Aircraft（飞行器）用于仿真无人机等飞行器。飞行器不在 `SUMO` 中，由 tshub 自己积分动力学，
与 SUMO 使用同一个仿真步长；打开 ``SumoConfig(gui=True)`` 时会在 sumo-gui 中画出飞行器和相机的地面覆盖范围（仅用于调试）。
代码例子见 `TranSimHub Aircraft Example <https://github.com/Traffic-Alpha/TranSimHub/tree/main/examples/sim/aircraft>`_。

角度约定：``yaw`` 为数学角度（弧度，+x 为 0，逆时针为正）；``pitch`` 正值抬头，``roll`` 正值左侧抬起；
机体坐标系 ``body`` 为 x 向前（机头）、y 向左、z 向上，只随 yaw 旋转。


初始化
~~~~~~~~~~~~

.. code-block:: python

    from tshub import AircraftConfig, TSHub

    flight_control = TSHub(
        scenario="examples/sample_scenes/single_junction/scene.tshub.yaml",
        aircraft={
            'a1': AircraftConfig(position=(1500, 1110, 60), yaw=0.0, camera_fov_deg=90),
            'a2': AircraftConfig(position=(1900, 800, 60), dynamics='kinematic'),
        },
    )

- **position / yaw**: 初始位置和偏航角，初始状态为悬停
- **dynamics** (str): ``multirotor`` （默认）或 ``kinematic``，参数通过 ``dynamics_params`` 修改，见下面的「动力学」
- **energy_params** (dict): 功率模型的参数，见 ``EnergyParams``
- **action_type** (str): 离散动作 ``Compass(speed, index)`` 的映射方式，见下面的「Compass」
- **camera_fov_deg** (float): 机载相机（云台保持竖直向下）的视场角（度），默认 90，用来计算相机在地面上的覆盖半径
  ``cover_radius = h * tan(FOV / 2)`` （飞得越高看到的范围越大）。这是「拍得到的范围」，不是通信范围，通信见 ``tshub.sim.v2x``
- **custom_update_cover_radius** (Callable): 自定义覆盖半径 ``f(position, camera_fov_deg) -> radius``，
  例如同时考虑分辨率（飞得太高时车辆太小，检测不出来），见 ``examples/sim/aircraft/aircraft_custom_update_cover_radius.py``
- **color**: sumo-gui 中覆盖范围的颜色
- 阵风的随机数种子由 ``flight_control.reset(seed)`` 派生（每架飞行器不同，每个回合不同），``AircraftConfig`` 中没有单独的 seed


状态定义
~~~~~~~~~~~~

- **id / aircraft_type** (str): 飞行器的 ID 与类型
- **position** (tuple[float, float, float]): 位置，x, y 为路网坐标，z 为高度（m）
- **velocity / speed**: 世界坐标系的速度（m/s）与速度大小
- **yaw / yaw_rate**: 偏航角（rad）与偏航角速度（rad/s），与飞行方向独立（可以侧飞）
- **pitch / roll** (float): 姿态（rad），多旋翼加速时机身倾斜（向前加速时低头），kinematic 始终为 0
- **command** (str): 正在执行的指令，例如 ``Waypoints``、``Forward``；完成后为 ``Hold``
- **command_status** (str): ``idle`` （没有指令，悬停）、``executing`` （正在执行）、``reached`` （上一条指令已经完成，悬停在终点）
- **distance_to_goal** (float): 到指令终点的剩余距离（m），``Velocity`` / ``Compass`` 为 ``None``
- **power / energy_used**: 当前功率（W）与 reset 之后累计的能耗（J）
- **camera_fov_deg / cover_radius**: 相机视场角（度）与相机在地面上的覆盖半径（m），任务中可以用它判断无人机拍到了哪些车辆 / 路口（在 XY 平面上比较距离）

``info['ready']['aircraft']`` 是可以接受新指令的飞行器：``idle`` / ``reached`` 的飞行器，以及正在执行连续指令（``Velocity`` / ``Compass``）的飞行器。
正在执行 ``Waypoints`` 或宏动作的飞行器不在其中（也可以直接给它新的指令，新的指令会替换旧的）。


动力学
~~~~~~~~~~~~

1. **multirotor** （默认）：多旋翼的串级控制（位置 → 速度 → 加速度 → 姿态，与 PX4 相同）。
   水平加速度由倾斜机身产生 ``tan(theta) = a / g``，倾角不超过 ``max_tilt``，姿态是一阶滞后（``tau_att``）；
   受到相对空气的线性阻力，风（``wind``）和阵风（``gust_std``）通过阻力作用在飞行器上；
   竖直速度和偏航角速度分别受 ``max_climb_rate / max_descent_rate`` 与 ``max_yaw_rate`` 限制。
   参数见 ``tshub.sim.aircraft.MultirotorParams``，公式与来源见 ``tshub/sim/aircraft/dynamics/multirotor.py``。
2. **kinematic**：理想飞行器，速度和偏航瞬间到达设定值（仍然受最大速度限制），没有姿态，适合验证上层的规划。

两种模型都会统计能耗：水平飞行的功率使用旋翼无人机的功率模型（Zeng et al., IEEE TWC 2019），悬停约 168 W，
上升时再加上克服重力的功率。


指令
~~~~~~~~~~~~

``actions['aircraft'] = {aircraft_id: command}``。新的指令会替换旧的；没有新指令时继续执行旧的，执行完后悬停在终点。

.. code-block:: python

    from tshub.sim.aircraft import (Compass, Velocity, Waypoints, Trajectory, Forward, Turn,
                                Ascend, Descend, Stop, Hold)

    actions = {'aircraft': {
        'a1': Velocity(5, 0, 0, frame='body', yaw_rate=0.3),             # 速度控制 (RL / VLA)
        'a2': Waypoints([(x1, y1, 50), (x2, y2, 60)], speed=8),           # 依次飞过每个点
        'a3': Trajectory([(10, x1, y1, 50), (20, x2, y2, 50)]),           # 第 10 s / 20 s 到达 (多机同步)
        'a4': Forward(5),                                                 # VLN 宏动作
        'a5': Compass(5, 2),                                                     # 离散方向动作
    }}

.. list-table::
  :header-rows: 1

  * - 指令
    - 说明
  * - ``Velocity(vx, vy, vz, frame, yaw_rate, yaw, face_velocity, duration)``
    - 以设定的速度飞行（``world`` 或 ``body`` 坐标系），偏航可以给角速度、角度、朝向速度方向或保持；
      ``duration`` 之后悬停，否则一直执行到下一条指令
  * - ``Waypoints(points, speed, acceptance_radius, frame, face_path)``
    - 点为 ``(x, y, z)`` 或 ``(x, y, z, yaw)``，中间点以巡航速度飞过，最后一个点减速悬停；默认机头朝向飞行方向
  * - ``Trajectory(points, acceptance_radius, frame, face_path)``
    - 点为 ``(t, x, y, z[, yaw])``，``t`` 为收到指令之后的时间，按时间跟踪（速度前馈 + 位置反馈）
  * - ``Forward(m) / Turn(rad) / Ascend(m) / Descend(m) / Stop()``
    - VLN 宏动作，以收到指令时的机体为参考；``Turn`` 的角度为弧度，正数向左，可以超过 π（180 度）；``Stop`` 立即 ``reached``
  * - ``Hold()``
    - 在当前位置悬停
  * - ``Compass(speed, index)``
    - 原来的离散动作，按 ``AircraftConfig.action_type`` 映射为世界坐标系的速度，机头朝向速度方向（见下面）

宏动作需要多个仿真步才能完成，``flight_control.step_until_ready(actions)`` 执行一次动作并一直推进到飞行器完成（出现在
``info['ready']['aircraft']`` 中），相当于 VLN 中的「一步」：

.. code-block:: python

    for command in [Ascend(10), Forward(20), Turn(math.radians(90)), Stop()]:
        obs, info = flight_control.step_until_ready({'aircraft': {'uav': command}})

**Compass 离散动作** 的映射方式（``AircraftConfig.action_type``）：

  1. **stationary**: 在固定位置保持不动。
  2. **horizontal_movement**: 在固定的高度，只能在水平方向移动。

    .. list-table::
      :header-rows: 1

      * - 参数
        - 描述
      * - Speed (float)
        - 飞行速度 (m/s)
      * - Heading (int)
        - 这里输入是 heading index，平面内被分为 8 个 heading 角度

    .. note::

      下面是飞行器在 `horizontal_movement` 的动作下，
      不同 heading 角度及其对应的飞行方向：

      1. 0 度: 向右飞行: ->
      2. 45 度: 右上方飞行: ↗
      3. 90 度: 向上飞行: ↑
      4. 135 度: 左上方飞行: ↖
      5. 180 度: 向左飞行: <-
      6. 225 度: 左下方飞行: ↙
      7. 270 度: 向下飞行: ↓
      8. 315 度: 右下方飞行: ↘

  3. **vertical_movement**: 只能改变高度，水平方向无法移动。

    .. list-table::
      :header-rows: 1

      * - 参数
        - 描述
      * - Speed (float)
        - 飞行速度 (m/s)
      * - Heading (int)
        - 这里输入是 heading index，共有三种情况:
          0. 平稳
          1. 向上
          2. 向下

  4. **combined_movement**: 可以同时改变高度和水平方向移动，但是动作空间是离散的。

    .. list-table::
      :header-rows: 1

      * - 参数
        - 描述
      * - Speed (float)
        - 飞行速度 (m/s)
      * - Heading (int)
        - 水平角与俯仰角的所有组合
      * -
        - 水平可移动角度 AZIMUTHS = [0, 45, 90, 135, 180, 225, 270, 315]
      * -
        - 俯仰角 ELEVATIONS = [-90, -45, 0, 45, 90]


  .. note::

    下面是水平角与俯仰角的所有组合，共有 40 种（index = 方位角序号 × 5 + 俯仰角序号，从 0 开始）：

    .. list-table:: The Combination of the Azimuths and Elevations
      :header-rows: 1

      * - Azimuths \ Elevations
        - -90
        - -45
        - 0
        - 45
        - 90
      * - 0
        - (0, -90) - Index 0
        - (0, -45) - Index 1
        - (0, 0) - Index 2
        - (0, 45) - Index 3
        - (0, 90) - Index 4
      * - 45
        - (45, -90) - Index 5
        - (45, -45) - Index 6
        - (45, 0) - Index 7
        - (45, 45) - Index 8
        - (45, 90) - Index 9
      * - 90
        - (90, -90) - Index 10
        - (90, -45) - Index 11
        - (90, 0) - Index 12
        - (90, 45) - Index 13
        - (90, 90) - Index 14
      * - 135
        - (135, -90) - Index 15
        - (135, -45) - Index 16
        - (135, 0) - Index 17
        - (135, 45) - Index 18
        - (135, 90) - Index 19
      * - 180
        - (180, -90) - Index 20
        - (180, -45) - Index 21
        - (180, 0) - Index 22
        - (180, 45) - Index 23
        - (180, 90) - Index 24
      * - 225
        - (225, -90) - Index 25
        - (225, -45) - Index 26
        - (225, 0) - Index 27
        - (225, 45) - Index 28
        - (225, 90) - Index 29
      * - 270
        - (270, -90) - Index 30
        - (270, -45) - Index 31
        - (270, 0) - Index 32
        - (270, 45) - Index 33
        - (270, 90) - Index 34
      * - 315
        - (315, -90) - Index 35
        - (315, -45) - Index 36
        - (315, 0) - Index 37
        - (315, 45) - Index 38
        - (315, 90) - Index 39




例子
~~~~~~~~~~~~

- `aircraft_velocity.py <https://github.com/Traffic-Alpha/TranSimHub/blob/main/examples/sim/aircraft/actions/aircraft_velocity.py>`_：速度指令，对比 multirotor 与 kinematic
- `aircraft_discrete.py <https://github.com/Traffic-Alpha/TranSimHub/blob/main/examples/sim/aircraft/actions/aircraft_discrete.py>`_：离散动作
- `aircraft_waypoints.py <https://github.com/Traffic-Alpha/TranSimHub/blob/main/examples/sim/aircraft/actions/aircraft_waypoints.py>`_ 演示按顺序经过航点
- `aircraft_trajectory.py <https://github.com/Traffic-Alpha/TranSimHub/blob/main/examples/sim/aircraft/actions/aircraft_trajectory.py>`_ 演示按指定时间跟踪轨迹
- `vln_macro.py <https://github.com/Traffic-Alpha/TranSimHub/blob/main/examples/sim/aircraft/actions/vln_macro.py>`_：VLN 宏动作与 ``step_until_ready``
- `multi_uav_coverage.py <https://github.com/Traffic-Alpha/TranSimHub/blob/main/examples/sim/aircraft/multi_uav_coverage.py>`_：多无人机协同覆盖

每架无人机拍到了哪些对象由具体任务计算（例如 ``math.dist(vehicle['position'], aircraft['position'][:2]) <= aircraft['cover_radius']``），见 ``multi_uav_coverage.py``。
将 ``SumoConfig(gui=True)`` 可以在 sumo-gui 中看到 aircraft 与其地面覆盖范围（仅用于调试）：

.. image:: ../../../_static/object/aircraft_action.gif
   :alt: aircraft_sumo_example
