TSHub 3.0 空地协同与数据录制
=================================

复用场景
----------------

同一场景目录可同时放置默认任务 ``tshub.yaml`` 和多个 ``<任务名>.tshub.yaml``。
例如，早高峰任务 ``am_peak.tshub.yaml`` 和事件任务 ``events.tshub.yaml`` 可以共用路网，
各自指定车流、步长和事件。启动时把选定的文件路径传给 ``TSHub``。
``ground.config`` 相对于 YAML 所在目录解析，路网和车流路径相对于所选的交通配置解析。
最小的任务文件只需三个字段。
完整的中文配置参考位于仓库的 ``examples/config_reference.tshub.yaml``，可以单独运行并按需复制各节。

.. code-block:: yaml

    version: "3.0"
    name: single_junction
    ground:
      config: single_junction.sumocfg

``ground.config`` 指定地面交通配置，路网、车流和检测器由这份文件定义。

每套交通需求在对应任务文件的 ``ground.config`` 中指定。``scenario.network`` 缓存拓扑、几何与初始限速。
``lane=True`` 和 ``edge=True`` 开启实时状态。按相同 ID 查询 ``obs["lane"][lane_id]["max_speed"]``
可以获得仿真中的当前限速。需要路口内部车道时，在 YAML 中开启 ``ground.network.with_internal``。

单文件任务
----------------

同一份 YAML 可直接指定仿真参数、模块、飞行器、事件和录制目录。任务文件直接引用交通配置。
例如，在上面的 YAML 中增加以下字段，就能在第 10 秒安排一次车辆故障。

.. code-block:: yaml

    simulation:
      step_length: 0.1
      end_time: 60
      seed: 42
    modules:
      vehicle: true
    events:
      - type: breakdown
        lane: gsndj_s4_2
        position: 120
        begin: 10
        duration: 20
    record:
      output: _outputs/incident

使用 ``TSHub("scene.tshub.yaml")`` 启动。Python 显式参数优先，例如 ``recorder=False`` 可临时关闭录制。
事件直接写为 YAML 列表。调用 ``TSHub`` 时可用 ``events=[]`` 在本次任务中关闭事件。

录制决策
----------------

``reset`` 返回第 0 帧。``step`` 每次推进一步。``step_until_ready`` 提交一次动作后继续推进，直到指定对象均可决策、
到达步数限制或回合结束。两者都返回观测和诊断信息。人、规则或模型均可在外部给出同样格式的动作。

.. code-block:: python

    from tshub import AircraftConfig, Recorder, Scenario, TSHub

    scenario = Scenario.load("examples/sample_scenes/single_junction/scene.tshub.yaml")
    options = dict(
        traffic_light=True, end_time=30,
        aircraft={"observer": AircraftConfig(position=(100, 100, 60))},
    )
    recorder = Recorder("demonstrations", metadata={"source": "human"})
    with TSHub(scenario, recorder=recorder, **options) as signal_control:
        state, info = signal_control.reset(seed=42)
        while not info["done"]:
            junction = info["ready"]["traffic_light"][0]
            print(state["traffic_light"][junction]["signal_state"], len(state["vehicle"]))
            choice = int(input("继续当前相位输入 0，切换输入 1 "))
            state, info = signal_control.step_until_ready(
                {"traffic_light": {junction: choice}}, module="traffic_light"
            )

每次重置会生成新的回合目录。``manifest.json`` 保存场景、随机种子和用户元数据。
``steps.jsonl`` 包括初始状态与每个物理步，中间等待步骤也会保留。
对于从 t 到 t+1 的转移，动作记录在后一行。用前一行的状态训练，避免把决策之后的信息泄漏给模型。

.. code-block:: python

    from tshub.data import EpisodeReader

    episode = EpisodeReader(recorder.directory)
    for before, after in episode.transitions():
        if "traffic_light" in after["accepted"]:
            observation = before["state"]
            target = after["accepted"]["traffic_light"]
            result = after["state"]

``actions`` 保留提交的命令。``accepted`` 排除空指令和未执行的对象。
``info["rejected"]`` 记录被拒绝的对象 ID，``info["ready"]`` 表示下一次可决策的对象。

训练和闭环验证
----------------

``data.recording`` 负责写入、回读和时间对齐。
``data.analysis`` 按需读取轨迹、行程与检测器输出，做统计和绘图。
训练代码可在仓库外读取状态转移。完成训练后复用同一个场景和初始种子，用模型从实时状态决定下一步。

.. code-block:: python

    def validate(policy):
        with TSHub(scenario, **options) as signal_validation:
            state, info = signal_validation.reset(seed=42)
            while not info["done"]:
                actions = policy(state, info["ready"])
                state, info = signal_validation.step(actions)
            return state

奖励、观测编码、任务终止条件和人机交互界面由外部 wrapper 定义。完整的人类决策示例见
``examples/data/recording/signal_demonstration.py``。
用 ``examples/data/recording/read_transitions.py`` 将录制的有效决策导出为训练样本。
``examples/sim/traffic_light/closed_loop.py`` 展示如何在同一路口调用外部策略。
