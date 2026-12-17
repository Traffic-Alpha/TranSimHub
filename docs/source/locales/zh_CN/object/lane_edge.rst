车道与路段（中观交通状态）
==============================

Lane（车道）与 Edge（路段）模块提供 **全路网** 的交通状态，是中观视图的数据来源。
它们回答的是「哪里在堵」，而不是「每一辆车在做什么」，因此不需要精确到车辆。
关于使用的例子详细见
`TranSimHub Road Example <https://github.com/Traffic-Alpha/TranSimHub/tree/main/examples/sim/road>`_。

.. note::

   注意区分两个都叫 lane 的东西：

   - ``monitoring.network.lanes`` 是车道的 **静态几何**\ （多边形形状），与场景共享，按需读取一次；
   - ``obs['lane']`` 是车道的 **动态交通状态**\ （当前限速、速度、占有率、排队），来自这里。

   两者用 ``lane_id`` 关联。


状态定义
~~~~~~~~~~~~~

车道（ ``obs['lane']`` ）与路段（ ``obs['edge']`` ）使用同一个 ``RoadState``，用 ``kind`` 区分。
这里只有每一步变化的 **动态** 状态；长度、限速、路段包含哪些车道、上下游关系等 **静态** 信息在
``monitoring.network`` 中（ ``network.edges[edge_id]`` / ``network.lanes[lane_id]`` ），用相同的 id 查询：

- **id** (str): 车道 / 路段的唯一 ID
- **kind** (str): ``'lane'`` 或 ``'edge'``
- **mean_speed** (float): 最近一步的平均速度（m/s）。空车道时 SUMO 返回的就是限速本身
- **occupancy** (float): 最近一步的占有率（0~1）
- **halting_number** (int): 最近一步的停车数（速度小于 0.1 m/s 的车辆数）
- **vehicle_count** (int): 最近一步的车辆数
- **speed_relative** (float): **拥堵指数**，等于 ``mean_speed / max_speed``，截断到 [0, 1]。
  1 表示自由流，0 表示完全停死。与 SUMO ``meandata`` 输出的 ``speedRelative`` 是同一个量


两个粒度的分工
~~~~~~~~~~~~~~~~~~~

- **路段级**\ （ ``obs['edge']`` ）由 SUMO 自己聚合，数量少（一个三路口场景是 20 个路段
  对 60 条车道），适合做全局的拥堵统计；
- **车道级**\ （ ``obs['lane']`` ）数量大，在点开某个路段看明细时才需要。它能看到路段级
  看不到的差异 —— 例如某个路段整体拥堵指数是 0.16，下钻后是 ``1.00 | 0.00 | 0.03``，
  即一条车道完全畅通、另两条堵死。

这与 SUMO ``meandata`` 里 ``edgeData`` / ``laneData`` 的分工是一致的。


开销
~~~~~~~~~~~~~

车道与路段的集合在仿真过程中是不变的，因此两个模块都在 reset 时一次性完成订阅，
之后每一步只需要一次 ``getAllSubscriptionResults`` 就能拿到全网数据。
开销是 O(车道数)，**与车辆数无关** —— 因此在大路网上也可以每一步都打开。

默认跳过路口内部（以 ``:`` 开头）的车道与路段，需要时在任务 YAML 中开启 ``ground.network.with_internal``。


使用例子
~~~~~~~~~~~~~

在 ``TSHub`` 中传入对应的模块即可：

.. code-block:: python

    from tshub import TSHub

    monitoring = TSHub(
        scenario="examples/sample_scenes/single_junction/scene.tshub.yaml", end_time=600,
        lane=True,                # obs['lane'], 车道级交通状态
        edge=True,                # obs['edge'], 路段级交通状态
    )

    obs, info = monitoring.reset()
    while not info["done"]:
        obs, info = monitoring.step({})
        # 最堵的三个路段
        worst = sorted(obs['edge'].items(), key=lambda kv: kv[1]['speed_relative'])[:3]
        for edge_id, state in worst:
            lane_ids = monitoring.network.edges[edge_id].lane_ids  # 静态: 路段包含的车道
    monitoring.close()
