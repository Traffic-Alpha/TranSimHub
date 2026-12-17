V2X 消息信道
==========================

v2x 模块是一条 **与内容无关的消息信道**：负责「谁发给谁、能不能收到、什么时候收到」，
不关心消息的内容。发送的可以是车辆状态、信号灯的 SPaT、无人机的意图、目标列表，也可以是一张图像或一段特征，
信道只根据 **消息大小** 与 **链路质量** 决定丢包和时延。
例子见 `examples/sim/v2x <https://github.com/Traffic-Alpha/TranSimHub/tree/main/examples/sim/v2x>`_。


开启与节点
--------------

.. code-block:: python

    from tshub import AircraftConfig, TSHub, V2XConfig, VehicleConfig

    cooperative_perception = TSHub(
        scenario="examples/sample_scenes/single_junction/scene.tshub.yaml",
        vehicle=VehicleConfig(),
        aircraft={'uav': AircraftConfig(position=(x, y, 60))},
        v2x=V2XConfig(vehicles='controlled', rsu='traffic_light', max_range=1000),
    )

节点有三类，位置每一步从其他模块的 obs 中读取：

- **联网车辆** ``vehicle``：``V2XConfig.vehicles`` 为 ``'controlled'`` （受控车辆，默认）、``'all'`` 或 id 的列表，天线高 1.5 m；
- **路侧单元** ``rsu``：``rsu='traffic_light'`` 时每个信号灯路口一个，id 与信号灯相同，天线高 10 m；也可以给出 ``{id: (x, y)}``；
- **飞行器** ``aircraft``：所有飞行器。


发送与接收
--------------

.. code-block:: python

    from tshub.sim.v2x import Message

    # 与其他模块相同, 动作为 {节点 id: 动作}; 每个节点的动作为非空消息列表, src 必须是这个节点
    actions = {}
    actions['v2x'] = {
        'htddj_gsndj': [Message(src='htddj_gsndj', dst='vehicle', payload=spat_dict, topic='spat')],  # 路口广播给车辆
        'uav': [
            Message(src='uav', dst='cav_1', payload=image, topic='image'),                         # 单播一张图像
            Message(src='uav', dst=['uav_1', 'uav_2'], payload={'target': ...}),                   # 依次单播
        ],
    }
    obs, info = cooperative_perception.step(actions)
    obs['v2x']['cav_1']  # 这一步收到的消息列表

- ``dst``：一个 id 或 id 的列表为 **单播**；``'broadcast'`` 或节点类型 ``'vehicle'`` / ``'rsu'`` / ``'aircraft'`` 为 **广播** （范围内这一类的所有节点）；
- ``size_bits``：消息大小，不给出时自动估计（``bytes`` / numpy 数组按字节数，其余按 JSON 长度）；图像可以用 ``image_size_bits(h, w, compression=10)``；
- 收到的消息为 ``{'src', 'dst', 'topic', 'payload', 'size_bits', 'sent_time', 'received_time', 'latency', 'snr_db'}``，
  ``obs['v2x']`` 只包含这一步收到消息的节点；
- ``info['ready']['v2x']`` 是发送队列为空的节点；不存在的节点发出的消息不发送，节点 id 记录在 ``info['rejected']['v2x']`` 中；
- 阴影衰落等随机量的种子由 ``cooperative_perception.reset(seed)`` 派生（与 SUMO、飞行器的阵风相同），``V2XConfig`` 中没有单独的 seed。

**周期消息**：不需要每一步手动发送，例如路口每 0.5 s 广播 SPaT、车辆每 0.1 s 广播 BSM：

.. code-block:: python

    from tshub.sim.v2x import Periodic, spat, bsm

    V2XConfig(periodic=[
        Periodic('rsu', lambda node, c: spat(c.sumo, node, c.time), interval=0.5, dst='vehicle', topic='spat'),
        Periodic('vehicle', lambda node, c: bsm(c.obs['vehicle'][node], c.time), interval=0.1, topic='bsm'),
    ])

``spat`` 给出每个 link 当前的灯色、本相位的剩余时间，以及未来 120 s 的绿灯时间窗（参考 SAE J2735 SPaT）；
``bsm`` 给出车辆的位置、速度、朝向与前方信号灯。

**链路查询**：``cooperative_perception.modules['v2x'].link(a, b)`` 返回当前的距离、路径损耗、平均 SNR、单播速率与广播丢包率；
``cooperative_perception.modules['v2x'].neighbors(node)`` 返回通信范围内的节点；``cooperative_perception.modules['v2x'].stats`` 为发送 / 送达 / 丢失的统计。


一条消息如何传输
------------------

1. **排队**：同一个发送节点一次只发一条消息，后面的消息等前面的发完；
2. **单播**：按瑞利衰落抽样瞬时 SNR :math:`\gamma = \bar\gamma X,\ X \sim \mathrm{Exp}(1)`，:math:`\gamma` 低于 ``min_snr_db`` 时丢失，
   否则以速率 :math:`R = B \min(\log_2(1+\gamma), \eta_{max})` 发送（自适应调制编码，:math:`\eta_{max}` 为 ``max_spectral_efficiency``）；
3. **广播**：以固定速率 ``broadcast_rate_bps`` 发送一次，每个接收方独立判断，:math:`\gamma \ge 2^{R/B}-1` 时收到（见 :doc:`outage_probability`）；
4. **时延** = 排队时间 + 大小 / 速率，到达时间不晚于当前仿真时间的消息在这一步交付。大消息（例如图像）可能几步之后才到；
5. 丢包按整条消息判断，不分片、不重传。


信道模型
--------------

平均 SNR（dB）：

.. math::

   \bar\gamma = P_{tx} + G_{tx} + G_{rx} - PL(d) - S - N, \qquad N = -174 + 10\log_{10}B + NF_{rx}

默认参数：5.9 GHz，带宽 10 MHz，发射功率 23 dBm；车辆天线增益 3 dBi、噪声系数 9 dB；路侧单元 8 dBi、5 dB（3GPP TR 36.885），
可以通过 ``V2XConfig.radio`` 修改。路径损耗按链路两端的类型选择：

.. list-table::
  :header-rows: 1

  * - 链路
    - 路径损耗
    - 阴影衰落
  * - 车–车 (v2v)
    - WINNER+ B1 视距：:math:`22.7\log_{10}d + 41 + 20\log_{10}(f_c/5)` （3GPP TR 36.885）
    - :math:`\sigma` = 3 dB，去相关距离 10 m
  * - 车–路侧 (v2i)
    - :math:`\max(128.1 + 37.6\log_{10}d_{km},\ FSPL)` （3GPP TR 36.885）
    - :math:`\sigma` = 8 dB，去相关距离 50 m
  * - 无人机–地面 (a2g)
    - :math:`FSPL + P_{LoS}\eta_{LoS} + (1-P_{LoS})\eta_{NLoS}`，:math:`P_{LoS}=1/(1+a e^{-b(\theta-a)})` （Al-Hourani et al., IEEE WCL 2014，默认 urban）
    - 无
  * - 无人机–无人机 (a2a)
    - 自由空间 :math:`FSPL = 20\log_{10}d + 20\log_{10}f - 147.55`
    - 无

阴影衰落按 Gudmundson 模型随移动距离相关：:math:`S_t = \rho S_{t-1} + \sqrt{1-\rho^2}\,\mathcal{N}(0,\sigma^2)`，
:math:`\rho = e^{-\Delta d / d_{corr}}`，:math:`\Delta d` 为两个端点移动的距离之和。
各类链路的 SNR、速率与丢包率随距离的变化见 ``examples/sim/v2x/channel_models.py``。


例子
--------------

- ``tsc_cav_glosa.py``：**信号灯与 CAV 的协调**。路口广播 SPaT，CAV 用 GLOSA 选择车速在绿灯时到达；CAV 上传 ETA，路口延长绿灯；
  对比没有通信、有通信、通信距离受限的停车次数、通过时间与油耗。
- ``multi_uav_comm.py``：**通信受限的多无人机协同**。无人机广播自己选择的目标，避免挤在同一个地方；对比不同通信距离的覆盖效果。
- ``cooperative_perception.py``：**协同感知**。无人机把看到的车辆发给 CAV，对比目标列表、原始图像与压缩图像的信息时效。
