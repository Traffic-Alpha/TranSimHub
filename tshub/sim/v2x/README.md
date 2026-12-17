<!--
 * @Author: WANG Maonan
 * @Date: 2024-08-09 14:47:43
 * @Description: V2X 消息信道
 * @LastEditTime: 2026-11-06
-->
# v2x 消息信道

与内容无关的消息信道: 节点 (联网车辆 / 路侧单元 / 飞行器) 之间发送任意内容的消息, 信道按消息大小与链路质量决定丢包与时延.

- `module.py`: `V2XModule`, 通过 `TSHub(scenario, v2x=V2XConfig(...))` 开启, 发送 `actions['v2x'] = {node_id: [Message, ...]}`, 接收 `obs['v2x'][node_id]`;
- `channels.py`: 路径损耗 (3GPP TR 36.885 的 V2V / V2I, Al-Hourani 2014 的空对地, 自由空间), 阴影衰落 (Gudmundson), 瑞利衰落, 中断概率;
- `messages.py`: `Message`, `Periodic`, 常用内容 `spat` / `bsm`, 大小估计.

详细说明见文档 `docs/source/locales/zh_CN/v2x/v2x.rst`, 例子见 `examples/sim/v2x`.
