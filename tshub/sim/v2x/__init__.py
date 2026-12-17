"""
@Author: WANG Maonan
@Date: 2024-08-09 11:26:23
@Description: v2x 通信: 与内容无关的消息信道 (module.py), 信道模型 (channels.py), 消息 (messages.py)
LastEditTime: 2026-11-06
"""

from tshub.sim.v2x.channels import (
    A2GParams,
    ChannelModel,
    Node,
    RadioParams,
    fspl_db,
    link_kind,
    outage_probability,
    shannon_rate,
)
from tshub.sim.v2x.config import V2XConfig
from tshub.sim.v2x.messages import Context, Message, Periodic, bsm, image_size_bits, payload_size_bits, spat
from tshub.sim.v2x.module import V2XModule

__all__ = [
    "A2GParams",
    "ChannelModel",
    "Context",
    "Message",
    "Node",
    "Periodic",
    "RadioParams",
    "V2XConfig",
    "V2XModule",
    "bsm",
    "fspl_db",
    "image_size_bits",
    "link_kind",
    "outage_probability",
    "payload_size_bits",
    "shannon_rate",
    "spat",
]
