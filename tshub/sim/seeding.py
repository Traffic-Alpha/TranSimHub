"""
@Author: WANG Maonan
@Date: 2026-11-25
@Description: 随机数种子的派生: 一轮仿真只有一个种子 (env.reset 的 seed), 各模块、各对象的种子由它派生
+ derive_seed(seed, *keys): 同一个 seed 和 keys 总是得到同一个种子, 不同的 keys (模块名、对象 id) 得到不同的种子,
  所以多架飞行器的阵风互不相同, 加入新模块也不会改变已有模块的随机数;
+ seeded_random(*keys): 由任意 key (例如 '场景/车辆 id') 得到 random.Random.
用 sha256 而不是 hash(): Python 的 hash 对 str 每个进程不同 (PYTHONHASHSEED), 不能复现.
"""

import hashlib
import random

SEED_MAX = 2**31  # SUMO 的 --seed 是 int32


def _digest(*keys) -> int:
    return int.from_bytes(hashlib.sha256(repr(keys).encode("utf-8")).digest()[:8], "little")


def derive_seed(seed: int | None, *keys) -> int | None:
    """由 seed 和 keys 派生新的种子; seed 为 None 时返回 None (每次随机)"""
    if seed is None:
        return None
    return _digest(int(seed), *keys) % SEED_MAX


def seeded_random(*keys) -> random.Random:
    """由 keys 得到确定的随机数生成器"""
    return random.Random(_digest(*keys))
