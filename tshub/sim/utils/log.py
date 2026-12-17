"""Opt-in logging for examples. Applications own their logging configuration."""

import json
import logging
from datetime import datetime
from pathlib import Path

import numpy as np


def set_logger(log_path, file_log_level="DEBUG", terminal_log_level="INFO"):
    folder = Path(log_path) / datetime.now().strftime("%Y-%m-%d_%H_%M_%S")
    folder.mkdir(parents=True, exist_ok=True)
    file = logging.FileHandler(folder / "simulation.log", encoding="utf-8")
    file.setLevel(file_log_level)
    console = logging.StreamHandler()
    console.setLevel(terminal_log_level)
    logging.basicConfig(level=logging.DEBUG, handlers=[file, console])


def dict_to_str(my_dict) -> str:
    """将字典转换为格式化的 JSON 字符串, numpy 数组转为列表"""

    def convert_to_serializable(obj):
        if isinstance(obj, np.ndarray):
            return obj.tolist()
        if isinstance(obj, (np.integer, np.floating, np.bool_)):
            return obj.item()
        raise TypeError(f"Object of type {type(obj)} is not JSON serializable")

    return json.dumps(my_dict, indent=4, default=convert_to_serializable)
