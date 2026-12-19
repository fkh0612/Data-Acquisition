# -*- coding: utf-8 -*-
"""两点校准（主机侧，无 GUI 依赖）。

模型: V(uV) = gain_uv_per_code * code + offset_uv

校准流程:
  1. 输入两个已知直流电压 V_low / V_high（万用表实测值，mV）
  2. 分别读取原始码值均值 C_low / C_high
  3. 解方程得到 gain / offset
  4. 保存到 cal.json，显示时用 apply() 换算
"""

import json
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import numpy as np

CAL_PATH = Path(__file__).resolve().with_name("cal.json")
CAL_VERSION = 1

# 3.3V / 4095 ≈ 805.9 uV/code，留出 ±50% 的容差
GAIN_MIN = 500.0
GAIN_MAX = 1200.0
OFFSET_MAX_UV = 1_000_000.0     # ±1 V
MIN_CODE_SPAN = 100.0           # 两个校准点至少差 100 个码值


@dataclass
class Calibration:
    gain_uv_per_code: float
    offset_uv: float
    v_low_mv: float = 0.0
    c_low: float = 0.0
    v_high_mv: float = 0.0
    c_high: float = 0.0
    saved_at: str = ""

    # ---------- 应用 ----------
    def apply(self, codes) -> np.ndarray:
        """原始码值 -> 绝对电压(mV)。"""
        codes = np.asarray(codes, dtype=np.float64)
        return (codes * self.gain_uv_per_code + self.offset_uv) / 1000.0

    # ---------- 计算 ----------
    @classmethod
    def compute(cls, v_low_mv: float, c_low: float,
                v_high_mv: float, c_high: float) -> "Calibration":
        v_low_mv = float(v_low_mv)
        v_high_mv = float(v_high_mv)
        c_low = float(c_low)
        c_high = float(c_high)

        if not (0.0 <= v_low_mv < v_high_mv <= 3300.0):
            raise ValueError("电压点顺序不对：高点必须大于低点，且都在 0~3300 mV")

        for name, c in (("低点", c_low), ("高点", c_high)):
            if not (0.0 <= c <= 4095.0):
                raise ValueError(f"{name}码值 {c:.1f} 超出 0~4095，请检查数据源")

        dc = c_high - c_low
        if abs(dc) < MIN_CODE_SPAN:
            raise ValueError(
                f"两个点的码值差太小（{dc:.1f} < {MIN_CODE_SPAN:.0f}），"
                "请拉开电压差或检查接线")

        gain = (v_high_mv - v_low_mv) * 1000.0 / dc       # uV/code
        offset = v_low_mv * 1000.0 - gain * c_low         # uV

        if not (GAIN_MIN <= gain <= GAIN_MAX):
            raise ValueError(
                f"增益 {gain:.1f} uV/code 不合理（应在 "
                f"{GAIN_MIN:.0f}~{GAIN_MAX:.0f}），请检查点位或接线")
        if abs(offset) > OFFSET_MAX_UV:
            raise ValueError(f"偏置 {offset:.0f} uV 过大，请检查输入")

        return cls(gain, offset, v_low_mv, c_low, v_high_mv, c_high,
                   time.strftime("%Y-%m-%d %H:%M:%S"))

    # ---------- 持久化 ----------
    def to_dict(self) -> dict:
        return {
            "version": CAL_VERSION,
            "gain_uv_per_code": self.gain_uv_per_code,
            "offset_uv": self.offset_uv,
            "v_low_mv": self.v_low_mv,
            "c_low": self.c_low,
            "v_high_mv": self.v_high_mv,
            "c_high": self.c_high,
            "saved_at": self.saved_at,
        }

    def save(self, path: Optional[Path] = None) -> None:
        p = Path(path) if path is not None else CAL_PATH
        p.write_text(json.dumps(self.to_dict(), ensure_ascii=False, indent=2),
                     encoding="utf-8")

    @classmethod
    def load(cls, path: Optional[Path] = None) -> Optional["Calibration"]:
        p = Path(path) if path is not None else CAL_PATH
        try:
            d = json.loads(p.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return None

        try:
            cal = cls(
                gain_uv_per_code=float(d["gain_uv_per_code"]),
                offset_uv=float(d["offset_uv"]),
                v_low_mv=float(d.get("v_low_mv", 0.0)),
                c_low=float(d.get("c_low", 0.0)),
                v_high_mv=float(d.get("v_high_mv", 0.0)),
                c_high=float(d.get("c_high", 0.0)),
                saved_at=str(d.get("saved_at", "")),
            )
        except (KeyError, TypeError, ValueError):
            return None

        if not (GAIN_MIN <= cal.gain_uv_per_code <= GAIN_MAX):
            return None
        if abs(cal.offset_uv) > OFFSET_MAX_UV:
            return None
        return cal

    @classmethod
    def clear(cls, path: Optional[Path] = None) -> None:
        p = Path(path) if path is not None else CAL_PATH
        try:
            p.unlink()
        except FileNotFoundError:
            pass
