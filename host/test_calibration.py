# -*- coding: utf-8 -*-
"""两点校准自测（无 GUI 依赖）。

运行: python3 test_calibration.py
"""

import os
import tempfile

import numpy as np

from calibration import Calibration


def test_roundtrip():
    a_true, b_true = 806.12, -1350.0
    v_low, v_high = 503.0, 2801.0

    # 由真实模型反推两个点的码值
    c_low = (v_low * 1000.0 - b_true) / a_true
    c_high = (v_high * 1000.0 - b_true) / a_true

    cal = Calibration.compute(v_low, c_low, v_high, c_high)
    assert abs(cal.gain_uv_per_code - a_true) < 1e-6
    assert abs(cal.offset_uv - b_true) < 1e-3

    codes = np.array([0, 1000, 2048, 4095], dtype=np.float32)
    got = cal.apply(codes)
    want = (codes.astype(np.float64) * a_true + b_true) / 1000.0
    assert np.allclose(got, want, atol=1e-9)
    print("[ok] 两点反解 + 应用一致")


def test_invalid():
    cases = [
        (500.0, 2000.0, 400.0, 3000.0, "高点不大于低点"),
        (500.0, 2000.0, 2800.0, 2050.0, "码值差太小"),
        (500.0, 2000.0, 2800.0, 5000.0, "码值超出 0~4095"),
        (500.0, 0.0, 2800.0, 100.0, "增益不合理"),
    ]
    for v1, c1, v2, c2, why in cases:
        try:
            Calibration.compute(v1, c1, v2, c2)
        except ValueError:
            pass
        else:
            raise AssertionError(f"应该拒绝: {why}")
    print("[ok] 非法校准点被拒绝")


def test_persistence():
    a_true, b_true = 805.0, 120.0
    v_low, v_high = 600.0, 2600.0
    c_low = (v_low * 1000.0 - b_true) / a_true
    c_high = (v_high * 1000.0 - b_true) / a_true
    cal = Calibration.compute(v_low, c_low, v_high, c_high)

    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, "cal.json")
        cal.save(p)

        cal2 = Calibration.load(p)
        assert cal2 is not None
        assert abs(cal2.gain_uv_per_code - cal.gain_uv_per_code) < 1e-9
        assert abs(cal2.offset_uv - cal.offset_uv) < 1e-9

        Calibration.clear(p)
        assert Calibration.load(p) is None
    print("[ok] cal.json 保存/加载/清除")


def test_corrupt_file():
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, "cal.json")
        with open(p, "w", encoding="utf-8") as f:
            f.write("{not json")
        assert Calibration.load(p) is None
    print("[ok] 损坏的 cal.json 被忽略")


def main():
    test_roundtrip()
    test_invalid()
    test_persistence()
    test_corrupt_file()
    print("\n全部通过。")


if __name__ == "__main__":
    main()
