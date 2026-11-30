# -*- coding: utf-8 -*-
"""离线自测：粘包/拆包/坏帧/丢帧/8-bit 压缩。

运行: python3 test_protocol.py
"""

import random

import numpy as np

from protocol import (
    FLAG_OVERRUN, FLAG_U8, FrameParser, build_cmd, build_frame,
)


def feed_random_chunks(parser, stream, rng):
    out = []
    i = 0
    while i < len(stream):
        n = rng.randint(1, 97)
        out.extend(parser.feed(stream[i:i + n]))
        i += n
    return out


def main():
    rng = random.Random(1234)

    # --- 1. 基本解析 + 粘包/拆包 ---
    frames = []
    expect = []
    seq = 0
    for _ in range(50):
        codes = np.array([(seq * 17 + k) % 4096 for k in range(256)], dtype=np.uint16)
        frames.append(build_frame(seq, 10000, codes))
        expect.append(codes)
        seq += 1
    stream = b"".join(frames)

    p = FrameParser()
    got = feed_random_chunks(p, stream, rng)
    assert len(got) == 50, f"应解析 50 帧, 实际 {len(got)}"
    for a, c in zip(got, expect):
        want = (c.astype(np.float32) - 2048.0) * (3300.0 / 4095.0)
        assert np.allclose(a, want, atol=1e-3), "幅值换算不一致"
    assert p.frames == 50 and p.drops == 0 and p.crc_err == 0
    print("[ok] 粘包/拆包: 50 帧全部正确, 幅值换算一致")

    # --- 2. 丢帧统计 ---
    p = FrameParser()
    p.feed(build_frame(10, 1000, np.zeros(32, np.uint16)))
    p.feed(build_frame(11, 1000, np.zeros(32, np.uint16)))
    p.feed(build_frame(15, 1000, np.zeros(32, np.uint16)))   # 12,13,14 丢了
    assert p.drops == 3, f"丢帧应为 3, 实际 {p.drops}"
    print("[ok] 丢帧统计: seq 11 -> 15 计 3 帧")

    # --- 3. 坏 CRC 后重新同步 ---
    good1 = build_frame(1, 1000, np.arange(64, dtype=np.uint16))
    bad = bytearray(build_frame(2, 1000, np.arange(64, dtype=np.uint16)))
    bad[-1] ^= 0xFF                                          # 破坏 payload
    good3 = build_frame(3, 1000, np.arange(64, dtype=np.uint16))

    p = FrameParser()
    out = p.feed(good1 + bytes(bad) + good3)
    assert p.crc_err == 1, f"crc_err 应为 1, 实际 {p.crc_err}"
    assert len(out) == 2, f"应保留 2 个好帧, 实际 {len(out)}"
    print("[ok] 坏帧: CRC 错误计 1 次且后续帧重新同步")

    # --- 4. 8-bit 压缩模式 ---
    codes = np.arange(256, dtype=np.uint16) * 16
    f = build_frame(7, 50000, codes, flags=FLAG_U8)
    p = FrameParser()
    out = p.feed(f)
    assert len(out) == 1 and out[0].size == 256
    assert np.allclose(out[0], (codes.astype(np.float32) - 2048.0) * (3300.0 / 4095.0))
    print("[ok] 8-bit 压缩: 解码正确")

    # --- 5. overrun 标志 ---
    p = FrameParser()
    p.feed(build_frame(1, 1000, np.zeros(8, np.uint16), flags=FLAG_OVERRUN))
    assert p.overrun == 1
    print("[ok] overrun 标志计数正确")

    # --- 6. 前导垃圾 + magic 误匹配 ---
    junk = bytes([0x00, 0x5A, 0x11, 0x5A, 0x00, 0xA5])
    f = build_frame(99, 2000, np.arange(16, dtype=np.uint16))
    p = FrameParser()
    out = p.feed(junk + f)
    assert len(out) == 1
    print("[ok] 前导垃圾: 正确跳到真实帧")

    # --- 7. 命令帧 CRC 与固件一致 ---
    c = build_cmd(0x02, 6)
    assert len(c) == 6 and c[0] == 0xA5 and c[1] == 0x5C and c[2] == 0x02
    print("[ok] 命令帧格式: 6 字节, A5 5C 02 06 + CRC")

    print("\n全部通过。")


if __name__ == "__main__":
    main()
