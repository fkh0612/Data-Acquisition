# -*- coding: utf-8 -*-
"""协议定义与帧解析（无 GUI 依赖，可单独单元测试）。

与固件 protocol.h 严格对应:
  16 字节小端帧头 + uint16 payload, CRC16-CCITT-FALSE。
"""

import binascii
import struct

import numpy as np

MAGIC = 0xA55A
VERSION = 2
HDR_FMT = "<HBBIIHH"
HDR_LEN = struct.calcsize(HDR_FMT)      # 16
MAX_COUNT = 8192

FLAG_OVERRUN = 0x01
FLAG_PAUSED = 0x02
FLAG_U8 = 0x04
FLAG_ACK = 0x08

VREF_MV = 3300.0
ADC_MID = 2048.0
ADC_MAX = 4095.0

CMD_PING = 0x01
CMD_SET_RATE = 0x02
CMD_PAUSE = 0x03
CMD_RESUME = 0x04
CMD_RESET_SEQ = 0x05

RATES = [1000, 2000, 5000, 10000, 20000, 50000, 100000]


def build_cmd(cmd: int, param: int = 0) -> bytes:
    """构造 6 字节下行命令帧。"""
    body = struct.pack("<BBBB", 0xA5, 0x5C, cmd, param)
    return body + struct.pack("<H", binascii.crc_hqx(body, 0xFFFF))


def build_frame(seq, fs, codes, *, version=VERSION, flags=0, crc=None) -> bytes:
    """测试用：把 ADC 码值打包成设备帧。"""
    codes = np.asarray(codes)
    if flags & FLAG_U8:
        payload = (codes >> 4).astype(np.uint8).tobytes()
    else:
        payload = codes.astype("<u2").tobytes()
    count = int(codes.size)
    if crc is None:
        crc = binascii.crc_hqx(payload, 0xFFFF)
    hdr = struct.pack(HDR_FMT, MAGIC, version, flags, seq & 0xFFFFFFFF,
                      fs, count, crc)
    return hdr + payload


class FrameParser:
    """流式解析器：处理粘包、拆包、坏帧、magic 误匹配。"""

    def __init__(self):
        self.buf = bytearray()
        self.last_seq = None
        self.frames = 0
        self.crc_err = 0
        self.drops = 0
        self.overrun = 0
        self.nbytes = 0
        self.fs = 0
        self.samples = 0

    def _mv(self, codes):
        return (codes.astype(np.float32) - ADC_MID) * (VREF_MV / ADC_MAX)

    def feed(self, data: bytes):
        """喂入任意长度字节流，返回本次解析出的 float32 幅值数组列表(mV)。"""
        out = []
        buf = self.buf
        buf.extend(data)

        # 防止长时间收不到合法帧导致缓冲无限增长
        if len(buf) > (1 << 20):
            del buf[:len(buf) - (1 << 16)]

        off = 0
        while True:
            i = buf.find(b"\x5a\xa5", off)
            if i < 0:
                off = max(0, len(buf) - 1)   # 保留最后 1 字节，magic 可能被拆开
                break
            if len(buf) - i < HDR_LEN:
                off = i
                break

            _magic, ver, flags, seq, fs, count, crc = struct.unpack_from(HDR_FMT, buf, i)
            if ver != VERSION or count == 0 or count > MAX_COUNT:
                off = i + 1
                continue

            width = 1 if (flags & FLAG_U8) else 2
            total = HDR_LEN + count * width
            if len(buf) - i < total:
                off = i
                break

            payload = bytes(buf[i + HDR_LEN:i + total])
            off = i + total

            if binascii.crc_hqx(payload, 0xFFFF) != crc:
                self.crc_err += 1
                continue

            if width == 2:
                codes = np.frombuffer(payload, dtype="<u2").astype(np.float32)
            else:
                codes = np.frombuffer(payload, dtype=np.uint8).astype(np.float32) * 16.0

            out.append(self._mv(codes))

            self.frames += 1
            self.nbytes += total
            self.samples += count
            self.fs = fs
            if flags & FLAG_OVERRUN:
                self.overrun += 1
            if self.last_seq is not None:
                gap = (seq - self.last_seq - 1) & 0xFFFFFFFF
                if 0 < gap < 0x80000000:
                    self.drops += gap
            self.last_seq = seq

        if off:
            del buf[:off]
        return out

    def stats(self):
        return {
            "frames": self.frames,
            "crc_err": self.crc_err,
            "drops": self.drops,
            "overrun": self.overrun,
            "nbytes": self.nbytes,
            "fs": self.fs,
            "samples": self.samples,
        }
