"""板子 <-> 上位机 协议：回传帧解析 + 命令构造。

回传帧（63 字节，正好一个 USB 全速包）：
    A5 5A | 15 x float32 小端 | XOR 校验(前 60 字节)
通道：
    0  t_ms        毫秒（dwt_getUs()/1000）
    1  t_us_frac   毫秒内微秒 0..999   -> t = t_ms + t_us_frac/1000
    2..5           四轮实测速度 deg/s（A B C D）
    6..9           四轮命令电流 A
    10..13         四轮反馈电流 A（C620 ±16384=±20A，仅供诊断）
    14             模式码 0=遥控 1=ARM空闲 2=转速闭环 3=开环电流 4=滑行 5=车体
"""

import struct

import numpy as np

SYNC = b"\xA5\x5A"
CHANNELS = 19
MODE_INDEX = 18  # 帧里模式码所在通道
PAYLOAD = CHANNELS * 4
FRAME_BYTES = 2 + PAYLOAD + 1  # 79

MODE_NORMAL, MODE_IDLE, MODE_WHEEL, MODE_CURRENT, MODE_COAST, MODE_BODY = range(6)
MODE_SPOT = 6  # O：单轮点动，用来确认轮位标号

_FLOATS = struct.Struct("<%df" % CHANNELS)


class FrameParser:
    """把字节流切成帧。校验失败或同步丢失只丢字节，不抛异常。"""

    def __init__(self):
        self._buf = bytearray()
        self.bad_checksum = 0
        self.resync = 0

    def feed(self, data):
        self._buf += data
        out = []
        buf = self._buf
        while True:
            i = buf.find(SYNC)
            if i < 0:
                # 没有同步字：留一个字节（可能是 A5），其余丢掉
                if len(buf) > 1:
                    del buf[: len(buf) - 1]
                break
            if i:
                del buf[:i]
            if len(buf) < FRAME_BYTES:
                break
            frame = bytes(buf[:FRAME_BYTES])
            checksum = 0
            for b in frame[2 : 2 + PAYLOAD]:
                checksum ^= b
            if checksum != frame[-1]:
                self.bad_checksum += 1
                del buf[:1]  # 假同步，跳过这个 A5 继续找
                self.resync += 1
                continue
            out.append(_FLOATS.unpack_from(frame, 2))
            del buf[:FRAME_BYTES]
        return out

    def flush(self):
        self._buf.clear()


def frames_to_arrays(frames):
    """[frame, ...] -> dict of numpy arrays。t 统一换算成**秒**。"""
    if not frames:
        return None
    a = np.array(frames, dtype=np.float64)
    t = (a[:, 0] + a[:, 1] * 1e-3) * 1e-3
    return {
        "t": t,
        "vel": a[:, 2:6],
        "cmd": a[:, 6:10],
        "fb": a[:, 10:14],
        "tgt": a[:, 14:18],
        "mode": a[:, 18].astype(np.int32),
    }


def gap_stats(t):
    """返回 (总时长秒, 采样数, 最大间隔毫秒, 按 2ms 标称估计的丢帧数)。"""
    if len(t) < 2:
        return 0.0, len(t), 0.0, 0
    d = np.diff(t)
    nominal = 0.002
    return float(t[-1] - t[0]), len(t), float(d.max() * 1e3), int(np.sum(np.maximum(0, np.round(d / nominal) - 1)))


# ---------------------------- 命令 ----------------------------


def cmd_arm():
    return b"ARM\n"


def cmd_dis():
    return b"DIS\n"


def cmd_coast():
    return b"Z\n"


def cmd_float(tag, values):
    return ("%s %s\n" % (tag, " ".join("%.4f" % v for v in values))).encode()


def cmd_wheel(a, b, c, d):
    return cmd_float("W", (a, b, c, d))


def cmd_current(a, b, c, d):
    return cmd_float("I", (a, b, c, d))


def cmd_body(vx, vy, wz):
    return cmd_float("V", (vx, vy, wz))


def cmd_spot(wheel, speed_deg_s):
    """单轮点动：轮号 1..4 = A..D。"""
    return ("O %d %.1f\n" % (wheel, speed_deg_s)).encode("ascii")
