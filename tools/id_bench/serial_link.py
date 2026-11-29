"""真板连接：USB CDC 虚拟串口，非阻塞收发。"""

import time

import serial

from protocol import FrameParser


class SerialLink:
    def __init__(self, port, baudrate=115200):
        self.ser = serial.Serial(port, baudrate, timeout=0.005)
        self.ser.reset_input_buffer()
        self.parser = FrameParser()
        self.frames = []
        self._last_t = 0.0

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    def send(self, data):
        self.ser.write(data)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while True:
            n = self.ser.in_waiting
            chunk = self.ser.read(n if n else 1)
            if chunk:
                got = self.parser.feed(chunk)
                if got:
                    self.frames.extend(got)
                    last = got[-1]
                    # 与 protocol.frames_to_arrays 一致：板子时间统一转成"秒"
                    self._last_t = (last[0] + last[1] * 1e-3) * 1e-3
            if time.monotonic() >= end:
                break

    def now_board(self):
        return self._last_t

    def last_frame(self):
        return self.frames[-1] if self.frames else None

    def take(self):
        out = self.frames
        self.frames = []
        return out
