"""仿真：按固件的行为复刻"生产 PID + 轮系 + 编码器量化"，供自检使用。

自检的意义：先用已知真值（i_c / β / J_I）造出"板子会发出来的那种数据"，再让**同一套**
拟合代码去还原。如果还原不了，说明是算法的问题；等上车采到真数据时就不用怀疑工具了。

单位统一：ω 用 deg/s，电流用 A，时间用 s。
    J_I·ω̇ = I − i_c·sign(ω) − β·ω
其中 J_I 的单位是 A·s²/deg（把转子+轮子惯量按 Kt·减速比折算成"等效电流"）。
"""

import math
import random

QUANT_DEG_S = 360.0 / 14.0 / 60.0  # 转子 1 rpm 折算到输出轴 = 0.42857 deg/s


class ProductionPid:
    """复刻 Framework/algorithm/pid.c + chassis.c 的参数：
    kp=0.004, ki=0.02, 输出 ±10 A, 积分限幅 ±2 A, 误差 >=300 deg/s 暂停积分。"""

    def __init__(self, kp=0.004, ki=0.02, out_limit=10.0, int_limit=2.0, separation=300.0):
        self.kp = kp
        self.ki = ki
        self.out_limit = out_limit
        self.int_limit = int_limit
        self.separation = separation
        self.integral = 0.0

    def reset(self):
        self.integral = 0.0

    def step(self, target, measurement, dt):
        err = target - measurement
        if abs(err) < self.separation:
            self.integral += self.ki * err * dt
            self.integral = max(-self.int_limit, min(self.int_limit, self.integral))
        out = self.kp * err + self.integral
        return max(-self.out_limit, min(self.out_limit, out))


class WheelPlant:
    """单个轮子。i_c 库仑摩擦、β 粘性摩擦、J 等效惯量、i_break 启动电流。"""

    def __init__(self, ic=0.45, beta=5.0e-4, J=2.8e-4, ibreak=0.55, vmax=4200.0):
        self.ic = ic
        self.beta = beta
        self.J = J
        self.ibreak = ibreak
        self.vmax = vmax
        self.w = 0.0

    def step(self, current, dt):
        w = self.w
        if abs(w) < 1.0 and abs(current) < self.ibreak:
            # 静摩擦力没被克服，轮子不动
            self.w = 0.0
            return 0.0
        sign = 1.0 if w > 0 else (-1.0 if w < 0 else (1.0 if current > 0 else -1.0))
        net = current - self.beta * w - self.ic * sign
        w_new = w + net / self.J * dt
        # 过零粘住：真实系统不会在 0 附近来回抖
        if w != 0.0 and (w_new > 0.0) != (w > 0.0) and abs(w_new) < 5.0:
            w_new = 0.0
        if abs(w_new) > self.vmax:
            w_new = math.copysign(self.vmax, w_new)
        self.w = w_new
        return w_new


class SimLink:
    """模拟一块板子：同样的命令、同样的 500 Hz 循环、同样的整帧丢包。

    接口和 SerialLink 一致：send(bytes) / spin(seconds) / take()。
    """

    def __init__(self, plants, drop_prob=0.02, jitter_us=500.0, seed=0):
        self.plants = plants
        self.pids = [ProductionPid() for _ in plants]
        self.drop_prob = drop_prob
        self.jitter = jitter_us * 1e-6
        self.rng = random.Random(seed)
        self.t = 0.0
        self.mode = 0
        self.armed = False
        self.target = [0.0] * 4
        self.ramp = [0.0] * 4
        self.open_a = [0.0] * 4
        self.lease_until = 0.0
        self._last_cmd = 0.0
        self._frames = []
        self._line = b""

    # ---- 板子侧 ----
    def _handle(self, line):
        line = line.decode("ascii", "ignore").strip()
        if not line:
            return
        parts = line.split()
        tag = parts[0]
        try:
            args = [float(x) for x in parts[1:]]
        except ValueError:
            return
        if tag == "ARM":
            self.armed = True
            self.mode = 1
            self.ramp = [0.0] * 4
            self.lease_until = self.t + 0.25
        elif tag == "DIS":
            self.armed = False
            self.mode = 0
            self.ramp = [0.0] * 4
            self.lease_until = 0.0
        elif not self.armed:
            return
        elif tag == "W" and len(args) == 4:
            self.target = [max(-4000.0, min(4000.0, v)) for v in args]
            self.mode = 2
            self.lease_until = self.t + 0.25
        elif tag == "I" and len(args) == 4:
            self.open_a = [max(-10.0, min(10.0, v)) for v in args]
            self.ramp = [0.0] * 4
            self.mode = 3
            self.lease_until = self.t + 0.25
        elif tag == "Z":
            self.ramp = [0.0] * 4
            self.mode = 4
            self.lease_until = self.t + 0.25
        else:
            return

    def _control(self, dt):
        if self.armed and self.t > self.lease_until:
            self.mode = 1
        cur = [0.0] * 4
        if self.mode == 2:
            slew = 6000.0 * dt
            for i, p in enumerate(self.plants):
                d = self.target[i] - self.ramp[i]
                d = max(-slew, min(slew, d))
                self.ramp[i] += d
                cur[i] = self.pids[i].step(self.ramp[i], p.w, dt)
        elif self.mode == 3:
            for i in range(4):
                self.pids[i].reset()
                cur[i] = self.open_a[i]
        else:
            for i in range(4):
                self.pids[i].reset()
        return cur

    # ---- 上位机侧 ----
    def send(self, data):
        self._line += data
        while b"\n" in self._line:
            line, self._line = self._line.split(b"\n", 1)
            self._handle(line)

    def spin(self, seconds):
        dt_nom = 0.002
        end = self.t + seconds
        while self.t < end:
            dt = dt_nom + self.rng.uniform(-self.jitter, self.jitter)
            cur = self._control(dt)
            vel = [p.step(cur[i], dt) for i, p in enumerate(self.plants)]
            self.t += dt
            if self.rng.random() < self.drop_prob:
                continue  # 整帧丢弃，和 usb_write 的非阻塞丢弃行为一致
            t_ms = self.t * 1000.0
            frac = (t_ms - int(t_ms)) * 1000.0
            frame = [float(int(t_ms)), float(frac)]
            frame += [round(round(v / QUANT_DEG_S) * QUANT_DEG_S, 6) for v in vel]  # 编码器量化
            frame += list(cur)
            frame += [c * 0.98 for c in cur]  # 反馈电流：给一点比例差，模拟电流环不完美
            frame.append(float(self.mode))
            self._frames.append(tuple(frame))
        return self._frames

    def take(self):
        out = self._frames
        self._frames = []
        return out

    def now_board(self):
        return self.t

    def last_frame(self):
        return self._frames[-1] if self._frames else None


def reference_plants():
    """四条轮子的"真值"，C 轮摩擦明显更大（对应测试报告里 C 轮电流是 D 的 2.7 倍）。"""
    return [
        WheelPlant(ic=0.45, beta=5.0e-4, J=2.8e-4, ibreak=0.55),  # A
        WheelPlant(ic=0.48, beta=5.2e-4, J=2.9e-4, ibreak=0.58),  # B
        WheelPlant(ic=1.10, beta=8.6e-4, J=3.0e-4, ibreak=1.30),  # C
        WheelPlant(ic=0.60, beta=6.1e-4, J=2.75e-4, ibreak=0.70),  # D
    ]
