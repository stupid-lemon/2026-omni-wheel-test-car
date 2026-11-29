"""实验流程。真板和仿真跑的是同一份代码（自检才有意义）。

安全约定：
  * 每次发指令后必须每 100 ms 重发一次，板子的死手开关是 250 ms —— 上位机一挂，轮子
    自动断流，不需要人去按什么。
  * 所有多轮同时出力的动作都用"纯平移"符号组合 [w, w, -w, -w]（A B 正、C D 负），
    这样四个轮子的反力矩互相抵消偏航分量，台架上不会自己甩头。
"""

import protocol as P

REFRESH_S = 0.1

# T1 扫描点（deg/s）。50~600 这些低速点的保持时间按"转满 2 圈"算，不然齿槽效应糊在
# 结果里；3200/3500 只用来做能力检查，不进拟合（见下）。
T1_SPEEDS = [50, 100, 150, 200, 300, 450, 600, 800, 1000, 1300, 1600, 2000, 2400, 2800, 3200, 3500]
FIT_MAX_SPEED = 3000.0  # 超过这个转速反电动势开始吃掉母线电压，电流→转矩不再线性


def dwell_s(w):
    """一个稳态点保持多久：至少 1 s，且至少转 2 圈。"""
    return min(15.0, max(1.0, 2.0 * 360.0 / abs(w)))


class Recorder:
    def __init__(self):
        self.segments = []

    def add(self, name, t0, t1, target, mode):
        self.segments.append({"name": name, "t0": float(t0), "t1": float(t1), "target": [float(x) for x in target], "mode": mode})


def hold(link, cmd, seconds):
    """发一条指令并保持 seconds 秒（期间按 REFRESH_S 重发，绕过死手开关）。"""
    link.send(cmd)
    t0 = link.now_board()
    remaining = seconds
    while remaining > 1e-6:
        step = min(REFRESH_S, remaining)
        link.spin(step)
        remaining -= step
        if remaining > 1e-6:
            link.send(cmd)
    return t0, link.now_board()


def _trans(w):
    """单值 -> 纯平移的四轮符号组合。"""
    return [w, w, -w, -w]


# ----------------------------------------------------------------


def arm(link):
    """每个场景自己负责 ARM：DIS 之后不重新 ARM，后面的 W/I 会被板子直接忽略。"""
    hold(link, P.cmd_arm(), 0.15)


def scenario_smoke(link, rec, speed=500.0, duration=2.0):
    """先来一发小的：确认四轮都动、方向对、没有异常。"""
    hold(link, P.cmd_dis(), 0.3)
    arm(link)
    targets = _trans(speed)
    t0, t1 = hold(link, P.cmd_wheel(*targets), duration)
    rec.add("smoke_fwd", t0, t1, targets, "wheel")
    hold(link, P.cmd_coast(), 1.5)
    hold(link, P.cmd_dis(), 0.3)


def scenario_t1(link, rec, speeds=None):
    """T1 恒速扫描。正反两个方向各扫一遍，得到 i_c 的正负与 β。"""
    speeds = speeds or T1_SPEEDS
    arm(link)
    for direction in (1, -1):
        for w in speeds:
            targets = [direction * x for x in _trans(w)]
            t0, t1 = hold(link, P.cmd_wheel(*targets), dwell_s(w) + 0.4 + abs(w) / 6000.0)
            rec.add("t1_%s%d" % ("p" if direction > 0 else "n", int(w)), t0, t1, targets, "wheel")
        hold(link, P.cmd_coast(), 1.0)


def scenario_t2(link, rec, spin_up=3000.0, repeats=2):
    """T2 自由滑行：拉到 spin_up 后断流，靠指数衰减率拿 β/J_I。"""
    arm(link)
    for r in range(repeats):
        targets = _trans(spin_up)
        hold(link, P.cmd_wheel(*targets), 3.0)
        t0, t1 = hold(link, P.cmd_coast(), 3.0)
        rec.add("t2_coast%d" % r, t0, t1, [0.0] * 4, "coast")
        # 等彻底停住，避免上一轮的残余速度混进下一段
        hold(link, P.cmd_coast(), 1.0)


def scenario_t3(link, rec, currents=(2.0, 3.0, 4.0, 6.0, 8.0)):
    """T3 开环电流阶跃：独立验证 J_I（和 T2 的滑行法互为交叉验证）。"""
    arm(link)
    for i in currents:
        hold(link, P.cmd_coast(), 0.8)
        targets = _trans(i)
        t0, t1 = hold(link, P.cmd_current(*targets), 0.18)
        rec.add("t3_%gA" % i, t0, t1, targets, "current")
        hold(link, P.cmd_coast(), 1.2)


def scenario_t4(link, rec, repeats=6, top=3.0, step_a=0.05, step_s=0.05):
    """T4 启动摩擦：从 0 慢慢爬电流，看轮子什么时候开始动。

    齿槽让静摩擦随转子角度周期性变化，所以重复多次（每次先让转子滚到新位置），
    最后报中位数而不是单个值。"""
    arm(link)
    for r in range(repeats):
        # 先滚到一个新角度
        hold(link, P.cmd_wheel(*_trans(400.0 if r % 2 == 0 else -400.0)), 0.35)
        hold(link, P.cmd_coast(), 1.5)
        t0 = link.now_board()
        a = 0.0
        while a < top:
            a = min(top, a + step_a)
            link.send(P.cmd_current(*_trans(a)))
            link.spin(step_s)
        t1 = link.now_board()
        rec.add("t4_ramp%d" % r, t0, t1, [0.0] * 4, "current")
        hold(link, P.cmd_coast(), 1.0)


def scenario_v(link, rec, vx=1.0, duration=2.0):
    """车体阶跃：走固件里完整的遥控链路（斜坡+限幅+PID），用于落地后的响应测试。

    每次阶跃前先把车体目标压回 0 并等它真正停住，否则固件里的车体斜坡会从上一次的
    末速接着往下走，测出来的"反向阶跃"其实是"从 +1 m/s 反向到 -1 m/s"的扫掠。
    """
    arm(link)
    for sign in (1, -1):
        hold(link, P.cmd_body(0.0, 0.0, 0.0), 0.6)
        t0, t1 = hold(link, P.cmd_body(sign * vx, 0.0, 0.0), duration)
        rec.add("v_vx%+d" % sign, t0, t1, [0.0] * 4, "body")
    hold(link, P.cmd_body(0.0, 0.0, 0.0), 0.6)


def scenario_all(link, rec):
    scenario_smoke(link, rec, speed=400.0, duration=1.5)
    scenario_t1(link, rec)
    scenario_t2(link, rec)
    scenario_t3(link, rec)
    scenario_t4(link, rec)


SCENARIOS = {
    "smoke": scenario_smoke,
    "t1": scenario_t1,
    "t2": scenario_t2,
    "t3": scenario_t3,
    "t4": scenario_t4,
    "v": scenario_v,
    "all": scenario_all,
}
