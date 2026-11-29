"""对比车体阶跃（v 场景）的四轮响应：上升时间、超调、稳态误差、峰值电流。

用法：
    python analyze_v.py runs\\20261128_224059_v.npz [...]
每个 npz 出两段（vx=+1 与 vx=-1），每段四轮一行。
"""
import sys
import glob
import numpy as np

import host_logger

WHEELS = ["A前", "B右", "C后", "D左"]
# X 型布局纯平移（vx>0）时四个轮子的转向：A/B 正、C/D 负。
WHEEL_DIR = [1.0, 1.0, -1.0, -1.0]


def metrics(t, vel, cmd, fb, wheel, sign):
    s = sign * WHEEL_DIR[wheel]
    v = vel[:, wheel] * s  # 折成正向，便于下坡段一起比
    c = cmd[:, wheel] * s
    f = fb[:, wheel] * s
    vmax = v.max()
    if vmax < 20.0:
        return None
    lo, hi = 0.1 * vmax, 0.9 * vmax
    i_lo = np.argmax(v >= lo)
    i_hi = np.argmax(v >= hi)
    rise = (t[i_hi] - t[i_lo]) * 1e3
    # 稳态取最后 0.4 s
    tail = t > (t[-1] - 0.4)
    v_ss = v[tail].mean()
    # 超调：稳态值以上最多冲多少
    v_peak = v[t > t[i_hi]].max()
    overshoot = (v_peak - v_ss) / v_ss * 100.0 if v_ss > 0 else 0.0
    # 出错时刻的电流（加速段最大）
    c_peak = c.max()
    f_peak = f.max()
    return dict(rise=rise, ss=v_ss, os=overshoot, cpeak=c_peak, fpeak=f_peak, vmax=vmax)


def main(paths):
    for path in paths:
        data, segs = host_logger.load_run(path)
        t = data["t"]
        print("=" * 78)
        print(path)
        for seg in segs:
            name = seg["name"]
            if not name.startswith("v_vx"):
                continue
            sign = 1.0 if "vx+1" in name else -1.0
            m = (t >= seg["t0"]) & (t <= seg["t1"])
            if m.sum() < 50:
                print("  %s: 数据不足" % name)
                continue
            print("  [%s]  %.2f s / %d 点" % (name, seg["t1"] - seg["t0"], m.sum()))
            print("    轮  上升10-90  稳态     超调   峰值指令  峰值反馈")
            rises = []
            for w in range(4):
                r = metrics(t[m], data["vel"][m], data["cmd"][m], data["fb"][m], w, sign)
                if r is None:
                    print("    %s   --" % WHEELS[w])
                    continue
                rises.append(r["rise"])
                print("    %s  %6.1f ms  %7.1f  %5.1f%%  %7.2fA  %7.2fA"
                      % (WHEELS[w], r["rise"], r["ss"], r["os"], r["cpeak"], r["fpeak"]))
            if len(rises) == 4:
                print("    → 上升时间极差 %.1f ms，最大/最小 %.2f" % (max(rises) - min(rises), max(rises) / max(min(rises), 1e-6)))


if __name__ == "__main__":
    args = sys.argv[1:]
    if not args:
        args = sorted(glob.glob(r"runs\*_v.npz"))
    main(args)
