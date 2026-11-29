"""遥控实录分析：四轮起步时间、同步性、电流峰值、稳态误差。

用法：
    python drive_report.py [--run runs/xxx.npz] [--png out.png]

不做任何拟合，只做时域统计，方便直接看推杆那一刻四轮的表现。
"""

import argparse
import glob
import os

import numpy as np

import protocol as P
import host_logger

WHEEL_NAMES = ["A前", "B右", "C后", "D左"]
PLOT_NAMES = ["A (front)", "B (right)", "C (rear)", "D (left)"]


def load_latest(pattern="runs/*_drive*.npz"):
    files = sorted(glob.glob(pattern))
    if not files:
        raise SystemExit("没有找到实录文件")
    return files[-1]


def segments(t, tgt, min_jump=150.0, min_hold=0.25):
    """找出目标值发生台阶的段：返回 [(i0, i1, target_vec)]。"""
    n = tgt.shape[0]
    mag = np.max(np.abs(tgt), axis=1)
    active = mag > min_jump
    out = []
    i = 0
    while i < n:
        if not active[i]:
            i += 1
            continue
        j = i
        while j < n and active[j]:
            j += 1
        if t[j - 1] - t[i] >= min_hold:
            out.append((i, j))
        i = j
    return out


def rise_time(t, v, tgt_abs, lo=0.10, hi=0.90):
    """从该段起点到达到 lo/hi 比例目标速度的时间（ms）。"""
    if tgt_abs < 50.0:
        return np.nan
    a = np.abs(v)
    i_lo = np.argmax(a >= lo * tgt_abs)
    i_hi = np.argmax(a >= hi * tgt_abs)
    if a[i_hi] < hi * tgt_abs or i_hi <= i_lo:
        return np.nan
    return (t[i_hi] - t[i_lo]) * 1000.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", default=None)
    ap.add_argument("--png", default=None)
    args = ap.parse_args()

    path = args.run or load_latest()
    if path.endswith(".npz"):
        path = path[:-4]
    d, _segs = host_logger.load_run(path)
    t = d["t"]
    t = t - t[0]
    vel = d["vel"]
    tgt = d["tgt"]

    moved = np.max(np.abs(vel), axis=1) > 5.0
    if not moved.any():
        raise SystemExit("这段数据里四个轮子都没动（vel 全 0）")

    # 去掉跟车无关的首尾静止
    idx = np.where(moved)[0]
    t0, t1 = max(0, idx[0] - 10), min(len(t) - 1, idx[-1] + 10)
    t, vel, tgt = t[t0:t1], vel[t0:t1], tgt[t0:t1]

    print("文件: %s" % os.path.basename(path))
    print("有效时长: %.1f s  采样 %d  平均周期 %.2f ms"
          % (t[-1] - t[0], len(t), np.median(np.diff(t)) * 1000.0))

    segs = segments(t, tgt)
    print("\n共 %d 段动作" % len(segs))

    head = "  #  时长s  动作        " + "  ".join("%9s" % n for n in WHEEL_NAMES)
    print(head)

    mags = np.max(np.abs(tgt), axis=1)
    all_peak = np.zeros(4)
    all_rt = [[] for _ in range(4)]
    for k, (i, j) in enumerate(segs):
        tv = np.mean(tgt[i:j], axis=0)
        dur = t[j - 1] - t[i]
        label = classify(tv)
        rts = []
        for w in range(4):
            rt = rise_time(t[i:j], vel[i:j, w], abs(tv[w]))
            rts.append(rt)
            if np.isfinite(rt):
                all_rt[w].append(rt)
        print("  %2d  %5.1f  %-8s  " % (k, dur, label)
              + "  ".join("%9s" % ("%.0fms" % r if np.isfinite(r) else "-")
                          for r in rts))

    print("\n各轮起步时间（10-90%%，中位数）：")
    for w in range(4):
        v = all_rt[w]
        if v:
            print("  %s  %.0f ms  (n=%d, 范围 %.0f-%.0f)"
                  % (WHEEL_NAMES[w], np.median(v), len(v), min(v), max(v)))
        else:
            print("  %s  -" % WHEEL_NAMES[w])

    print("\n各轮电流峰值（全段）：")
    cmd = d.get("cmd")
    fb = d.get("fb")
    if cmd is not None:
        cmd = cmd[t0:t1]
        for w in range(4):
            print("  %s  命令 %5.2f A   反馈 %5.2f A"
                  % (WHEEL_NAMES[w],
                     np.max(np.abs(cmd[:, w])),
                     np.max(np.abs(fb[t0:t1, w])) if fb is not None else float("nan")))

    print("\n稳态一致性（各段末 0.2 s 的四轮偏差）：")
    for k, (i, j) in enumerate(segs):
        w0 = max(i, j - int(0.2 / np.median(np.diff(t))))
        tv = np.abs(np.mean(tgt[w0:j], axis=0))
        vv = np.abs(np.mean(vel[w0:j], axis=0))
        err = (vv - tv) / np.maximum(tv, 1.0) * 100.0
        print("  %2d  %-8s 偏差%%: " % (k, classify(np.mean(tgt[i:j], axis=0)))
              + "  ".join("%+6.1f" % e for e in err))

    if args.png:
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            fig, ax = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
            for w in range(4):
                ax[0].plot(t, vel[:, w], lw=1.0, label=PLOT_NAMES[w])
                ax[1].plot(t, cmd[:, w] if cmd is not None else np.zeros_like(t))
            ax[0].set_ylabel("wheel speed (deg/s)")
            ax[0].legend(ncol=4, fontsize=8)
            ax[0].grid(alpha=0.3)
            ax[1].set_ylabel("command current (A)")
            ax[1].set_xlabel("time (s)")
            ax[1].grid(alpha=0.3)
            fig.tight_layout()
            fig.savefig(args.png, dpi=130)
            print("\n图: %s" % args.png)
        except Exception as e:  # noqa: BLE001
            print("\n画图失败: %s" % e)


def classify(tv):
    """按四轮符号判断基本动作。"""
    s = np.sign(tv)
    if np.all(s[[0, 1]] > 0) and np.all(s[[2, 3]] < 0):
        return "前进"
    if np.all(s[[0, 1]] < 0) and np.all(s[[2, 3]] > 0):
        return "后退"
    if s[0] > 0 and s[1] < 0 and s[2] < 0 and s[3] > 0:
        return "左旋"
    if s[0] < 0 and s[1] > 0 and s[2] > 0 and s[3] < 0:
        return "右旋"
    if (s[0] * s[1] < 0) and (np.sign(tv[0]) == np.sign(tv[2])):
        return "横移"
    return "混合"


if __name__ == "__main__":
    main()
