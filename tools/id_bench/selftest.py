#!/usr/bin/env python3
"""自检基线：已知真值 -> 仿真板子 -> 同一套拟合代码 -> 看能不能还原。

这是整套流程的"体检"：
  * 如果这里过不了，说明拟合或协议有 bug，别去怀疑真车的物理；
  * 如果这里过了但真车数据还原不出来，说明模型外还有东西（大间隙、齿槽、电流环非线性……），
    那是物理问题，不是工具问题。

用法：python selftest.py [--seeds 0 7] [--verbose]
"""

import argparse
import sys

import numpy as np

import id_fit
import protocol as P
import scenarios
from plant import QUANT_DEG_S, SimLink, reference_plants

TOL = {"ic": 0.08, "beta": 0.15, "J": 0.25}  # 允许误差：i_c 8%，β 15%，J 25%


def collect(seed=0, scenario="all"):
    plants = reference_plants()
    link = SimLink(plants, seed=seed)
    link.send(P.cmd_arm())
    link.spin(0.2)
    rec = scenarios.Recorder()
    scenarios.SCENARIOS[scenario](link, rec)
    link.send(P.cmd_dis())
    link.spin(0.2)
    frames = link.take()
    arr = P.frames_to_arrays(frames)
    return plants, arr, rec.segments


def check_parser():
    """协议健壮性：往流里塞垃圾字节和坏校验，必须还能跟上同步。"""
    good = b"\xA5\x5A" + np.arange(P.CHANNELS, dtype="<f4").tobytes()
    ck = 0
    for b in good[2:]:
        ck ^= b
    good += bytes([ck])
    junk = b"\xA5\x5A\x11\x22\x33" + b"\x00" * 40 + b"\xA5"
    p = P.FrameParser()
    out = p.feed(junk + good * 3)
    ok = len(out) == 3 and all(abs(f[3] - 3.0) < 1e-6 for f in out)
    print("[协议] 坏帧/垃圾字节后重同步：%s（收到 %d 帧，丢弃 %d 次假同步）"
          % ("通过" if ok else "失败", len(out), p.resync))
    return ok


def compare(truth, res, arr, label=""):
    print("\n=== %s 还原精度 ===" % label)
    print("%-4s %-18s %-18s %-20s" % ("轮", "i_c [A]", "β [A/(deg/s)]", "J_I"))
    ok = True
    for w in range(4):
        e = res.get(w)
        p = truth[w]
        if not e:
            print("%-4s 没有结果" % id_fit.SIGN_NAMES[w])
            ok = False
            continue
        errs = {}
        for key, tv, ev in (("ic", p.ic, e["ic"]), ("beta", p.beta, e["beta"]), ("J", p.J, e["J"])):
            if not np.isfinite(ev):
                errs[key] = float("nan")
                ok = False
            else:
                errs[key] = (ev - tv) / tv
                if abs(errs[key]) > TOL[key]:
                    ok = False
        print(
            "%-4s %7.3f→%7.3f(%+5.1f%%)  %.3e→%.3e(%+5.1f%%)  %.3e→%.3e(%+5.1f%%)"
            % (
                id_fit.SIGN_NAMES[w],
                p.ic, e["ic"], errs["ic"] * 100,
                p.beta, e["beta"], errs["beta"] * 100,
                p.J, e["J"], errs["J"] * 100,
            )
        )
    dur, n, gap, dropped = P.gap_stats(arr["t"])
    print("数据：%.1f s，%d 点（%.0f Hz），最大间隔 %.1f ms，丢 %d 帧，量化 %.4f deg/s"
          % (dur, n, n / dur, gap, dropped, QUANT_DEG_S))
    return ok


def check_breakaway(segments, arr, truth):
    """T4：斜坡段里轮子第一次动起来时的电流，应当接近 i_break。"""
    print("\n=== 启动电流 i_break（T4 斜坡）===")
    ok = True
    ramps = [s for s in segments if s["name"].startswith("t4")]
    if not ramps:
        return True
    for w in range(4):
        vals = []
        for seg in ramps:
            m = (arr["t"] >= seg["t0"]) & (arr["t"] <= seg["t1"])
            if m.sum() < 20:
                continue
            v = np.abs(arr["vel"][m, w])
            i = np.abs(arr["cmd"][m, w])
            moved = np.nonzero(v > 10.0)[0]
            if len(moved) > 0:
                vals.append(float(i[moved[0]]))
        if not vals:
            print("%-4s 没有检测到启动（斜坡没爬够？）" % id_fit.SIGN_NAMES[w])
            ok = False
            continue
        med = float(np.median(vals))
        err = (med - truth[w].ibreak) / truth[w].ibreak
        flag = "" if abs(err) < 0.25 else "  <-- 偏差大"
        print("%-4s 中位 %5.3f A（真值 %.3f，%+5.1f%%），样本 %d 个，范围 %.2f~%.2f"
              % (id_fit.SIGN_NAMES[w], med, truth[w].ibreak, err * 100, len(vals), min(vals), max(vals)))
        if abs(err) >= 0.25:
            ok = False
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, nargs="+", default=[0])
    ap.add_argument("--scenario", default="all")
    args = ap.parse_args()

    good = check_parser()
    for seed in args.seeds:
        print("\n---- 仿真 seed=%d ----" % seed)
        truth, arr, segments = collect(seed, args.scenario)
        if arr is None:
            print("没有采到数据")
            return 1
        res = id_fit.identify(segments, arr)
        good &= compare(truth, res, arr, "seed=%d" % seed)
        if args.scenario in ("all",):
            good &= check_breakaway(segments, arr, truth)

    print("\n自检结论：%s" % ("通过，流程可用" if good else "不通过，先修工具再上车"))
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
