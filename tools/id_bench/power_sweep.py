"""功率标定（录像版）：按档位给速度跑一遍，档位之间留不同长度的停顿。

为什么这样设计：150 A 功率表没有数据接口，读数只能拍下来。
所以脚本只负责「把每个档位做成一段干净、可识别的平台」，
档间停顿长度递增（1.0 / 2.0 / 3.0 / 4.0 s），事后从视频里靠
「平台高度单调递增 + 间隙长度不同」两重线索对齐，不会认错档。

用法（先烧 chassis_ident 固件，板子 USB 接电脑）：
    python power_sweep.py --port COM3 --kind spin --auto    # 车体自旋 30/60/90/120 rpm
    python power_sweep.py --port COM3 --kind line --auto    # 直线 1/1.5/2/2.5/3 m/s
    python power_sweep.py --port COM3 --kind wheel --auto   # 四轮同向 30/60/90/120 rpm

不带 --auto 时每档结束会提示手填读数（老的用法）。

产物：runs/power_<kind>_<时间>.csv，含每档的墙钟时间、板子时间、遥测均值。
"""

import argparse
import csv
import math
import os
import sys
import time

import numpy as np

import protocol as P
import scenarios as S
from serial_link import SerialLink

STEPS = {
    "spin": [30.0, 60.0, 90.0, 120.0],   # 车体自旋，rpm
    "wheel": [30.0, 60.0, 90.0, 120.0],  # 四轮同向（相当于直线），轮子 rpm
    "line": [1.0, 1.5, 2.0, 2.5, 3.0],   # 直线，m/s
}


def rpm_to_rads(rpm):
    return rpm * 2.0 * math.pi / 60.0


def rpm_to_degs(rpm):
    return rpm * 6.0


def command_for(kind, value):
    if kind == "spin":
        return P.cmd_body(0.0, 0.0, rpm_to_rads(value))
    if kind == "wheel":
        w = rpm_to_degs(value)
        return P.cmd_wheel(w, w, -w, -w)
    return P.cmd_body(value, 0.0, 0.0)


def unit_of(kind):
    return {"spin": "rpm", "wheel": "rpm", "line": "m/s"}[kind]


def step_stats(frames):
    if not frames:
        return None
    arr = P.frames_to_arrays(frames)
    vel, cmd = arr["vel"], arr["cmd"]
    n = vel.shape[0]
    if n == 0:
        return None
    return {
        "n": n,
        "cmd_sum": float(np.abs(cmd).sum(axis=1).mean()),
        "vel_mean": float(np.abs(vel).mean()),
        "vel_abs": np.abs(vel).mean(axis=0),
        "duration": float(arr["t"][-1] - arr["t"][0]) if n > 1 else 0.0,
    }


def read_meter(prompt):
    raw = input(prompt).strip()
    if not raw:
        return None, None, None
    parts = [p for p in raw.replace(",", " ").replace("，", " ").split() if p]
    vals = []
    for p in parts[:3]:
        try:
            vals.append(float(p))
        except ValueError:
            vals.append(None)
    while len(vals) < 3:
        vals.append(None)
    return vals[0], vals[1], vals[2]


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--kind", choices=sorted(STEPS), default="spin")
    ap.add_argument("--settle", type=float, default=2.0, help="到位后等待稳定的秒数")
    ap.add_argument("--measure", type=float, default=3.0, help="平台保持时间（录像对齐用）")
    ap.add_argument("--gap", type=float, default=1.0, help="第一档前的停顿；之后每档 +0.5 s")
    ap.add_argument("--vbus", type=float, default=23.8, help="母线电压默认值")
    ap.add_argument("--auto", action="store_true", help="不提示读数（配套录像，事后读表）")
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)

    steps = STEPS[args.kind]
    unit = unit_of(args.kind)

    print("=" * 66)
    print(f"功率标定 · {args.kind} · {steps} {unit}")
    print(f"每档：稳 {args.settle:.1f}s -> 平台 {args.measure:.1f}s -> 停车，间隙逐档加长")
    if args.auto:
        print("模式：自动（请全程录像对着功率表，结束后把视频给我）")
    print("=" * 66)

    link = SerialLink(args.port)
    rows = []
    t_run0 = time.time()
    try:
        S.arm(link)
        for i, value in enumerate(steps):
            cmd = command_for(args.kind, value)
            label = f"{value:g} {unit}"
            gap = args.gap + 0.5 * i
            print(f"\n[{i + 1}/{len(steps)}] {label}   （前面停 {gap:.1f}s，平台 {args.measure:.1f}s）",
                  flush=True)
            S.hold(link, P.cmd_coast(), gap)        # 停顿：视频里区分档位的空隙（断流，但不解除接管）
            S.arm(link)                             # 每档重新 ARM，防中途被死手开关摘掉
            S.hold(link, cmd, args.settle)          # 上速
            link.take()                             # 丢掉爬升段
            t_board0 = link.now_board()
            t_wall0 = time.time()
            S.hold(link, cmd, args.measure)         # 平台：这段的读数就是要的
            t_wall1 = time.time()
            t_board1 = link.now_board()
            fr = link.take()
            S.hold(link, P.cmd_coast(), 0.3)        # 断流（保持接管，下一档才能给指令）

            st = step_stats(fr)
            row = {
                "step": i + 1,
                "kind": args.kind,
                "setpoint": value,
                "unit": unit,
                "wall_t0": round(t_wall0 - t_run0, 3),
                "wall_t1": round(t_wall1 - t_run0, 3),
                "wall_clock": time.strftime("%H:%M:%S", time.localtime(t_wall0)),
                "board_t0": None if t_board0 is None else round(t_board0, 3),
                "board_t1": None if t_board1 is None else round(t_board1, 3),
                "tel_cmd_sum_a": None if st is None else round(st["cmd_sum"], 3),
                "tel_vel_deg_s": None if st is None else round(st["vel_mean"], 1),
                "tel_frames": None if st is None else st["n"],
                "meter_current_a": None,
                "bus_voltage_v": args.vbus,
                "meter_power_w": None,
            }
            if not args.auto:
                cur, volt, watt = read_meter(f"  {label} -> 表读数(电流A 电压V 功率W): ")
                if volt is not None:
                    row["bus_voltage_v"] = volt
                row["meter_current_a"] = cur
                row["meter_power_w"] = watt if watt is not None else (
                    None if cur is None else round(cur * row["bus_voltage_v"], 2))
            rows.append(row)
            if st is not None:
                print("    遥测：Σ电流 %.2f A，均速 %.0f deg/s，%d 帧（%.1f s）"
                      % (st["cmd_sum"], st["vel_mean"], st["n"], st["duration"]), flush=True)
    finally:
        try:
            S.hold(link, P.cmd_dis(), 0.3)
        except Exception:
            pass
        link.close()

    stamp = time.strftime("%Y%m%d_%H%M%S")
    path = args.out or os.path.join("runs", f"power_{args.kind}_{stamp}.csv")
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    print("\n" + "=" * 66)
    print(f"{'档位':>10} {'遥测Σ电流A':>11} {'遥测W@'+str(args.vbus)+'V':>14} {'均速deg/s':>11}")
    for r in rows:
        tel_w = None if r["tel_cmd_sum_a"] is None else r["tel_cmd_sum_a"] * r["bus_voltage_v"]
        print(f"{r['setpoint']:>6g} {r['unit']:<4} {r['tel_cmd_sum_a'] or 0:>11.2f} "
              f"{(tel_w or 0):>14.0f} {r['tel_vel_deg_s'] or 0:>11.0f}")
    print(f"\n已保存 {path}")
    if args.auto:
        print("现在把录像文件路径给我，我抽帧读表，填进 meter_* 三列后出曲线。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
