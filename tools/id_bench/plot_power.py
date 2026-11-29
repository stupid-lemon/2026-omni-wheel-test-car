"""把功率标定 CSV 画成曲线：转速/速度 - 功率、转速/速度 - 电流。

用法:
    python plot_power.py --csv runs/power_spin_xxx.csv [--out runs/power_spin.png]
                         [--xlabel "车体自转 rpm"] [--kind spin]

会同时给出线性拟合与 R²，并把"待机功耗"单列成参考线——因为功率表在前
0.16 A 是不含电机出力的，曲线截距才有物理意义。
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

IDLE_CURRENT_A = 0.16
IDLE_POWER_W = 3.8


def load(path: Path):
    x, a, v, w, tel = [], [], [], [], []
    with path.open("r", encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            if not row.get("meter_power_w"):
                continue
            x.append(float(row["setpoint"]))
            a.append(float(row["meter_current_a"]))
            v.append(float(row["bus_voltage_v"]))
            w.append(float(row["meter_power_w"]))
            tel.append(float(row["tel_cmd_sum_a"]) if row.get("tel_cmd_sum_a") else float("nan"))
    return (np.array(x), np.array(a), np.array(v), np.array(w), np.array(tel))


def fit(x, y):
    k, b = np.polyfit(x, y, 1)
    pred = k * x + b
    ss_res = float(np.sum((y - pred) ** 2))
    ss_tot = float(np.sum((y - y.mean()) ** 2))
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else 1.0
    return k, b, r2


def main() -> int:
    ap = argparse.ArgumentParser(description="功率标定曲线")
    ap.add_argument("--csv", required=True)
    ap.add_argument("--out", default=None)
    ap.add_argument("--xlabel", default="car spin (rpm)")
    ap.add_argument("--title", default="Power calibration")
    args = ap.parse_args()

    path = Path(args.csv)
    out = Path(args.out) if args.out else path.with_suffix(".png")

    x, a, v, w, tel = load(path)
    if x.size == 0:
        print("CSV 里没有 meter_* 读数，先用 meter_fill.py 填")
        return 1

    kw, bw, r2w = fit(x, w)
    ka, ba, r2a = fit(x, a)
    w_net = w - IDLE_POWER_W

    fig, axes = plt.subplots(1, 2, figsize=(12, 4.6))

    ax = axes[0]
    ax.plot(x, w, "o", ms=7, color="#c0392b", label="meter P (bus)")
    xs = np.linspace(x.min(), x.max(), 50)
    ax.plot(xs, kw * xs + bw, "-", color="#c0392b", lw=1.2,
            label=f"P = {kw:.3f}*x {bw:+.2f}  R2={r2w:.4f}")
    ax.axhline(IDLE_POWER_W, ls=":", color="gray", lw=1.0, label=f"idle {IDLE_POWER_W} W")
    for xi, wi in zip(x, w_net):
        ax.annotate(f"{wi:.1f} W net", (xi, wi + IDLE_POWER_W),
                    textcoords="offset points", xytext=(0, 8), ha="center", fontsize=8, color="#555")
    ax.set_xlabel(args.xlabel)
    ax.set_ylabel("power (W)")
    ax.set_title(f"{args.title}: power")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)

    ax = axes[1]
    ax.plot(x, a, "s", ms=6, color="#2c3e50", label="meter I (bus)")
    ax.plot(xs, ka * xs + ba, "-", color="#2c3e50", lw=1.2,
            label=f"I = {ka:.4f}*x {ba:+.3f}  R2={r2a:.4f}")
    ax.axhline(IDLE_CURRENT_A, ls=":", color="gray", lw=1.0, label=f"idle {IDLE_CURRENT_A} A")
    ax2 = ax.twinx()
    ax2.plot(x, v, "^", ms=5, color="#16a085", alpha=0.7, label="bus V")
    ax2.set_ylabel("bus voltage (V)", color="#16a085")
    ax2.tick_params(axis="y", colors="#16a085")
    ax.set_xlabel(args.xlabel)
    ax.set_ylabel("current (A)")
    ax.set_title(f"{args.title}: current & voltage")
    ax.grid(alpha=0.3)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, fontsize=8, loc="upper left")

    fig.tight_layout()
    fig.savefig(out, dpi=150)
    print(f"图 -> {out}")
    print(f"功率拟合: P = {kw:.3f}*x {bw:+.2f} W   R2={r2w:.4f}")
    print(f"电流拟合: I = {ka:.4f}*x {ba:+.3f} A   R2={r2a:.4f}")
    for xi, ai, vi, wi, ti in zip(x, a, v, w, tel):
        print(f"  x={xi:>6.1f}  {ai:>5.2f} A  {vi:>6.2f} V  {wi:>6.1f} W  "
              f"净 {wi - IDLE_POWER_W:>6.1f} W   遥测ΣI {ti:>5.2f} A")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
