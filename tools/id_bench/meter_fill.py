"""把功率表读数（电流/电压/功率）填进 power_sweep.py 生成的 CSV。

用法:
    python meter_fill.py --csv runs/power_spin_xxx.csv --json meter.json

meter.json 形如:
    {"1": {"a": 0.385, "v": 23.57, "w": 9.05},
     "2": {"a": 0.865, "v": 23.35, "w": 20.30}}
键是 CSV 里的 step 序号（字符串）。

为什么单独一步：功率表没有数据接口，读数只能靠人看或事后从视频抽帧读，
所以"跑数据"和"抄表"必须解耦，CSV 才不会因为等读数而缺一段。
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

COL_A = "meter_current_a"
COL_V = "bus_voltage_v"
COL_W = "meter_power_w"


def main() -> int:
    ap = argparse.ArgumentParser(description="把功率表读数填进 CSV")
    ap.add_argument("--csv", required=True, help="power_sweep.py 生成的 CSV")
    ap.add_argument("--json", required=True, help='读数 JSON，例如 {"1":{"a":0.39,"v":23.6,"w":9.0}}')
    args = ap.parse_args()

    path = Path(args.csv)
    values = json.loads(Path(args.json).read_text(encoding="utf-8"))

    with path.open("r", encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
        fieldnames = list(rows[0].keys()) if rows else []

    filled = 0
    for row in rows:
        step = str(row.get("step", "")).strip()
        v = values.get(step)
        if not v:
            continue
        row[COL_A] = f"{float(v['a']):.2f}"
        row[COL_V] = f"{float(v['v']):.2f}"
        row[COL_W] = f"{float(v['w']):.1f}"
        filled += 1

    with path.open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        w.writerows(rows)

    print(f"已填入 {filled} 行 -> {path}")
    for row in rows:
        if row[COL_A]:
            print(f"  step {row['step']:>2} {row['setpoint']:>6} {row['unit']:<4} "
                  f"{row[COL_A]:>5} A  {row[COL_V]:>6} V  {row[COL_W]:>6} W  "
                  f"(遥测Σ电流 {row.get('tel_cmd_sum_a','')})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
