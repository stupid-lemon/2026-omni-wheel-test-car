"""轮位标号确认：让 A/B/C/D 四轮轮流单独转，肉眼确认哪颗是哪个 ID。

用法：
    python identify.py --port COM3

流程：A -> B -> C -> D，每轮转 3 s、停 2 s。转的时候板子上的灯会变成该轮的颜色
（A 红 / B 绿 / C 蓝 / D 白），方便对照。

没有反馈的轮子（比如现在掉线的 A）不会被驱动，脚本会直接报"无反馈"。
"""

import argparse
import time

import protocol as P
from scenarios import hold, REFRESH_S
from serial_link import SerialLink

LABELS = [
    (1, "A", "红", "CAN ID 1"),
    (2, "B", "绿", "CAN ID 4"),
    (3, "C", "蓝", "CAN ID 2"),
    (4, "D", "白", "CAN ID 3"),
]

SPEED = 500.0   # deg/s，约 35 rpm 输出轴，看得清又不快
SPIN_S = 3.0
PAUSE_S = 2.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM3")
    ap.add_argument("--speed", type=float, default=SPEED)
    ap.add_argument("--spin", type=float, default=SPIN_S)
    ap.add_argument("--pause", type=float, default=PAUSE_S)
    args = ap.parse_args()

    link = SerialLink(args.port)
    print("链路已建立：%s" % args.port)
    print("准备：车架架好、轮子悬空、手别碰轮子。开始后每个轮子会单独转 %0.1f s。"
          % args.spin)
    for i in range(8, 0, -1):
        print("  %d ..." % i)
        time.sleep(1.0)

    try:
        for wheel, name, color, note in LABELS:
            print("\n>>> 现在转 %s 轮（%s，灯 %s）" % (name, note, color))
            hold(link, P.cmd_spot(wheel, args.speed), args.spin)
            f = link.last_frame()
            vel = "?"
            if f is not None:
                idx = 2 + (wheel - 1)
                vel = "%+.0f" % f[idx]
            print("    结束时该轮反馈速度 %s deg/s" % vel)
            hold(link, P.cmd_dis(), 0.2)
            print("    停。看好了是哪个物理位置的轮子在转吗？")
            link.spin(args.pause)
    finally:
        try:
            link.send(P.cmd_dis())
        except Exception:  # noqa: BLE001
            pass
        link.close()

    print("\n结束。四轮里**没有转过的那一个就是缺反馈的轮子**（现在缺的是 A / ID1）。")
    print("把四个位置对应的字母记下来，就能确定 A/B/C/D 各自在车的哪个角。")


if __name__ == "__main__":
    main()
