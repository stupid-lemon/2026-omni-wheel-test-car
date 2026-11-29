"""遥控链路实录：不接管控制权，只收遥测帧，边跑边存。

用法：
    python record_drive.py --port COM3 --seconds 60

* 全程不发任何命令，板子保持遥控模式，摇杆完全由人控制。
* 期间不要同时运行 host_logger，两者会抢串口。
* 帧率是固件的正常遥测 50 Hz（辨识模式下才是 500 Hz），看遥控响应够用。
"""
import argparse
import time

import protocol as P
import host_logger
from serial_link import SerialLink


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--note", default="drive")
    args = ap.parse_args()

    link = SerialLink(args.port, args.baud)
    print("开始录制 %.0f s（不发命令，板子保持遥控模式）" % args.seconds, flush=True)
    print("%5s  %-4s %s" % ("时间", "模式", "四轮实测 deg/s"), flush=True)

    t0 = time.monotonic()
    try:
        while True:
            el = time.monotonic() - t0
            if el >= args.seconds:
                break
            link.spin(0.25)
            last = link.last_frame()
            if last is not None:
                print("\r%5.1f  %-4d %8.1f %8.1f %8.1f %8.1f" % (
                    el, int(last[P.MODE_INDEX]), last[2], last[3], last[4], last[5]),
                    end="", flush=True)
    except KeyboardInterrupt:
        print("\n手动中断", flush=True)
    finally:
        frames = link.take()
        arr = P.frames_to_arrays(frames)
        link.close()
        if arr is None or len(arr["t"]) < 20:
            print("\n!! 没收到足够的帧")
            return 1
        base = host_logger.save_run(args.note, arr, [])
        dur, n, gap, dropped = P.gap_stats(arr["t"])
        print("\n已保存 %s.npz  (%.1f s, %d 帧, 最大间隔 %.1f ms, 丢约 %d)" % (base, dur, n, gap, dropped))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
