#!/usr/bin/env python3
"""把多次采样合并起来做一次完整辨识。

板子时间是单片机开机以来的单调时间，几次采样之间只差一段数据空洞，
所以可以直接按时间拼起来当一次实验用——这样 t1/t2/t4 分开跑也能一起拟合。

用法：
    python analyze.py                    # 合并 runs/ 下全部 npz
    python analyze.py runs/a_t1 runs/b_t2 # 只合并指定的几份
"""

import glob
import os

import host_logger
import id_fit

HERE = os.path.dirname(os.path.abspath(__file__))


def discover():
    bases = sorted(glob.glob(os.path.join(HERE, "runs", "*.npz")))
    if not bases:
        raise SystemExit("runs/ 下没有 npz，先跑 host_logger.py 采数")
    return [b[: -len(".npz")] for b in bases]


def main():
    import sys

    bases = sys.argv[1:] or discover()
    arr, segments = host_logger.load_runs(bases)
    print("合并 %d 份：%s" % (len(bases), ", ".join(os.path.basename(b) for b in bases)))
    names = {}
    for s in segments:
        names[s["name"].split("_")[0]] = names.get(s["name"].split("_")[0], 0) + 1
    print("段统计：%s" % ", ".join("%s×%d" % (k, v) for k, v in sorted(names.items())))
    id_fit.identify(segments, arr)


if __name__ == "__main__":
    main()
