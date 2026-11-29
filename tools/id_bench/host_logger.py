#!/usr/bin/env python3
"""é‡‡æ•°ï¼šè¿žæ¿å­è·‘ä¸€éå®žéªŒæµç¨‹ï¼Œå­˜ npz + æ®µæ ‡è®°ï¼Œå¯é€‰ç›´æŽ¥æ‹Ÿåˆã€‚

ç”¨æ³•ï¼š
    python host_logger.py --port COM5 --scenario smoke        # å…ˆå†’çƒŸ
    python host_logger.py --port COM5 --scenario all          # å…¨å¥—è¾¨è¯†
    python host_logger.py --sim --scenario all                # ä¸æŽ¥æ¿å­ï¼Œçº¯ä»¿çœŸ
"""

import argparse
import json
import os
import time

import numpy as np

import protocol as P
import scenarios

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS = os.path.join(HERE, "runs")


def open_link(args):
    if args.sim:
        from plant import SimLink, reference_plants

        return SimLink(reference_plants(), seed=args.seed)
    from serial_link import SerialLink

    return SerialLink(args.port, args.baud)


def wait_armed(link, timeout=2.0):
    """åå¤å‘ ARM ç›´åˆ°æ¿å­è¿›å…¥ ARM ç©ºé—²æ€ã€‚è¿”å›žå¤±è´¥åŽŸå› å­—ç¬¦ä¸²ï¼ŒæˆåŠŸè¿”å›ž Noneã€‚"""
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        f = link.last_frame()
        if f is not None and int(f[P.MODE_INDEX]) == P.MODE_IDLE:
            return None
        link.send(P.cmd_arm())
        link.spin(0.05)
    return "æ¿å­æ²¡æœ‰è¿›å…¥ ARM ç©ºé—²æ€"


def save_run(name, arr, segments):
    os.makedirs(RUNS, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    base = os.path.join(RUNS, "%s_%s" % (stamp, name))
    np.savez_compressed(
        base + ".npz", t=arr["t"], vel=arr["vel"], cmd=arr["cmd"], fb=arr["fb"], tgt=arr["tgt"], mode=arr["mode"]
    )
    with open(base + ".json", "w", encoding="utf-8") as f:
        json.dump({"scenario": name, "segments": segments}, f, indent=1, ensure_ascii=False)
    return base


def load_run(base):
    d = np.load(base + ".npz")
    arr = {k: d[k] for k in ("t", "vel", "cmd", "fb", "tgt", "mode") if k in d}
    if "tgt" not in arr:  # 15 通道时代的旧数据没有目标值
        arr["tgt"] = np.full_like(arr["vel"], np.nan)
    arr["mode"] = arr["mode"].astype(np.int32)
    with open(base + ".json", "r", encoding="utf-8") as f:
        meta = json.load(f)
    segs = meta["segments"]
    # æ—©æœŸç‰ˆæœ¬æŠŠæ®µæ ‡è®°å­˜æˆäº†æ¯«ç§’ï¼Œè¿™é‡Œç»Ÿä¸€æ‹‰å›žç§’
    for s in segs:
        if s["t0"] > 1e5:
            s["t0"] *= 1e-3
            s["t1"] *= 1e-3
    return arr, segs


def load_runs(bases):
    """æŠŠå¤šæ¬¡é‡‡æ ·çš„æ•°æ®æ‹¼èµ·æ¥ï¼ˆæ¿å­æ—¶é—´å•è°ƒï¼Œè·¨æ¬¡æ‹¼æŽ¥æœ‰æ•ˆï¼‰ã€‚"""
    arrs, segs = [], []
    for b in bases:
        a, s = load_run(b)
        arrs.append(a)
        segs += s
    arr = {k: np.concatenate([a[k] for a in arrs]) for k in arrs[0]}
    order = np.argsort(arr["t"])
    arr = {k: v[order] for k, v in arr.items()}
    return arr, sorted(segs, key=lambda s: s["t0"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None, help="ä¸²å£ï¼Œä¾‹å¦‚ COM5")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--scenario", default="smoke", choices=sorted(scenarios.SCENARIOS))
    ap.add_argument("--sim", action="store_true", help="ç”¨ä»¿çœŸæ¿å­ï¼Œä¸éœ€è¦ç¡¬ä»¶")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--no-fit", action="store_true")
    args = ap.parse_args()

    if not args.sim and not args.port:
        ap.error("è¦ä¹ˆç»™ --portï¼Œè¦ä¹ˆåŠ  --sim")

    link = open_link(args)
    print("é“¾è·¯å·²å»ºç«‹ï¼š%s" % ("ä»¿çœŸ" if args.sim else args.port))

    # å…ˆå¬ä¸€ä¼šå„¿ï¼Œç¡®è®¤çœŸçš„æœ‰å¸§
    link.spin(0.3)
    if link.last_frame() is None:
        print("!! 0.3 s å†…æ²¡æ”¶åˆ°ä»»ä½•æœ‰æ•ˆå¸§ã€‚æ£€æŸ¥ï¼šUSB çº¿æ’çš„æ˜¯æ¿å­ USB_DEVICE å£å—ï¼Ÿç«¯å£é€‰å¯¹äº†å—ï¼Ÿ")
        return 2

    link.send(P.cmd_dis())
    link.spin(0.1)
    reason = wait_armed(link)
    if reason:
        print("!! %sï¼šå››è·¯ç”µè°ƒå¯èƒ½æ²¡å…¨ä¸Šçº¿ï¼ˆçœ‹çŠ¶æ€ç¯æ˜¯å¦ 250 ms å½©è‰²é—ª = ç­‰ç”µè°ƒï¼‰" % reason)
        link.send(P.cmd_dis())
        return 3
    print("ARM æˆåŠŸï¼Œå¼€å§‹è·‘ %s" % args.scenario)

    rec = scenarios.Recorder()
    try:
        scenarios.SCENARIOS[args.scenario](link, rec)
    finally:
        link.send(P.cmd_dis())
        link.spin(0.3)

    frames = link.take()
    arr = P.frames_to_arrays(frames)
    if arr is None or len(arr["t"]) < 50:
        print("!! æ•°æ®å¤ªå°‘ï¼ˆ%d å¸§ï¼‰" % (0 if arr is None else len(arr["t"])))
        return 4

    base = save_run(args.scenario, arr, rec.segments)
    dur, n, gap, dropped = P.gap_stats(arr["t"])
    print("å·²ä¿å­˜ %s.npz  (%.1f s, %d å¸§, æœ€å¤§é—´éš” %.1f ms, ä¸¢çº¦ %d å¸§)" % (base, dur, n, gap, dropped))

    if not args.no_fit and args.scenario != "smoke":
        import id_fit

        id_fit.identify(rec.segments, arr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
