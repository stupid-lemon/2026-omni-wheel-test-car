"""从录像里抽帧（读功率表用）。

    python video_frames.py --video D:\\path\\a.mp4 --every 0.5 --out runs\\snap
    python video_frames.py --video a.mp4 --at 3.2,9.5,15.0 --out runs\\snap --montage

--every  按固定间隔抽（先粗看全片节奏）
--at     指定秒数抽（已经知道平台位置时用）
--montage 额外拼一张网格总览图，一眼看完所有帧
"""

import argparse
import os
import sys

import cv2
import numpy as np


def grab(cap, seconds):
    cap.set(cv2.CAP_PROP_POS_MSEC, seconds * 1000.0)
    ok, frame = cap.read()
    return frame if ok else None


def montage(images, cols=4, scale=0.5):
    if not images:
        return None
    h, w = images[0].shape[:2]
    h2, w2 = int(h * scale), int(w * scale)
    rows = (len(images) + cols - 1) // cols
    canvas = np.zeros((rows * h2, cols * w2, 3), np.uint8)
    for i, img in enumerate(images):
        small = cv2.resize(img, (w2, h2))
        r, c = divmod(i, cols)
        canvas[r * h2:(r + 1) * h2, c * w2:(c + 1) * w2] = small
    return canvas


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", required=True)
    ap.add_argument("--every", type=float, default=0.0)
    ap.add_argument("--at", default="")
    ap.add_argument("--out", default="snap")
    ap.add_argument("--montage", action="store_true")
    ap.add_argument("--width", type=int, default=0, help="缩放宽度，0=原尺寸")
    args = ap.parse_args(argv)

    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        print("打不开视频")
        return 1
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
    duration = total / fps if fps else 0.0
    print(f"视频 {os.path.basename(args.video)}：{total} 帧, {fps:.2f} fps, {duration:.1f} s")

    if args.at:
        times = [float(x) for x in args.at.replace("，", ",").split(",") if x.strip()]
    else:
        every = args.every or 0.5
        times = [i * every for i in range(int(duration / every) + 1)]

    os.makedirs(args.out, exist_ok=True)
    saved, frames = [], []
    for t in times:
        frame = grab(cap, t)
        if frame is None:
            continue
        if args.width and frame.shape[1] != args.width:
            k = args.width / frame.shape[1]
            frame = cv2.resize(frame, (args.width, int(frame.shape[0] * k)))
        path = os.path.join(args.out, f"t{t:07.1f}.png")
        cv2.imwrite(path, frame)
        saved.append(path)
        frames.append(frame)
    cap.release()

    print(f"抽出 {len(saved)} 帧 -> {args.out}")
    if args.montage and frames:
        grid = montage(frames)
        mpath = os.path.join(args.out, "montage.png")
        cv2.imwrite(mpath, grid)
        print(f"总览图 -> {mpath}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
