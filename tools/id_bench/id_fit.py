"""从采集到的数据里还原轮系阻力模型。

模型（电流域，单位 A / deg/s / s）：
    I_ff = i_c·sign(ω) + β·ω + J_I·ω̇

三个数各自从哪来：
  i_c, β  <- T1 恒速扫描的稳态点：i_cmd = i_c + β|ω|（分正负方向各拟合一条线）
  J_I     <- T2 自由滑行的指数衰减率 λ = β/J_I，配合 T1 的 β 得 J_I = β/λ
             （T3 开环电流阶跃作为独立交叉验证，两者不一致就说明有模型外的东西）

刻意不做逐点微分：ω 的量化台阶是 0.4286 deg/s，2 ms 一点，差分出来的噪声
（~200 deg/s²）会盖过真实加速度。所有拟合都用整段解析解。
"""

import math

import numpy as np

SIGN_NAMES = ("A", "B", "C", "D")
DEFAULT_POINTS_PER_REV = 2.0  # 每个稳态点至少转 2 圈，齿槽/偏心才能被平均掉


# ------------------------- 从段列表里切数据 -------------------------


def segments_by_name(segments, prefix):
    return [s for s in segments if s["name"].startswith(prefix)]


def slice_segment(arr, seg, tail=0.6, head_skip=0.0):
    """取一个段的子窗口。tail=0.6 表示"只取后 60%"，避开上升段。"""
    t = arr["t"]
    t0 = seg["t0"] + (seg["t1"] - seg["t0"]) * head_skip
    t1 = seg["t0"] + (seg["t1"] - seg["t0"]) * tail if tail < 1.0 else seg["t1"]
    if tail >= 1.0:
        t1 = seg["t1"]
    m = (t >= t0) & (t <= t1)
    if m.sum() < 10:
        return None
    return {
        "t": t[m] - t[m][0],
        "vel": arr["vel"][m],
        "cmd": arr["cmd"][m],
        "fb": arr["fb"][m],
    }


# ------------------------------ T1 ------------------------------


def fit_steady_scan(segments, arr, min_points=4):
    """T1：每个稳态点取后 60% 的平均，拟合 i = i_c + β|ω|。

    返回 {wheel: {"pos": {...}, "neg": {...}}}，每边含 ic / beta / r2 / points。
    """
    per_wheel = {i: {"pos": [], "neg": []} for i in range(4)}
    for seg in segments_by_name(segments, "t1"):
        sub = slice_segment(arr, seg, tail=0.85, head_skip=0.35)
        if sub is None:
            continue
        for w in range(4):
            v = float(np.mean(sub["vel"][:, w]))
            i = float(np.mean(sub["cmd"][:, w]))
            target = seg["target"][w]
            if abs(target) < 1.0:
                continue
            err = (target - v) / abs(target)
            key = "pos" if target > 0 else "neg"
            per_wheel[w][key].append(
                {"w": abs(v), "i": i * (1.0 if target > 0 else -1.0), "target": target, "err": err, "saturated": abs(err) > 0.05}
            )

    out = {}
    for w in range(4):
        res = {}
        for key in ("pos", "neg"):
            pts = per_wheel[w][key]
            good = [p for p in pts if not p["saturated"]]
            if len(good) < min_points:
                res[key] = None
                continue
            x = np.array([p["w"] for p in good])
            y = np.array([p["i"] for p in good])
            beta, ic = np.polyfit(x, y, 1)
            pred = beta * x + ic
            ss_res = float(np.sum((y - pred) ** 2))
            ss_tot = float(np.sum((y - y.mean()) ** 2)) or 1e-12
            res[key] = {
                "ic": float(ic),
                "beta": float(beta),
                "r2": 1.0 - ss_res / ss_tot,
                "n": len(good),
                "dropped": len(pts) - len(good),
                "points": pts,
            }
        out[w] = res
    return out


# ------------------------------ T2 ------------------------------


def _exp_fit_lambda(t, w, lam):
    """固定 λ，对 ω = A·e^{-λt} + B 做线性最小二乘。"""
    e = np.exp(-lam * t)
    # 正规方程：min ||[e, 1]·[A,B] - w||
    s11 = float(np.dot(e, e))
    s12 = float(np.sum(e))
    s22 = float(len(t))
    r1 = float(np.dot(e, w))
    r2 = float(np.sum(w))
    det = s11 * s22 - s12 * s12
    if abs(det) < 1e-12:
        return None
    A = (r1 * s22 - r2 * s12) / det
    B = (s11 * r2 - s12 * r1) / det
    pred = A * e + B
    sse = float(np.sum((w - pred) ** 2))
    return sse, A, B


def fit_coast(seg, arr, wheel, lam_range=(0.05, 30.0), n_grid=600):
    """T2：ω(t) = A·e^{-λt} + B，λ = β/J_I，B = -i_c·sign(ω0)/β。"""
    sub = slice_segment(arr, seg, tail=1.0, head_skip=0.05)
    if sub is None:
        return None
    t = sub["t"]
    w = sub["vel"][:, wheel]
    if abs(w[0]) < 50.0:
        return None
    # 只取到转速掉到起始值 10% 为止，太慢的地方量化噪声占比大
    keep = np.abs(w) > max(30.0, 0.1 * abs(w[0]))
    if keep.sum() < 20:
        keep = np.ones_like(w, dtype=bool)
    t = t[keep]
    w = w[keep]
    t = t - t[0]

    lams = np.exp(np.linspace(math.log(lam_range[0]), math.log(lam_range[1]), n_grid))
    best = None
    for lam in lams:
        r = _exp_fit_lambda(t, w, lam)
        if r is None:
            continue
        if best is None or r[0] < best[0]:
            best = (r[0], lam, r[1], r[2])
    if best is None:
        return None
    # 黄金分割细化 λ
    lo, hi = best[1] / 1.15, best[1] * 1.15
    for _ in range(80):
        m1 = lo + (hi - lo) * 0.382
        m2 = lo + (hi - lo) * 0.618
        r1 = _exp_fit_lambda(t, w, m1)
        r2 = _exp_fit_lambda(t, w, m2)
        if r1 is None or r2 is None:
            break
        if r1[0] < r2[0]:
            hi = m2
        else:
            lo = m1
    lam = 0.5 * (lo + hi)
    sse, A, B = _exp_fit_lambda(t, w, lam)
    w0 = A + B
    sign = 1.0 if w0 > 0 else -1.0
    return {
        "lambda": float(lam),
        "A": float(A),
        "B": float(B),
        "w0": float(w0),
        "sign": sign,
        "rmse": float(math.sqrt(sse / len(t))),
        "n": int(keep.sum()),
    }


# ------------------------------ T3 ------------------------------


def _step_model(t, J, w0, I, ic, beta, sign):
    lam = beta / J
    w_ss = (I - ic * sign) / beta
    return w_ss + (w0 - w_ss) * np.exp(-lam * t)


def fit_inertia_step(seg, arr, wheel, ic, beta, head_skip_s=0.020, tail_s=0.120):
    """T3：已知 i_c、β，从开环电流阶跃的解析解里反解 J_I。"""
    t0 = max(seg["t0"] + head_skip_s, seg["t0"])
    t1 = min(seg["t0"] + tail_s, seg["t1"])
    if t1 - t0 < 0.030:
        return None
    m = (arr["t"] >= t0) & (arr["t"] <= t1)
    if m.sum() < 15:
        return None
    t = arr["t"][m] - t0
    w = arr["vel"][m, wheel]
    I = float(np.mean(arr["cmd"][m, wheel]))
    if abs(I) < 1e-3:
        return None
    sign = 1.0 if I > 0 else -1.0
    w0 = float(w[0])

    def sse(J):
        pred = _step_model(t, J, w0, I, ic, beta, sign)
        return float(np.sum((w - pred) ** 2))

    lo, hi = 2.0e-5, 3.0e-2
    for _ in range(120):
        m1 = lo + (hi - lo) * 0.382
        m2 = lo + (hi - lo) * 0.618
        if sse(m1) < sse(m2):
            hi = m2
        else:
            lo = m1
    J = 0.5 * (lo + hi)
    pred = _step_model(t, J, w0, I, ic, beta, sign)
    return {
        "J": float(J),
        "I": I,
        "w0": w0,
        "rmse": float(np.sqrt(np.mean((w - pred) ** 2))),
        "n": int(m.sum()),
    }


def intercept_method(seg, arr, wheel, ic, beta):
    """同事的上坡截距法：回归 ω̇ = a - (β/J)ω，a = (I-i_c)/J。作为交叉验证。"""
    sub = slice_segment(arr, seg, tail=1.0, head_skip=0.0)
    if sub is None:
        return None
    t = sub["t"]
    w = sub["vel"][:, wheel]
    # 20 点滑动平均压量化噪声，再中心差分
    if len(w) < 40:
        return None
    k = 10
    ws = np.convolve(w, np.ones(k) / k, mode="valid")
    ts = t[k // 2 : k // 2 + len(ws)]
    dt = np.gradient(ts)
    dw = np.gradient(ws) / dt
    mask = (ts > 0.020) & (ts < 0.100)
    if mask.sum() < 10:
        return None
    x = ws[mask]
    y = dw[mask]
    slope, intercept = np.polyfit(x, y, 1)
    if abs(intercept) < 1e-6:
        return None
    J = (float(np.mean(arr["cmd"][:, wheel])) - ic) / intercept
    return {"J": float(J), "slope": float(slope), "intercept": float(intercept), "beta_over_J": float(-slope)}


def fit_ramp_regression(segments, arr, wheel, min_accel=1500.0, smooth=15, skip_s=0.02):
    """T1 加速段三元回归 cmd = i_c + β·ω + J·ω̇。

    不需要跑到高速、也不需要 T3 的开环阶跃，等于用"生产 PID 自己的上升段"
    反推 J，和滑行法的结果互为交叉验证。用 T1 有谐波成分的低速段会引入偏差，
    所以只取 |ω̇| 大的样本。
    """
    X, Y = [], []
    for seg in segments:
        if seg.get("mode") != "wheel":
            continue
        m = (arr["t"] >= seg["t0"]) & (arr["t"] <= seg["t1"])
        if m.sum() < 3 * smooth:
            continue
        tt = arr["t"][m] - arr["t"][m][0]
        w = arr["vel"][m, wheel]
        c = arr["cmd"][m, wheel]
        k = smooth
        ws = np.convolve(w, np.ones(k) / k, mode="valid")
        cs = np.convolve(c, np.ones(k) / k, mode="valid")
        ts = tt[k // 2 : k // 2 + len(ws)]
        wd = np.gradient(ws, ts)
        sel = (ts > skip_s) & (np.abs(wd) > min_accel)
        if sel.sum() < 10:
            continue
        X.append(np.column_stack([np.ones(int(sel.sum())), ws[sel], wd[sel]]))
        Y.append(cs[sel])
    if not X:
        return None
    A = np.vstack(X)
    y = np.concatenate(Y)
    p, *_ = np.linalg.lstsq(A, y, rcond=None)
    pred = A @ p
    ss = float(np.sum((y - y.mean()) ** 2))
    r2 = 1.0 - float(np.sum((y - pred) ** 2)) / ss if ss > 0 else float("nan")
    return {"ic": float(p[0]), "beta": float(p[1]), "J": float(p[2]), "r2": r2, "n": int(len(y))}


def fit_breakaway(segments, arr, wheel, thresh=5.0):
    """T4：轮子第一次转起来时的电流。齿槽使每次不同，报全部样本 + 中位数。"""
    vals = []
    for seg in segments_by_name(segments, "t4"):
        m = (arr["t"] >= seg["t0"]) & (arr["t"] <= seg["t1"])
        if m.sum() < 20:
            continue
        v = np.abs(arr["vel"][m, wheel])
        c = arr["cmd"][m, wheel]
        idx = np.nonzero(v > thresh)[0]
        if len(idx) == 0:
            continue
        vals.append(abs(float(c[idx[0]])))
    if not vals:
        return None
    a = np.array(vals)
    return {
        "samples": vals,
        "median": float(np.median(a)),
        "p25": float(np.percentile(a, 25)),
        "p75": float(np.percentile(a, 75)),
        "n": int(len(a)),
    }


# ------------------------------ 汇总 ------------------------------


def identify(segments, arr, verbose=True):
    """跑完整条链，返回 {wheel: {ic, beta, J, ...}}。"""
    steady = fit_steady_scan(segments, arr)
    result = {}
    for w in range(4):
        pos = steady[w]["pos"]
        neg = steady[w]["neg"]
        # 两个方向取平均；只有一个方向可用就用那个
        cands = [x for x in (pos, neg) if x]
        ramp = fit_ramp_regression(segments, arr, w)
        if not cands:
            # 只有滑行/阶跃数据时，退而用加速段回归的 i_c、β
            if ramp is None:
                result[w] = None
                continue
            ic, beta = ramp["ic"], ramp["beta"]
        else:
            ic = float(np.mean([c["ic"] for c in cands]))
            beta = float(np.mean([c["beta"] for c in cands]))
        entry = {
            "wheel": SIGN_NAMES[w],
            "ic": ic,
            "beta": beta,
            "pos": pos,
            "neg": neg,
            "ramp": ramp,
            "ibreak": fit_breakaway(segments, arr, w),
            "J_coast": [],
            "J_step": [],
        }
        for seg in segments_by_name(segments, "t2"):
            c = fit_coast(seg, arr, w)
            if c and c["n"] > 30:
                c["J"] = beta / c["lambda"] if c["lambda"] > 1e-6 else float("nan")
                c["ic_from_coast"] = abs(c["B"]) * beta
                entry["J_coast"].append(c)
        for seg in segments_by_name(segments, "t3"):
            s = fit_inertia_step(seg, arr, w, ic, beta)
            if s:
                entry["J_step"].append(s)
        # 优先级：开环电流阶跃 > 滑行 > 加速段回归。
        # 阶跃是真正开环的，且只依赖 (I-i_c)·t/Δω，对 β 不敏感，最可信；
        # 滑行的 λ=β/J 很稳但要把 β 乘进去，β 一偏 J 就跟着偏；
        # 加速段回归用的是闭环数据，混着 PID 的动态，只当参考。
        js2 = [s["J"] for s in entry["J_step"] if np.isfinite(s["J"])]
        js = [c["J"] for c in entry["J_coast"] if np.isfinite(c["J"])]
        if js2:
            entry["J"] = float(np.median(js2))
            entry["J_source"] = "step"
        elif js:
            entry["J"] = float(np.median(js))
            entry["J_source"] = "coast"
        elif ramp is not None and np.isfinite(ramp["J"]):
            entry["J"] = ramp["J"]
            entry["J_source"] = "ramp"
        else:
            entry["J"] = float("nan")
            entry["J_source"] = "none"
        result[w] = entry
    if verbose:
        print_report(result, arr)
    return result


def print_report(result, arr):
    print("\n=== 辨识结果（电流域） ===")
    print("%-4s %8s %10s %10s %10s %8s" % ("轮", "i_c[A]", "β[A/(deg/s)]", "J_I", "来源", "拟合R²"))
    for w in range(4):
        e = result.get(w)
        if not e:
            print("%-4s  数据不足" % SIGN_NAMES[w])
            continue
        r2 = []
        for p in (e["pos"], e["neg"]):
            if p:
                r2.append(p["r2"])
        if not r2 and e.get("ramp"):
            r2.append(e["ramp"]["r2"])
        print(
            "%-4s %8.3f %12.3e %10.3e %10s %8.3f"
            % (SIGN_NAMES[w], e["ic"], e["beta"], e["J"], e.get("J_source", "-"), min(r2) if r2 else float("nan"))
        )
    print("\n--- 交叉验证 ---")
    print("%-4s %10s %10s %8s | %10s" % ("轮", "J_ramp", "J_coast", "一致度", "i_break[A]"))
    for w in range(4):
        e = result.get(w)
        if not e:
            continue
        jr = e.get("ramp")["J"] if e.get("ramp") else float("nan")
        jc = [c["J"] for c in e["J_coast"] if np.isfinite(c["J"])]
        jcm = float(np.median(jc)) if jc else float("nan")
        agree = (
            100.0 * (jr - jcm) / jcm if np.isfinite(jr) and np.isfinite(jcm) and abs(jcm) > 1e-12 else float("nan")
        )
        ib = e.get("ibreak")
        ibs = ("%.2f (p25 %.2f / p75 %.2f)" % (ib["median"], ib["p25"], ib["p75"])) if ib else "-"
        print("%-4s %10.3e %10.3e %7.1f%% | %s" % (SIGN_NAMES[w], jr, jcm, agree, ibs))
    for w in range(4):
        e = result.get(w)
        if not e:
            continue
        for c in e["J_coast"]:
            print("  %s 滑行 w0=%7.1f λ=%6.3f 1/s -> J=%9.3e  积分判 i_c=%.3f  rmse=%.2f deg/s"
                  % (e["wheel"], c["w0"], c["lambda"], c["J"], c["ic_from_coast"], c["rmse"]))
        for s in e["J_step"]:
            print("  %s 阶跃 I=%5.2f A -> J=%9.3e  rmse=%.1f deg/s" % (e["wheel"], s["I"], s["J"], s["rmse"]))
    if arr is not None:
        from protocol import gap_stats

        dur, n, gap, dropped = gap_stats(arr["t"])
        print("\n数据：%.1f s，%d 点，最大间隔 %.1f ms，估计丢 %d 帧" % (dur, n, gap, dropped))
