"""授業資料で「要検討」とされた値と BPM 範囲を，PC 上の再現で 1 つずつ変えて比較する．

使い方（work フォルダで）:
    ../../8週/.venv/bin/python analysis/param_sweep.py

基準: ラグ 14〜29，β=0.7，時定数 0.5 秒，窓 344 フレーム，推定間隔 2 秒．
注意: NumPy による再現で，実機の測定値ではない．
"""

import csv
from pathlib import Path

import numpy as np
from scipy.signal import lfilter

from beta_sweep import FRAME, REF, residual_flux

OUT = Path(__file__).parent / "param_sweep.csv"
BASE = dict(min_lag=14, max_lag=29, beta=0.7, tau=0.5, window=344, interval=2.0)


def estimate(residual, min_lag, max_lag, beta, window, interval):
    smooth, result, t = None, [], interval
    while t / FRAME < len(residual):
        end = int(t / FRAME) - 1
        buf = residual[max(0, end - window):end]
        t += interval
        if len(buf) < 80:
            continue
        lags = range(min_lag - 1, max_lag + 2)
        now = np.array([np.dot(buf[k:], buf[:-k]) / (len(buf) - k) for k in lags]) / np.mean(buf * buf)
        smooth = now if smooth is None else beta * smooth + (1 - beta) * now
        i = 1 + int(np.argmax(smooth[1:-1]))
        y1, y2, y3 = smooth[i - 1:i + 2]
        curve = y1 - 2 * y2 + y3
        delta = np.clip(0.5 * (y1 - y3) / curve, -0.5, 0.5) if curve < -1e-6 else 0.0
        result.append(60 / ((min_lag - 1 + i + delta) * FRAME))
    return np.array(result)


def with_tau(residual_05, tau):
    """residual_flux は時定数 0.5 秒なので，元の SF に戻してから指定値で引き直す．"""
    alpha = FRAME / (0.5 + FRAME)
    flux = lfilter([1, alpha - 1], [1 - alpha, alpha - 1], residual_05)
    alpha = FRAME / (tau + FRAME)
    return flux - lfilter([alpha], [1, alpha - 1], flux)


def main():
    signals = {name: residual_flux(name) for name in REF}
    cases = [("基準", {})]
    cases += [(f"範囲 lag {lo}-{hi} ({60 / (hi * FRAME):.0f}-{60 / (lo * FRAME):.0f} BPM)",
               dict(min_lag=lo, max_lag=hi))
              for lo, hi in ((19, 37), (16, 32), (15, 30), (15, 29), (13, 26))]
    cases += [(f"時定数 {v} s", dict(tau=v)) for v in (0.1, 0.2, 1.0, 2.0)]
    cases += [(f"窓 {v} フレーム", dict(window=v)) for v in (172, 688)]
    cases += [(f"推定間隔 {v} s", dict(interval=v)) for v in (1.0, 4.0)]

    rows = []
    for label, change in cases:
        p = {**BASE, **change}
        acc, mae = [], []
        for name, ref in REF.items():
            signal = with_tau(signals[name], p["tau"])
            bpm = estimate(signal, p["min_lag"], p["max_lag"], p["beta"], p["window"], p["interval"])
            acc.append(100 * np.mean(np.abs(bpm / ref - 1) <= 0.04))
            mae.append(np.mean(np.abs(bpm - ref)))
        rows.append((label, f"{np.mean(acc):.1f}", f"{np.mean(mae):.2f}", *(f"{a:.0f}" for a in acc)))
        print(",".join(rows[-1]))
    with OUT.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("condition", "accuracy_percent", "mae_bpm", *REF))
        writer.writerows(rows)


if __name__ == "__main__":
    main()
