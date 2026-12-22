"""CE25G1113.ino と同じ手順を PC 上で再現し，平滑化係数 β と BPM 範囲を比較する．

使い方（work フォルダで）:
    ../../8週/.venv/bin/python analysis/beta_sweep.py

注意: FFT などは NumPy による再現で，実機の測定値ではない．
"""

import csv
import wave
from pathlib import Path

import numpy as np
from scipy.signal import lfilter

SOUND_DIR = Path.home() / "Documents/Processing/CE_Files/Sounds"
OUT = Path(__file__).parent / "beta_sweep.csv"
# 参照BPM（reference/summary.csv の bpm_robust）
REF = {"Pattern1": 120.0, "Pattern2": 120.0, "Pattern3": 120.0,
       "StratoS": 96.57, "northside-drive": 110.0, "techno-trance": 128.04}
RANGES = {"60-200": (13, 43), "90-180": (14, 29)}  # (MIN_LAG, MAX_LAG)
FRAME = 512 / 22050


def residual_flux(name):
    """Processing の前処理と Arduino の SF（平均値除去後）を再現する．"""
    with wave.open(str(SOUND_DIR / f"{name}.wav")) as w:
        raw = np.frombuffer(w.readframes(w.getnframes()), "<i2")
    mono = raw.reshape(-1, 2).mean(1) / 32768
    a = (1 / 44100) / (1 / (2 * np.pi * 8820) + 1 / 44100)
    low = lfilter([a], [1, a - 1], mono)[1::2]
    q = np.clip(np.floor((np.clip(low, -1, 1) + 1) * 7.5 + 0.5) - 8, -8, 7)
    frames = q[: len(q) // 512 * 512].reshape(-1, 512)
    frames = frames - frames.mean(1, keepdims=True)
    mag = np.abs(np.fft.rfft(frames * np.hanning(512)))[:, :256]
    flux = np.maximum(np.diff(mag[:, 1:], axis=0), 0).sum(1)
    alpha = FRAME / (0.5 + FRAME)
    return flux - lfilter([alpha], [1, alpha - 1], flux)


def estimate(flux, min_lag, max_lag, beta):
    """約2秒ごとの推定BPMを返す（正規化 → 平滑化 → 最大ラグ → 放物線補間）．"""
    smooth, result, t = None, [], 2.0
    while t / FRAME < len(flux):
        end = int(t / FRAME) - 1
        buf = flux[max(0, end - 344):end]
        t += 2
        if len(buf) < 80:
            continue
        power = np.mean(buf * buf)
        lags = range(min_lag - 1, max_lag + 2)
        now = np.array([np.dot(buf[k:], buf[:-k]) / (len(buf) - k) for k in lags]) / power
        smooth = now if smooth is None else beta * smooth + (1 - beta) * now
        i = 1 + int(np.argmax(smooth[1:-1]))
        y1, y2, y3 = smooth[i - 1:i + 2]
        curve = y1 - 2 * y2 + y3
        delta = np.clip(0.5 * (y1 - y3) / curve, -0.5, 0.5) if curve < -1e-6 else 0.0
        result.append(60 / ((min_lag - 1 + i + delta) * FRAME))
    return np.array(result)


def main():
    flux = {name: residual_flux(name) for name in REF}
    rows = []
    for label, (lo, hi) in RANGES.items():
        for step in range(9):
            beta = step / 10
            per_track = []
            for name, ref in REF.items():
                bpm = estimate(flux[name], lo, hi, beta)
                per_track.append((name, 100 * np.mean(np.abs(bpm / ref - 1) <= 0.04),
                                  np.mean(np.abs(bpm - ref)), np.std(bpm)))
            for name, acc, mae, std in per_track:
                rows.append((label, beta, name, f"{acc:.1f}", f"{mae:.2f}", f"{std:.2f}"))
            mean = np.mean([p[1:] for p in per_track], axis=0)
            rows.append((label, beta, "MEAN", f"{mean[0]:.1f}", f"{mean[1]:.2f}", f"{mean[2]:.2f}"))
            print(f"{label}  beta={beta:.1f}  acc={mean[0]:5.1f}%  MAE={mean[1]:6.2f}  std={mean[2]:6.2f}  "
                  + " ".join(f"{p[1]:3.0f}" for p in per_track))
    with OUT.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("range", "beta", "track", "accuracy_percent", "mae_bpm", "std_bpm"))
        writer.writerows(rows)
    print(OUT.resolve())


if __name__ == "__main__":
    main()
