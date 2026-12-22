"""librosa で参照（正解の代わり）となる拍時刻と BPM を CSV に出力する．

使い方（work フォルダで）:
    ../../8週/.venv/bin/python analysis/reference_beats.py
    ../../8週/.venv/bin/python analysis/reference_beats.py 曲1.wav 曲2.wav

注意: librosa の出力も推定値であり，絶対の正解ではない．
"""

import argparse
import csv
from pathlib import Path

import librosa
import numpy as np

SOUND_DIR = Path.home() / "Documents/Processing/CE_Files/Sounds"
HOP = 128  # 44.1 kHz で約 2.9 ms の時間分解能


def write_csv(path, header, rows):
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(header)
        writer.writerows(rows)


def robust_bpm(intervals):
    """中央値から±10%以内の拍間隔だけを平均する．(BPM, 除外した割合[%]) を返す．

    拍の追跡が一部で崩れても（曲の終端など），その区間に引きずられない．
    """
    median = np.median(intervals)
    good = intervals[np.abs(intervals - median) <= 0.1 * median]
    return 60.0 / np.mean(good), 100.0 * (1 - len(good) / len(intervals))


def analyze(wav, out):
    audio, sr = librosa.load(wav, sr=None, mono=True)
    tempo, times = librosa.beat.beat_track(y=audio, sr=sr, hop_length=HOP, units="time")
    if len(times) < 4:
        raise ValueError(f"{wav.name}: 拍を推定できませんでした．")

    intervals = np.diff(times)
    rows = [(1, f"{times[0]:.4f}", "", "")]
    rows += [(i, f"{t:.4f}", f"{d:.4f}", f"{60 / d:.2f}")
             for i, (t, d) in enumerate(zip(times[1:], intervals), 2)]
    write_csv(out / f"{wav.stem}_beats.csv", ("beat", "time_s", "interval_s", "bpm_instant"), rows)

    bpm_robust, excluded = robust_bpm(intervals)
    return (wav.stem,
            f"{len(audio) / sr:.1f}",
            len(times),
            f"{np.asarray(tempo).item():.2f}",
            f"{bpm_robust:.2f}",
            f"{60 / np.median(intervals):.2f}",
            f"{excluded:.1f}")


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("wav", type=Path, nargs="*", help="省略すると授業の音源すべて")
    parser.add_argument("--out", type=Path, default=Path(__file__).parent / "reference")
    args = parser.parse_args()

    wavs = args.wav or sorted(SOUND_DIR.glob("*.wav"))
    if not wavs:
        raise SystemExit(f"WAV が見つかりません: {SOUND_DIR}")
    args.out.mkdir(parents=True, exist_ok=True)

    header = ("track", "duration_s", "beats", "bpm_librosa_tempo",
              "bpm_robust", "bpm_median_interval", "excluded_percent")
    summary = [analyze(wav, args.out) for wav in wavs]
    write_csv(args.out / "summary.csv", header, summary)

    print(",".join(header))
    for row in summary:
        print(",".join(map(str, row)))
    print(args.out.resolve())


if __name__ == "__main__":
    main()
