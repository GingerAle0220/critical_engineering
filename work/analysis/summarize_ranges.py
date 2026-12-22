"""range_test の実機ログを，BPM 範囲ごとに集計する．

使い方（work フォルダで）:
    python3 analysis/summarize_ranges.py

baseline_bpm = 範囲だけ変更（整数ラグ・平滑化なし），bpm = 工夫込み．
正解は参照 BPM との差が ±4% 以内とする．同じ曲を複数回測った場合は最新を使う．
"""

import csv
import statistics
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent / "range_test" / "Processing"
OUT = Path(__file__).parent / "range_results.csv"
# 参照BPM（reference/summary.csv の bpm_robust）
REF = {"Pattern1": 120.0, "Pattern2": 120.0, "Pattern3": 120.0,
       "StratoS": 96.57, "northside-drive": 110.0, "techno-trance": 128.04}
FRAME = 512 / 22050


def latest_runs(folder):
    """曲名 -> (記録日時, 行)．2行未満の途中終了した記録は除く．"""
    runs = {}
    for path in sorted(folder.glob("logs/*_bpm.csv")):
        track, stamp = path.name[:-len("_bpm.csv")].rsplit("_", 1)
        with path.open(encoding="utf-8") as file:
            rows = list(csv.DictReader(file))
        if len(rows) >= 2:
            runs[track] = (stamp, rows)
    return runs


def main():
    result = []
    for folder in sorted(ROOT.glob("R*")):
        lo, hi = map(int, folder.name[1:].split("_"))
        label = f"lag {lo}-{hi} ({60 / (hi * FRAME):.0f}-{60 / (lo * FRAME):.0f} BPM)"
        runs = latest_runs(folder)
        print(f"{folder.name}  {label}: {len(runs)}/6 曲" +
              ("" if len(runs) == 6 else f"  未測定: {', '.join(sorted(set(REF) - set(runs)))}"))
        for column in ("baseline_bpm", "bpm"):
            scores = []
            for track, (stamp, rows) in sorted(runs.items()):
                # 範囲外のラグがあれば，違う .ino を書き込んだ記録
                if any(not (int(r["dominant_lag"]) == 0 or lo <= int(r["dominant_lag"]) <= hi) for r in rows):
                    print(f"  注意: {track} {stamp} は範囲外のラグを含むため除外（.ino を確認）")
                    continue
                values = [float(r[column]) for r in rows]
                ref = REF[track]
                acc = 100 * sum(abs(v / ref - 1) <= 0.04 for v in values) / len(values)
                mae = statistics.mean(abs(v - ref) for v in values)
                scores.append((acc, mae))
                result.append((folder.name, label, column, track, stamp, len(values), f"{acc:.1f}", f"{mae:.2f}"))
            if scores:
                acc, mae = (statistics.mean(s[i] for s in scores) for i in (0, 1))
                result.append((folder.name, label, column, "MEAN", "", len(scores), f"{acc:.1f}", f"{mae:.2f}"))
                print(f"  {column:13s} 正解率 {acc:5.1f}%  平均誤差 {mae:6.2f} BPM  ({len(scores)}曲)")
    with OUT.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("folder", "range", "column", "track", "stamp", "n", "accuracy_percent", "mae_bpm"))
        writer.writerows(result)
    print(OUT)


if __name__ == "__main__":
    main()
