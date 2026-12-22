"""beta_test の実機ログを β ごとに集計する．

使い方（work フォルダで）:
    python3 analysis/summarize_beta.py

通常の6音源: 正解率（参照 BPM の ±4% 以内）と平均誤差．
テンポ変化の2音源: 切り替えから，新しいテンポの ±4% に入って以後ずっと留まるまでの時間．
同じ曲を複数回測った場合は最新を使う．
"""

import csv
import statistics
from pathlib import Path

LOGS = Path(__file__).resolve().parent.parent / "beta_test" / "Processing" / "BetaTest" / "logs"
OUT = Path(__file__).parent / "beta_results.csv"
# 参照BPM（reference/summary.csv の bpm_robust）
REF = {"Pattern1": 120.0, "Pattern2": 120.0, "Pattern3": 120.0,
       "StratoS": 96.57, "northside-drive": 110.0, "techno-trance": 128.04}
# 名前: (切り替え時刻[s], 前のBPM, 後のBPM)
CHANGE = {"change_up": (32.11, 96.57, 128.04), "change_down": (30.04, 128.04, 96.57)}
BETAS = [f"b0.{i}" for i in range(9)]


def follow_delay(rows, column, switch, new_bpm):
    """追従にかかった秒数．最後まで追従できなければ None．"""
    delay = None
    for row in rows:
        time = float(row["time_s"])
        if time <= switch:
            continue
        if abs(float(row[column]) / new_bpm - 1) > 0.04:
            delay = None
        elif delay is None:
            delay = time - switch
    return delay


def main():
    runs = {}
    for path in sorted(LOGS.glob("*_beta.csv")):
        track, _ = path.name[: -len("_beta.csv")].rsplit("_", 1)
        with path.open(encoding="utf-8") as file:
            rows = list(csv.DictReader(file))
        if len(rows) >= 2:
            runs[track] = rows
    missing = sorted(set(REF) | set(CHANGE) - set(runs))
    missing = [name for name in missing if name not in runs]
    print(f"記録: {len(runs)}/8" + (f"  未測定: {', '.join(missing)}" if missing else ""))

    result = []
    for column in BETAS:
        scores = []
        for track, ref in REF.items():
            if track not in runs:
                continue
            values = [float(r[column]) for r in runs[track]]
            acc = 100 * sum(abs(v / ref - 1) <= 0.04 for v in values) / len(values)
            mae = statistics.mean(abs(v - ref) for v in values)
            scores.append((acc, mae))
            result.append((column[1:], track, f"{acc:.1f}", f"{mae:.2f}", ""))
        delays = []
        for track, (switch, _, new_bpm) in CHANGE.items():
            if track in runs:
                delay = follow_delay(runs[track], column, switch, new_bpm)
                text = "追従せず" if delay is None else f"{delay:.1f}"
                delays.append(f"{track}={text}")
                result.append((column[1:], track, "", "", text))
        line = f"β={column[1:]}"
        if scores:
            acc, mae = (statistics.mean(s[i] for s in scores) for i in (0, 1))
            line += f"  正解率 {acc:5.1f}%  平均誤差 {mae:5.2f} ({len(scores)}曲)"
            result.append((column[1:], "MEAN", f"{acc:.1f}", f"{mae:.2f}", ""))
        print(line + ("  追従[s] " + " ".join(delays) if delays else ""))

    with OUT.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("beta", "track", "accuracy_percent", "mae_bpm", "follow_delay_s"))
        writer.writerows(result)
    print(OUT)


if __name__ == "__main__":
    main()
