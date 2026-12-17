"""作戦04（strategy_04_pocket Rev.0.2）のログを、行の種類ごとの CSV に分ける。

    python log_decode.py <ログ>
<ログ> は run_log.py が書いたファイル（「PC の時刻<TAB>行」）でも、シミュレーターの
sim/runs/<シナリオ>/serial.log（「ms<TAB>行」）でも、行だけのファイルでもよい。
<ログ> と同じフォルダに <名前>_T.csv・_E.csv・_P.csv・_F.csv・_state.csv を書く。
状態と出来事は番号を名前に直す。列の意味はスケッチの「解析用のログ」の節と EV_* の表と同じ。
"""
import csv
import pathlib
import re
import sys

# スケッチの STATE_NAME と同じ並び
STATES = [
    "WAIT", "GOTO_TURN", "GOTO_DRIVE", "FACE",
    "REAR_SCAN", "FRONT_SCAN", "FRONT_WIDE", "ALIGN", "APPROACH",
    "COMPLETE", "BACKOFF", "ESCAPE", "RECOVER",
    "POCKET_ENTRY", "POCKET_FIXD", "POCKET_AIM", "POCKET_MEAS", "POCKET_ALIGNX",
    "POCKET_MOVE", "POCKET_CHECK", "POCKET_COMPLETE", "END",
]
# スケッチの EV_* と同じ並び（1 から）
EVENTS = [
    "RESEL", "APFAIL", "BCIRC", "BNONE", "CORNER_ST", "PULSE_ST", "PULSE",
    "P_LEG", "P_LEND", "P_SERVO", "P_FIX", "P_FIXY", "P_TRIM", "P_SONAR", "P_MEAS",
    "P_SEEN", "P_DONE", "P_STALE", "P_OVER", "P_PULSE",
    "M_TURN", "M_DRIVE", "M_AXIS", "M_END", "M_RESET", "M_SETTLE", "M_ABORT",
]
COLS = {
    "T": ["t", "state", "pph", "plg", "mv", "px", "py", "ph", "cmdL", "cmdR", "curL", "curR",
          "wL", "wR", "photo", "pf", "pb", "dF", "dB", "thF", "thB", "odo",
          "lead", "grab", "apPulse", "apPulseN", "loop_max_ms", "tx_full"],
    "E": ["t", "event", "a", "px", "py", "ph", "state", "lead", "grab", "apLastD", "pocketLastD", "odo"],
    "P": ["t", "side", "theta", "d"],
    "F": ["t", "photo", "pf", "pb", "skipped"],
}
STATE_LINE = re.compile(r"# (\d+) -> (\S+) target=(\d+) pose=([-\d.]+),([-\d.]+),([-\d.]+)")


def main(path):
    src = pathlib.Path(path)
    rows = {k: [] for k in COLS}
    states = []
    for raw in src.read_text(encoding="utf-8", errors="replace").splitlines():
        line = raw.split("\t", 1)[-1].strip()
        m = STATE_LINE.match(line)
        if m:
            states.append(list(m.groups()))
            continue
        tag = line[:1]
        if tag not in COLS or line[1:2] != ",":
            continue
        f = line.split(",")[1:]
        if len(f) != len(COLS[tag]):
            continue  # 途中で切れた行（ケーブル抜けなど）
        if tag == "T":
            f[1] = STATES[int(f[1])]
            f[14] = "'" + f[14]  # 0010 を表計算ソフトで数字にしない
        elif tag == "E":
            f[1] = EVENTS[int(f[1]) - 1]
            f[6] = STATES[int(f[6])]
        elif tag == "F":
            f[1] = "'" + f[1]
        rows[tag].append(f)
    for tag, cols in COLS.items():
        with open(src.with_name(f"{src.stem}_{tag}.csv"), "w", newline="", encoding="utf-8-sig") as fo:
            w = csv.writer(fo)
            w.writerow(cols)
            w.writerows(rows[tag])
    with open(src.with_name(f"{src.stem}_state.csv"), "w", newline="", encoding="utf-8-sig") as fo:
        w = csv.writer(fo)
        w.writerow(["t", "state", "target", "px", "py", "ph"])
        w.writerows(states)
    print("、".join(f"{k} {len(v)}行" for k, v in rows.items()) + f"、状態遷移 {len(states)}行")


if __name__ == "__main__":
    main(sys.argv[1])
