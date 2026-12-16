"""結果の解析・図・レポート（Markdown）。"""
import json
from collections import Counter
from datetime import date
from itertools import groupby

import matplotlib

matplotlib.use("Agg")
import matplotlib.patches as mpatches  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import pandas as pd  # noqa: E402
from matplotlib import font_manager  # noqa: E402

from . import paths  # noqa: E402

# docs/FIELD.md の値（ファームウェアの CAN_X/... と同じ）
CANS = [
    (172, 45), (170, 81), (130, 81), (90, 81), (50, 81), (10, 81),
    (8, 45), (10, 9), (50, 9), (90, 9), (130, 9), (170, 9),
]
WAYPOINTS = [
    (145, 45), (150.9, 61.9), (149.1, 61.9), (109.1, 61.9), (69.1, 61.9),
    (29.1, 61.9), (27.1, 64.1), (29.1, 28.1), (30.9, 28.1), (70.9, 28.1),
    (110.9, 28.1), (150.9, 28.1),
]
FRONT_CYCLE = [(c, "front") for c in [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]]
REAR_CYCLE = [
    (1, "front"), (2, "front"), (1, "rear"), (3, "front"), (4, "front"),
    (5, "front"), (6, "front"), (5, "rear"), (7, "front"), (8, "front"),
    (7, "rear"), (9, "front"), (10, "front"), (11, "front"), (12, "front"),
]

STATE_ORDER = [
    "WAIT", "GOTO_TURN", "GOTO_DRIVE", "FACE", "REAR_SCAN", "FRONT_SCAN",
    "FRONT_CHECK", "FRONT_WIDE", "ALIGN", "APPROACH", "COMPLETE", "BACKOFF",
    "ESCAPE", "RECOVER", "END",
]
STATE_COLOR = dict(zip(STATE_ORDER, plt.get_cmap("tab20").colors))


def _setup_font():
    available = {f.name for f in font_manager.fontManager.ttflist}
    for cand in ["Yu Gothic", "Yu Gothic UI", "MS Gothic", "Meiryo", "Noto Sans CJK JP"]:
        if cand in available:
            matplotlib.rcParams["font.family"] = [cand]
            matplotlib.rcParams["axes.unicode_minus"] = False
            return cand
    matplotlib.rcParams["axes.unicode_minus"] = False
    return None


def load_run(name):
    d = paths.RUNS / name
    traj = pd.read_csv(d / "traj.csv")
    events = []
    with open(d / "events.jsonl", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line:
                try:
                    events.append(json.loads(line))
                except json.JSONDecodeError:
                    pass
    with open(d / "summary.json", encoding="utf-8") as f:
        summary = json.load(f)
    summary["name"] = name
    return traj, events, summary


def expected_sequence(rear_enabled, n):
    cycle = REAR_CYCLE if rear_enabled else FRONT_CYCLE
    if n <= 0:
        return []
    out = []
    while len(out) < n:
        out.extend(cycle)
    return out[:n]


def compare_order(summary, rear_enabled):
    actual = [(c["can"], c["side"]) for c in summary.get("completions", [])]
    expected = expected_sequence(rear_enabled, len(actual))
    for i, (a, e) in enumerate(zip(actual, expected)):
        if a != e:
            return {
                "ok": False,
                "index": i + 1,
                "actual": a,
                "expected": e,
            }
    return {"ok": True, "index": None, "actual": None, "expected": None}


# --------------------------------------------------------------------- 図
def plot_traj(summary, traj, events, out_png, rear_enabled):
    fig, ax = plt.subplots(figsize=(13.5, 7.2))
    ax.add_patch(mpatches.Rectangle((0, 0), 180, 90, fill=False, ec="black", lw=3))
    ax.add_patch(mpatches.Rectangle((0, 0), 180, 90, fc="#f7f7f2", ec="none", zorder=0))
    for i, (x, y) in enumerate(CANS):
        ax.add_patch(mpatches.Circle((x, y), 7, fill=False, ec="0.55", lw=0.8, ls=":", zorder=1))
        ax.plot([x], [y], "o", ms=3.5, color="0.35", zorder=2)
        ax.text(x, y - 0.8, str(i + 1), fontsize=7, ha="center", va="bottom", color="0.25")
    for i, (x, y) in enumerate(WAYPOINTS):
        ax.plot([x], [y], "+", ms=5, color="#1f77b4", zorder=2)
        ax.text(x, y + 1.2, f"w{i + 1}", fontsize=5.5, color="#1f77b4", ha="center")

    ax.plot(traj["x"], traj["y"], "-", color="#d62728", lw=1.2, label="真の軌跡", zorder=3)
    ax.plot(traj["ex"], traj["ey"], ":", color="#1f77b4", lw=1.0, label="推定の軌跡", zorder=3)

    for n, c in enumerate(summary.get("completions", []), start=1):
        ax.plot([c["x"]], [c["y"]], "o", ms=4, color="#2ca02c", zorder=4)
        ax.text(c["x"] + 1.5, c["y"] + 1.5, str(n), fontsize=8, color="#2ca02c",
                fontweight="bold", zorder=5)

    for e in events:
        t = e.get("type")
        if t == "collision":
            ax.plot([e["x"]], [e["y"]], "x", ms=9, mew=2, color="magenta", zorder=6)
        elif t == "boundary":
            ax.plot([e["x"]], [e["y"]], "^", ms=7, color="orange", zorder=6)
        elif t == "out_of_bounds":
            ax.plot([e["x"]], [e["y"]], "*", ms=14, color="black", zorder=6)

    ax.set_xlim(-4, 184)
    ax.set_ylim(94, -4)
    ax.set_aspect("equal")
    ax.set_xlabel("x [cm]")
    ax.set_ylabel("y [cm]")
    title = f"{summary['name']}（後ろで取る: {'有効' if rear_enabled else '無効'}）"
    ax.set_title(title)
    handles = [
        plt.Line2D([], [], color="#d62728", label="真の軌跡"),
        plt.Line2D([], [], color="#1f77b4", ls=":", label="推定の軌跡"),
        plt.Line2D([], [], marker="o", ls="", color="#2ca02c", label="成立（順番）"),
        plt.Line2D([], [], marker="x", ls="", color="magenta", label="衝突"),
        plt.Line2D([], [], marker="^", ls="", color="orange", label="境界踏み"),
        plt.Line2D([], [], marker="*", ls="", color="black", label="場外"),
    ]
    ax.legend(handles=handles, loc="upper left", fontsize=8, framealpha=0.9)
    fig.tight_layout()
    fig.savefig(out_png, dpi=130)
    plt.close(fig)


def plot_states(summary, traj, out_png):
    fig, ax = plt.subplots(figsize=(13.5, 4.2))
    states = traj["state"].tolist()
    times = traj["t_ms"].tolist()
    spans = []
    idx = 0
    for key, grp in groupby(states):
        n = len(list(grp))
        t0 = times[idx] / 1000.0
        idx += n
        t1 = times[idx] / 1000.0 if idx < len(times) else times[-1] / 1000.0
        spans.append((t0, t1 - t0, key))
    for t0, dur, key in spans:
        ax.broken_barh([(t0, max(dur, 0.02))], (0, 1),
                       facecolors=STATE_COLOR.get(key, "0.8"), edgecolors="none")
    for c in summary.get("completions", []):
        ax.axvline(c["t"], color="black", lw=0.7, ymax=0.86)
        ax.text(c["t"], 1.0, str(c["can"]), fontsize=6, ha="center", va="bottom",
                color="black")
    seen = []
    for _, _, key in spans:
        if key not in seen:
            seen.append(key)
    handles = [mpatches.Patch(color=STATE_COLOR.get(k, "0.8"), label=k) for k in seen]
    ax.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, -0.42),
              fontsize=6.5, ncol=min(len(seen), 10), framealpha=0.9)
    ax.set_xlim(0, traj["t_ms"].iloc[-1] / 1000.0)
    ax.set_ylim(0, 1.12)
    ax.set_yticks([])
    ax.set_xlabel("時間 [s]")
    ax.set_title(f"{summary['name']} 状態の時間帯（縦線: 成立、数字は缶番号）", fontsize=9)
    fig.tight_layout()
    fig.savefig(out_png, dpi=130)
    plt.close(fig)


# ------------------------------------------------------------------- レポート
def _fmt_side(s):
    return "前" if s == "front" else "後"


def _state_at(traj, t_ms):
    """その時刻にいちばん近いサンプルのファームウェア状態とセンサ値を返す。"""
    if traj.empty:
        return ""
    before = traj[traj["t_ms"] <= t_ms]
    r = before.iloc[-1] if not before.empty else traj.iloc[0]
    return (f"状態 {r['state']}（target {int(r['target'])}、"
            f"PF1/2 PB1/2 = {int(r['pf1'])}{int(r['pf2'])}{int(r['pb1'])}{int(r['pb2'])}、"
            f"alarm {int(r['alarm'])}、vL/vR {r['vL']:.1f}/{r['vR']:.1f} cm/s）")


def _event_table(events, types):
    rows = [e for e in events if e.get("type") in types]
    if not rows:
        return "（なし）\n"
    out = ["| 時刻 [s] | 種類 | 内容 |", "| --- | --- | --- |"]
    for e in rows:
        t = e.get("t_ms", 0) / 1000.0
        detail = ", ".join(
            f"{k}={v}" for k, v in e.items() if k not in ("t_ms", "type")
        )
        out.append(f"| {t:.1f} | {e['type']} | {detail} |")
    return "\n".join(out) + "\n"


def build_report(date_str, cfg, results):
    """results: [(scenario, summary, traj, events), ...]"""
    lines = []
    ap = lines.append
    ap(f"# {date_str} {cfg['output']['title']}（方式A）\n")
    fw_rel = cfg.get("firmware") or "firmware/robot_main/robot_main.ino"
    ap(f"`sim/` のシミュレーターで、`{fw_rel}` を書き換えずに")
    ap("PC 上で動かした結果。ノイズ・左右差・缶のずれは無し（理論値の回）。\n")

    ap("## 0. 結論（数値）\n")
    ap("| シナリオ | 審判の点 | FW の点 | 成立回数 | 別の缶 | 終了 | 衝突 | ノーカウント | 停止区間 |")
    ap("| --- | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |")
    for sc, sm, _, _ in results:
        ap(f"| {sm['name']} | {sm['judge_score']} | {sm['firmware_score']} | "
           f"{sm['n_completions']} | {sm['distinct_cans']} | {sm['termination']} | "
           f"{sm['collisions']} | {sm['no_counts']} | {sm['stall_count']} |")
    ap("")
    for sc, sm, _, _ in results:
        if sm["firmware_score"] != sm["judge_score"] or sm["firmware_n_done"] != sm["n_completions"]:
            ap(f"- {sm['name']}: ファームウェアは {sm['firmware_n_done']} 回完了して "
               f"{sm['firmware_score']} 点と数えたが、審判は {sm['n_completions']} 回 "
               f"{sm['judge_score']} 点（差 {sm['firmware_score'] - sm['judge_score']} 点、"
               f"回数 {sm['firmware_n_done'] - sm['n_completions']} 回）。"
               f"衝突 {sm['collisions']} 回、ノーカウント {sm['no_counts']} 回。")
    ap("")
    for sc, sm, _, _ in results:
        ap(f"- {sm['name']}: 推定位置の最大誤差 {sm['pose_error_max_cm']:.2f} cm、"
           f"向きの最大誤差 {sm['heading_error_max_deg']:.1f}°、"
           f"最小のすき間（境界 {sm['min_clearance_boundary_cm']:.2f} cm / "
           f"缶 {sm['min_clearance_can_cm']:.2f} cm）、"
           f"1 ループの最大 {sm['max_loop_ms']:.1f} ms、"
           f"サーボ同時 {sm['servo_simultaneous_count']} 回 "
           f"{sm['servo_simultaneous_s']:.3f} s")
    ap("")

    ap("## 1. 実行条件\n")
    ap("| 項目 | 値 | 出どころ |")
    ap("| --- | --- | --- |")
    # フィールドの寸法は設定から出す（2026-12-16 の実測 170.5×80 を入れた設定にも対応する）
    ap(f"| フィールド | {cfg['field']['w']:g}×{cfg['field']['h']:g}cm、缶 12 個、"
       f"円形シート半径 {cfg['robot']['circle_r_cm']:g}cm | docs/FIELD.md |")
    ap(f"| 走行時間 | {cfg['duration_s']} 秒 | 【資料】実施要項 |")
    ap(f"| ビームの半角 | ±{cfg['sonar']['beam_half_deg']}° | 【仮】未実測（最重要） |")
    ap(f"| 距離の誤差 | 標準偏差 {cfg['sonar']['range_noise_sd_cm']} cm | 【仮】理論値の回は 0 |")
    ap(f"| 左右の速さの比 | L {cfg['physics']['speed_ratio_L']} / R {cfg['physics']['speed_ratio_R']} | 【仮】理論値の回は 1 |")
    ap(f"| 缶の位置のずれ | {cfg['physics']['can_jitter_cm']} cm | 【仮】理論値の回は 0 |")
    ap(f"| 乱数シード | {cfg['seed']} | — |")
    ap(f"| 場外の判定 | out_mode={cfg['out_mode']}、余裕 {cfg['out_margin_cm']} cm | 【要確認】 |")
    ap(f"| 完成の保持時間 | {cfg['complete_hold_ms']} ms | 【資料】2 秒以上 |")
    ap("")
    ap("速さの表（物理）:\n")
    ap("| 表 | PWM→cm/s | 出どころ |")
    ap("| --- | --- | --- |")
    for name, table in cfg["physics"]["tables"].items():
        ap(f"| {name} | {', '.join(f'{a}→{b}' for a, b in table)} | "
           f"{'【仮】ファームウェアと同じ' if name == 'firmware' else '【計算】FA-130 + 114.7:1'} |")
    ap("")

    ap("## 2. シナリオごとの結果\n")
    for sc, sm, traj, events in results:
        rear = bool(sc.get("rear_grab"))
        ap(f"### {sm['name']}（後ろで取る: {'有効' if rear else '無効'}、"
           f"速さの表: {sc.get('speed_table')}）\n")
        ap(f"- 審判の点 **{sm['judge_score']}**、ファームウェアの点 {sm['firmware_score']}、"
           f"成立 {sm['n_completions']} 回（別の缶 {sm['distinct_cans']} 個）")
        ap(f"- 終了: {sm['termination']}（{sm['termination_t_s']:.1f} 秒）")
        n_bnd = sum(1 for e in events if e.get("type") == "boundary")
        n_wd = sum(1 for e in events if e.get("type") == "watchdog")
        n_skip = sum(1 for e in events if e.get("type") == "skip")
        ap(f"- 衝突 {sm['collisions']}、ノーカウント {sm['no_counts']}、"
           f"30 秒以上の停止区間 {sm['stall_count']}、境界踏み {n_bnd}、"
           f"watchdog {n_wd}、飛ばした缶 {n_skip}、"
           f"推定位置の最大誤差 {sm['pose_error_max_cm']:.2f} cm、"
           f"最小のすき間（境界 {sm['min_clearance_boundary_cm']:.2f} / "
           f"缶 {sm['min_clearance_can_cm']:.2f} cm）")
        ap(f"\n![{sm['name']} 軌跡]({sm['name']}_traj.png)\n")
        ap(f"![{sm['name']} 状態]({sm['name']}_states.png)\n")

        comp = compare_order(sm, rear)
        if comp["ok"]:
            ap("目指す順番と**一致**（記録した範囲）。\n")
        else:
            a = comp["actual"]
            e = comp["expected"]
            ap(f"目指す順番と**最初に食い違ったのは {comp['index']} 番目**: "
               f"実際は {a[0]}（{_fmt_side(a[1])}）、目指す順番は {e[0]}（{_fmt_side(e[1])}）。\n")

        ap("| 順 | 時刻 [s] | 缶 | 前/後 | 点 | 中心距離 [cm] | 端距離 [cm] |")
        ap("| ---: | ---: | ---: | --- | ---: | ---: | ---: |")
        for i, c in enumerate(sm["completions"], start=1):
            ap(f"| {i} | {c['t']:.1f} | {c['can']} | {_fmt_side(c['side'])} | "
               f"{c['score']} | {c['d_center_cm']:.2f} | {c['d_edge_cm']:.2f} |")
        ap("")
        ap("失敗・注意の記録:\n")
        ap(_event_table(events, {"collision", "out_of_bounds", "boundary", "watchdog",
                                 "skip", "no_count", "same_as_last", "servo_simultaneous"}))
        stalls = [e for e in events if e.get("type") == "stall"]
        if stalls:
            ap("停止区間（30 秒以上、新しい成立なし）:\n")
            for s in stalls:
                st = ", ".join(f"{k} {v:.1f}s" for k, v in sorted(
                    s.get("states", {}).items(), key=lambda kv: -kv[1])[:4])
                ap(f"- {s['t0_ms'] / 1000:.1f}〜{s['t1_ms'] / 1000:.1f} 秒"
                   f"（{s['duration_s']:.1f} 秒）: {st}")
            ap("")

    ap("## 3. 目指す順番\n")
    ap("- 後ろ無効: " + " → ".join(f"{c}" for c, _ in FRONT_CYCLE) + " の繰り返し")
    ap("- 後ろ有効: " + " → ".join(f"{c}{'(後)' if s == 'rear' else ''}"
                                   for c, s in REAR_CYCLE) + " の繰り返し")
    ap("")

    ap("## 4. 止まった位置のまとめ\n")
    ap("目標: 車体の中心と缶の中心が 17cm、先頭の端と缶の中心が 5.5〜6cm。\n")
    ap("| シナリオ | 中心距離の平均 | 中心距離の範囲 | 端距離の平均 |")
    ap("| --- | ---: | --- | ---: |")
    for sc, sm, _, _ in results:
        cs = [c["d_center_cm"] for c in sm["completions"]]
        es = [c["d_edge_cm"] for c in sm["completions"]]
        if cs:
            ap(f"| {sm['name']} | {sum(cs) / len(cs):.2f} | "
               f"{min(cs):.2f}〜{max(cs):.2f} | {sum(es) / len(es):.2f} |")
        else:
            ap(f"| {sm['name']} | — | — | — |")
    ap("")

    ap("## 5. ファームウェアの挙動で気になった点（自動検出）\n")
    any_issue = False
    for sc, sm, traj, events in results:
        notes = []
        for e in events:
            t = e.get("type")
            t_ms = e.get("t_ms", 0)
            st = _state_at(traj, t_ms)
            if t == "collision":
                notes.append(f"{t_ms / 1000:.2f} 秒に缶 {e['can']} と衝突"
                             f"（真 x={e['x']:.1f}, y={e['y']:.1f}, h={e['h']:.0f}°、{st}）")
            elif t == "out_of_bounds":
                notes.append(f"{t_ms / 1000:.2f} 秒に場外"
                             f"（真 x={e['x']:.1f}, y={e['y']:.1f}, h={e['h']:.0f}°、{st}）")
            elif t == "no_count":
                notes.append(f"{t_ms / 1000:.2f} 秒にノーカウント"
                             f"（理由 {e.get('reason')}、真 x={e['x']:.1f}, y={e['y']:.1f}、{st}）")
            elif t == "watchdog":
                notes.append(f"{t_ms / 1000:.2f} 秒に watchdog"
                             f"（1 ループ {e.get('loop_ms')} ms、{st}）")
            elif t == "boundary":
                notes.append(f"{t_ms / 1000:.2f} 秒に境界を踏んだ"
                             f"（真 x={e['x']:.1f}, y={e['y']:.1f}, h={e['h']:.0f}°、{st}）")
            elif t == "skip":
                notes.append(f"{t_ms / 1000:.2f} 秒に缶 {e.get('can')} を飛ばした（{st}）")
        comp = compare_order(sm, bool(sc.get("rear_grab")))
        if notes or not comp["ok"]:
            any_issue = True
            ap(f"**{sm['name']}**\n")
            for n in notes:
                ap(f"- {n}")
            if not comp["ok"]:
                ap(f"- 順番が {comp['index']} 番目で食い違った"
                   f"（実際 {comp['actual'][0]}（{_fmt_side(comp['actual'][1])}）、"
                   f"目指す順番 {comp['expected'][0]}（{_fmt_side(comp['expected'][1])}））。"
                   f"serial.log の該当時刻の状態遷移を見る。")
            ap("")
    if not any_issue:
        ap("（自動検出できた問題なし）")
    ap("")

    ap("## 6. 方式と省いたこと\n")
    ap("- 方式A: `firmware/robot_main/robot_main.ino` をコピーし、定数だけ置換して")
    ap("  `harness/main.cpp` から `#include` して、Arduino API を仮想時計で差し替えて動かした。")
    ap("  ファームウェアの状態遷移・判断は一切書き換えていない。")
    ap("- モデルに入れたもの: TB6612 の真理値表、車輪の一次遅れ、差動 2 輪、フォトセンサ 4 個、")
    ap("  超音波 2 個（サーボの実角）、審判（アラーム High と停止と円の重なり）、当たり判定、場外。")
    ap("- 省いたもの: 床のこすれ・その場旋回の負荷、缶を倒す物理（当たったら取り除くだけ）、")
    ap("  サーボの 5V 降下、超音波の缶以外（壁・車体）からの反射、Serial 以外の割込み。")
    ap("")
    ap("## 7. 前提値と出どころ（全体）\n")
    ap("値ごとの出どころは `sim/config/default.yaml` のコメントに書いた。")
    ap("【仮】の値は実測で置き換える。特に結果に効くのは、")
    ap("超音波のビーム幅・速さの表（ギア 114.7:1 の実測）・フォトセンサの横位置。")
    ap("")

    return "\n".join(lines) + "\n"


def result_dir(cfg, date_str):
    out = cfg["output"]
    return paths.STRATEGIES / out["strategy"] / "結果" / f"{date_str}_{out['title']}"


def generate(cfg, results):
    """results: [(scenario, summary), ...] を受け取り、PNG とレポートを結果のフォルダに書く。"""
    font = _setup_font()
    date_str = date.today().isoformat()
    out_dir = result_dir(cfg, date_str)
    out_dir.mkdir(parents=True, exist_ok=True)
    full = []
    for sc, summary in results:
        name = summary["name"]
        traj, events, _ = load_run(name)
        rear = bool(sc.get("rear_grab"))
        plot_traj(summary, traj, events, out_dir / f"{name}_traj.png", rear)
        plot_states(summary, traj, out_dir / f"{name}_states.png")
        full.append((sc, summary, traj, events))
    report = build_report(date_str, cfg, full)
    report_path = out_dir / "レポート.md"
    report_path.write_text(report, encoding="utf-8")
    return report_path, font
