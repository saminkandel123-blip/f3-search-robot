"""計画（sim/strategy2.py の results.json）から、ファームウェアの手順表 plan.h を作る。

作戦 07（解析計算の作戦10「外周・前後交互」）のように、止まる位置を缶ごとに選んだ計画は、
「どの姿勢へ動いて、どちら側で缶を取るか」の並びになっている。この並びを、実機で実行できる
絶対姿勢の表（PROGMEM）に直すのがこのスクリプトである。

使い方:
    cd sim
    python plan_to_fw.py --strategy 10 --out ../firmware/strategy_07_alternate/plan.h
    python plan_to_fw.py --strategy 10 --sketch-dir ../firmware/strategy_08_alternate \\
        --engine ../firmware/strategy_07_alternate/strategy_07_alternate.ino

    --results  results.json（既定: 作戦/00_作戦比較/結果/2026-12-16_実測で再計算/results.json。
               無ければ 2026-12-15_解析計算/results.json）
    --config   座標の基準になる設定（既定: config/measured_20261216.yaml。
               スタート位置・缶の座標・フォトセンサの位置をここから読む）
    --strategy results.json の detail のキー（"10" = 作戦10 = このリポジトリの 07）
    --out      書き出す plan.h
    --sketch-dir  スケッチのフォルダ。指定すると plan.h に加えてエンジン（--engine）を写す

仕組み:
  1. results.json の steps[i] は、前の「止まった姿勢」からの相対の動き（turn / drive）で書いてある。
     スタート位置から積分すると、その手順の「測り直す位置」の姿勢が出る。
     手順の動きが折れ線（直進が 2 本以上）のときは、直進の終わりごとに姿勢を置く。
     エンジンは 1 姿勢につき 1 本の直線しか走らないので、まとめると計画に無い旋回が起きる。
  2. 「止まった姿勢」は、缶の位置 + 止まる距離 + 横ずれ から計算できる（止まる距離は
     前のフォトセンサが円に入る距離）。積分した姿勢と缶の位置の関係を確かめ、
     食い違えば警告を出す（座標系・設定の取り違えを見つけるため）。
     缶が首振り（±20°）に入るかは、サーボ（距離センサの面）の位置から見た向きで確かめる。
  3. 末尾の繰り返し（同じ並びが 2 周以上続く所）を見つけて、繰り返し区間
     （PLAN_LOOP_FROM）を決める。継ぎ目で同じ缶が続く（0 点になる）ときは警告を出す。

値の出どころ（AGENTS.md の印）:
  【計算】このスクリプトで計算した値（results.json の姿勢と缶の座標から）
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
RESULT_DIR = REPO / "作戦" / "00_作戦比較" / "結果"
DEFAULT_RESULTS = [RESULT_DIR / "2026-12-16_実測で再計算" / "results.json",
                   RESULT_DIR / "2026-12-15_解析計算" / "results.json"]
DEFAULT_CONFIG = HERE / "config" / "measured_20261216.yaml"
# ファームウェアの定数（距離センサの面の位置・首振りの半角）。座標の基準になる設定
# （measured_*.yaml）は default.yaml を継承していて、"firmware:" がスケッチのパスなので、
# 定数は strategy2.py と同じ strategy2.yaml から読む。
TIMING_CONFIG = HERE / "config" / "strategy2.yaml"


# ---------------------------------------------------------------- 幾何
def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def wrap360(a):
    return a % 360.0


def fvec(h):
    """向き h（上 0°・時計回りが正）の単位ベクトル。x は右、y は下"""
    r = math.radians(h)
    return math.sin(r), -math.cos(r)


def bearing(x0, y0, x1, y1):
    """(x0,y0) から (x1,y1) への向き（上 0°・時計回りが正）"""
    return math.degrees(math.atan2(x1 - x0, -(y1 - y0))) % 360.0


def load_cfg(path):
    """extends: をたどって設定を読む（sim/config/measured_*.yaml は default.yaml を継承する）"""
    path = Path(path)
    cfg = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    base = cfg.get("extends")
    if base:
        parent = load_cfg((path.parent / base).resolve())
        for k, v in cfg.items():
            if k == "extends":
                continue
            if isinstance(v, dict) and isinstance(parent.get(k), dict):
                parent[k] = {**parent[k], **v}
            else:
                parent[k] = v
        return parent
    cfg.pop("extends", None)
    return cfg


class Geometry:
    """止まる位置の計算に使う、車体とフォトセンサの寸法"""

    def __init__(self, cfg):
        self.cans = list(zip(cfg["cans"]["x"], cfg["cans"]["y"]))
        self.start = (float(cfg["start"]["x"]), float(cfg["start"]["y"]), float(cfg["start"]["h"]))
        self.field = (cfg["field"]["w"], cfg["field"]["h"])
        self.can_r = cfg["robot"]["can_r_cm"]
        self.circle_r = cfg["robot"]["circle_r_cm"]
        photo = cfg["photo"]
        if "sensors" in photo:                 # 【実測 12-16】以降の書き方（前後 4 個の並び）
            fwd = [p for p in photo["sensors"] if p["forward_cm"] > 0]
            # 前の 2 個のうち、いちばん近い列で円に入る距離。strategy2.py の stop_dist と同じ式
            self.photo_fwd = fwd[0]["forward_cm"]
            self.photo_right = [p["right_cm"] for p in fwd]
        else:                                  # 2026-12-15 までの書き方（前の 2 個の前後・左右）
            # 【仮】long_cm 10.5, lat_cm 4.0。2026-12-15 の解析計算はこの値で計算してある
            self.photo_fwd = photo["long_cm"]
            self.photo_right = [-photo["lat_cm"], photo["lat_cm"]]
        fw = load_cfg(TIMING_CONFIG)["firmware"]
        if isinstance(cfg.get("firmware"), dict):
            fw = {**fw, **cfg["firmware"]}
        self.sonar_fwd = float(fw["sonar_offset_front_cm"])   # 【実測 12-16】回転の中心から前の距離センサの面まで
        self.sonar_back = float(fw["sonar_offset_back_cm"])   # 【実測 12-16】後ろ
        self.scan_half = float(fw["scan_half_deg"])           # 【資料】測り直しの首振りの半角（±20°）

    def servo_pos(self, pre, lead):
        """先頭側の距離センサ（サーボ）の面の位置と、その側の軸の向き。
        サーボは回転の中心から前 11.5／後ろ 10.3cm 先にあるので、缶の見える角は
        車体の中心から測った角と違う（中心から 12.5° がサーボから 43° になる）"""
        h = pre[2] if lead > 0 else wrap360(pre[2] + 180)
        a = self.sonar_fwd if lead > 0 else self.sonar_back
        fx, fy = fvec(h)
        return pre[0] + a * fx, pre[1] + a * fy, h

    def stop_dist(self, lateral):
        off = min(abs(lateral - r) for r in self.photo_right)
        if off >= self.circle_r:
            return None
        return self.photo_fwd + math.sqrt(self.circle_r ** 2 - off * off)

    def stop_pose(self, can, phi, lateral):
        """缶 can（0 始まり）を phi の向きから取るときの、止まった姿勢 (x, y, h)"""
        ds = self.stop_dist(lateral)
        if ds is None:
            raise ValueError(f"横ずれ {lateral} では円に入らない（フォトセンサの位置を確かめる）")
        ux, uy = fvec(phi)
        px_, py_ = math.cos(math.radians(phi)), math.sin(math.radians(phi))
        cx, cy = self.cans[can]
        return cx + ds * ux + lateral * px_, cy + ds * uy + lateral * py_


# ---------------------------------------------------------------- 計画の読み込み
def load_steps(results_path, key):
    data = json.loads(Path(results_path).read_text(encoding="utf-8"))
    detail = data.get("detail") or {}
    if key not in detail:
        raise KeyError(f"results.json に作戦キー {key!r} が無い（あるキー: {', '.join(detail) or 'なし'}）")
    steps = detail[key]["steps"]
    if not steps:
        raise ValueError("手順が空")
    score = None
    for label, rows in (data.get("cases") or {}).items():
        if not label.startswith("基本"):
            continue
        for row in rows:
            if row.get("key") == key:
                score = row
    return steps, score, detail[key]


def norm_move(m):
    """動きの書き方をそろえる。12-15 は ["turn", deg] / ["drive", cm, back]、
    2026-12-16 以降は {"kind": "turn", "deg": …} / {"kind": "drive", "cm": …, "back": …}"""
    if isinstance(m, dict):
        if m["kind"] == "turn":
            return ("turn", float(m["deg"]))
        return ("drive", float(m["cm"]), bool(m.get("back")))
    if m[0] == "turn":
        return ("turn", float(m[1]))
    return ("drive", float(m[1]), bool(m[2]) if len(m) > 2 else False)


def poses_of(x, y, h, moves):
    """動きの列を、ファームウェアが 1 つずつ実行する姿勢の並びに直す。

    エンジンは 1 姿勢につき「向く→走る→向く」の 1 本の直線しか走らない。計画が
    「向く→3.9cm→向く→9.1cm後退→向く」のような折れ線のとき、終点だけを姿勢にすると
    エンジンは「向く→11.7cm 直進→向く」で行き、計画に無い大きな旋回が壁際で起きる。
    そこで直進の終わりごとに姿勢を置く。その姿勢の向きは「そこで曲がって次に走る向き」
    （最後の姿勢の向きは、その手順の最後の向き）。"""
    mv = [norm_move(m) for m in moves or []]
    hdr, hh = [], h                       # 各直進を走る向き
    for m in mv:
        if m[0] == "turn":
            hh = wrap360(hh + m[1])
        else:
            hdr.append(hh)
    out, hh, k = [], h, 0
    for m in mv:
        if m[0] == "turn":
            hh = wrap360(hh + m[1])
            continue
        sign = -1 if m[2] else 1
        fx, fy = fvec(hh)
        x += sign * m[1] * fx
        y += sign * m[1] * fy
        k += 1
        if k < len(hdr):                  # このあとにも直進がある → ここで折れる
            out.append((x, y, hdr[k]))
    out.append((x, y, wrap360(hh)))
    return out


def _pose(d):
    return (float(d["x"]), float(d["y"]), float(d["h"]))


def integrate(steps, geo, tol_cm=0.5, tol_deg=2.0):
    """手順ごとの姿勢の並び（経由点を含む）と、測り直す位置・止まった姿勢を出す。

    動き（moves）は相対だが、2026-12-16 以降の results.json は start / pre / stop も書いてある。
    書いてあればそちらを優先し、無ければスタート位置から積分する（12-15 の形式）。
    strategy2.py の DP は「止まった姿勢」を次の出発点にするので、積分のときもそう扱う。
    """
    x, y, h = geo.start
    out, warn, wide = [], [], []
    for i, s in enumerate(steps):
        if s.get("start"):                       # この段の始まりの姿勢が書いてある
            x, y, h = _pose(s["start"])
        ends = poses_of(x, y, h, s.get("moves"))
        x, y, h = ends[-1]
        if s.get("pre"):                         # 測り直す位置が書いてある
            pre = _pose(s["pre"])
            dy = math.hypot(pre[0] - ends[-1][0], pre[1] - ends[-1][1])
            if dy > tol_cm:
                warn.append(f"手順 {i}（{s['can']}番）: pre と moves の積分が {dy:.2f} cm 違う")
            dh = abs(wrap180(pre[2] - ends[-1][2]))
            if dh > tol_deg:
                warn.append(f"手順 {i}（{s['can']}番）: pre と moves の向きが {dh:.1f}° 違う")
            ends[-1] = pre
            x, y, h = pre
        if not ends:                             # 動きが無い（その場で取る）手順
            ends.append((x, y, wrap360(h)))
        pre = ends[-1]
        can = int(s["can"]) - 1
        phi = s.get("phi")
        lateral = float(s.get("lateral") or 0.0)
        if s.get("stop"):
            stop = _pose(s["stop"])
        elif phi is not None:
            sx, sy = geo.stop_pose(can, float(phi), lateral)
            stop = (sx, sy, pre[2])
        else:
            stop = (pre[0], pre[1], pre[2])
        if phi is not None:
            ux, uy = fvec(float(phi))
            ap = (pre[0] - stop[0]) * ux + (pre[1] - stop[1]) * uy
            off = math.hypot(pre[0] - (stop[0] + ap * ux), pre[1] - (stop[1] + ap * uy))
        else:
            ap = math.hypot(pre[0] - stop[0], pre[1] - stop[1])
            off = 0.0
        if s.get("approach_cm") is not None:
            ap_json = float(s["approach_cm"])
            if abs(ap - ap_json) > tol_cm:
                warn.append(f"手順 {i}（{s['can']}番）: 寄る距離が {ap:.2f} cm と "
                            f"{ap_json:.2f} cm で違う")
            ap = ap_json
        cx, cy = geo.cans[can]
        dist = math.hypot(cx - pre[0], cy - pre[1])
        bear = bearing(pre[0], pre[1], cx, cy)
        lead_h = pre[2] if s["lead"] > 0 else wrap360(pre[2] + 180)
        ang = wrap180(bear - lead_h)                     # 車体の中心から見た缶の向き（参考）
        # 首振りはサーボ（距離センサの面）の位置から見た向きで決まる。サーボは中心から
        # 前 11.5／後ろ 10.3cm 先なので、中心から見た角とは別の角になる【2026-12-16 変更】
        vx, vy, axis = geo.servo_pos(pre, int(s["lead"]))
        ang_sv = wrap180(bearing(vx, vy, cx, cy) - axis)
        if off > tol_cm:
            warn.append(f"手順 {i}（{can + 1}番）: 測り直す位置が止まった姿勢の延長に無い（ずれ {off:.2f} cm）")
        if ap < -tol_cm:
            warn.append(f"手順 {i}（{can + 1}番）: 寄る距離が負（{ap:.2f} cm）")
        if ap > 15.0 + tol_cm:
            warn.append(f"手順 {i}（{can + 1}番）: 寄る距離が 15cm を超える（{ap:.2f} cm）")
        if abs(ang_sv) > geo.scan_half + 1e-9:
            wide.append((i, can, ang_sv))
        out.append(dict(step=i, can=can, lead=int(s["lead"]), pre=pre, ends=ends,
                        stop=stop, ap=ap, lateral=lateral,
                        phi=float(phi) if phi is not None else None,
                        dist=dist, ang=ang, ang_sv=ang_sv, off=off))
        x, y, h = stop[0], stop[1], pre[2]     # 次は止まった姿勢から
    if wide:      # 同じ理由の警告が手順の数だけ並ぶので、まとめて 1 つにする
        a = [w[2] for w in wide]
        steps = ", ".join(f"{w[0]}（{w[1] + 1}番 {w[2]:+.0f}°）" for w in wide[:8])
        more = "" if len(wide) <= 8 else f" ほか {len(wide) - 8} 手順"
        warn.append(f"缶がサーボ（距離センサの面）から ±{geo.scan_half:g}° の外にある手順が "
                    f"{len(wide)} 個ある（{min(a):+.0f}〜{max(a):+.0f}°）: 手順 {steps}{more}。"
                    f"このままでは首振り（±{geo.scan_half:g}°）に缶が入らない。"
                    "首振りの中心を地図の缶の方向に合わせれば（作戦03・08 のエンジンの aimAt）±20° のままでよい。"
                    "正面中心のままだと広い首振りに落ちて 1 手順 0.4 秒ほど遅い")
    return out, warn


# ---------------------------------------------------------------- 繰り返し区間
def seam_of(poses, start):
    """繰り返しの継ぎ目のずれ (位置 [cm], 向き [度])。

    表を最後まで走ったあと start 番目へ戻るとき、計画では「start-1 番目の止まった姿勢」から
    「start 番目の測り直す位置」へ動く。表の最後の止まった姿勢がそれと同じ所にあれば、
    戻っても計画どおりの動きでつながる（ずれ 0）。違えば、計画に無い動きになる。
    """
    if start <= 0:
        return (0.0, 0.0)
    a = poses[start - 1]["stop"]
    b = poses[-1]["stop"]
    return (math.hypot(a[0] - b[0], a[1] - b[1]), abs(wrap180(a[2] - b[2])))


def find_loop(poses, seam_cm=2.0, seam_deg=10.0):
    """手順の並び（缶・取る側）の周期と、繰り返しに入る位置を出す。

    先頭に 1 周（12 手順）があり、そのあとが短い周期（2個の往復・3個まわし）になる計画が
    多い。表の全体を 1 つの周期で見ると見つからないので、末尾の繰り返しを探す。

    手順 i と i-p が同じ（缶・取る側）なら周期 p で繰り返している。末尾から見て、その
    関係が成り立たなくなる最後の i（bad）より後ろが繰り返しになる。先頭の 1 周は
    スタート位置から来るので繰り返しには使わない（start ≥ p）。計画は 3 分ちょうどで
    切るので最後の周は途中で終わる。繰り返す長さは周期の整数倍にして、端数を先頭から除く。

    候補がいくつもあるときは、継ぎ目（表の最後 → 繰り返しの先頭）が計画どおりにつながる
    （位置と向きのずれが小さい）ものを採る。どれもつながらないときは、いちばん長く
    繰り返せるものを採って警告を出す。継ぎ目で同じ缶が続く（0 点になる）ときも警告する。
    """
    key = [(p["can"], p["lead"]) for p in poses]
    n = len(key)
    best = None
    for p in range(1, n // 2 + 1):
        bad = None
        for i in range(p, n):
            if key[i] != key[i - p]:
                bad = i
        s0 = max(0 if bad is None else bad - p + 1, p)     # 最初の 1 周は繰り返しに使わない
        k = (n - s0) // p
        for j in range(k, 1, -1):                          # 2 周以上残る候補
            start = n - j * p
            dist, deg = seam_of(poses, start)
            # つながる候補 → ずれが小さい → 長く繰り返せる（start が小さい）順に採る
            cand = (dist > seam_cm or deg > seam_deg, round(dist, 1), round(deg, 1), start, p)
            if best is None or cand < best:
                best = cand
    if best is None:
        return 0, "周期なし（表の先頭に戻る）", []
    _, dist, deg, loop_from, period = best
    reps = (n - loop_from) // period
    warn = []
    if key[-1][0] == key[loop_from][0]:
        warn.append(f"継ぎ目で {key[-1][0] + 1}番 が続く（{n} 番目の手順が同じ缶で 0 点になる）。"
                    "--loop-from で別の位置を指定する")
    if dist > seam_cm or deg > seam_deg:
        warn.append(f"継ぎ目（{n} 番目の手順 → {loop_from + 1} 番目）が計画どおりにつながらない"
                    f"（位置 {dist:.1f} cm・向き {deg:.0f}° のずれ）。最後の周の止まる位置が"
                    "ほかの周と違うため。計画を作り直して確かめるか、--loop-from で短くする")
    return loop_from, (f"周期 {period} 手順、{loop_from} 番目から {n - loop_from} 手順"
                       f"（{reps} 周）を繰り返す。継ぎ目のずれ 位置 {dist:.2f} cm・向き {deg:.1f}°"), warn


# ---------------------------------------------------------------- plan.h を書く
TEMPLATE = """\
// plan.h — {title}
//   このファイルは sim/plan_to_fw.py が作る。手で直さない（直すなら results.json を作り直す）。
//
//   作戦キー      : {key}（{keyname}）
//   作戦の名前    : {name}
//   生成元        : {results}
//   座標の基準    : {config}
//                   原点 = 白い面の左上、x は右、y は下 [cm]。向きは上 0°・時計回りが正 [度]
//   スタート      : ({sx:.1f}, {sy:.1f}, {sh:.1f})
//   手順の数      : {n}（このうち 0 始まりで {loop} 番目 ＝ {loop1} 個目から繰り返す）
//                   {loop_note}
//
//   姿勢は「測り直す位置」。最後の姿勢に着いたら、lead 側（+1 前 / -1 後ろ）のサーボで
//   缶を測り直し、向きを合わせて lead 側で寄り、フォトセンサが円に入ったら止まる。
//   止まったら、測った缶の位置で推定位置を直してから次の手順へ進む。
//
//   手順の見方:
//     PLAN_STEP[i].first から n 個の姿勢 PLAN_POSE[] へ、順に「向く→走る→向く」で動く。
//     n = 1 なら 1 つの姿勢へまっすぐ。n が 2 以上なら折れ線で、姿勢ごとに着いたら
//     そこで向きを合わせてから次の姿勢へ走る（計画の「向く→走る→向く→走る」をそのまま）。
//     lead は取る側、can は缶の番号（1〜12）。
//   {via_note}
#ifndef PLAN_H
#define PLAN_H

struct PlanPose {{
  float x;      // cm
  float y;      // cm
  float h;      // 度（上 0°・時計回りが正）
}};

struct PlanStep {{
  uint16_t first;   // PLAN_POSE の何番目から
  uint8_t n;        // 姿勢の数（1〜{max_pose}）
  int8_t lead;      // +1: 前で取る / -1: 後ろで取る
  int8_t can;       // 缶の番号（1〜12）
  float approach_cm; // 測り直す位置から止まる位置まで寄る距離（計画の値。寄りすぎの歯止めに使う）
  float stop_cm;     // 計画の止まる位置の、缶の中心から車体の中心までの距離（止まったあとの微調整に使う）
  float stop_x;      // 計画の止まる位置（推定位置の直しに使う）
  float stop_y;
  float stop_h;
}};

#define PLAN_NAME  "{name}"
#define PLAN_N {n}
#define PLAN_LOOP_FROM {loop}          // 表の最後まで来たら、この手順に戻る
#define PLAN_SCAN_HALF_DEG 20          // 測り直しの首振りの半角（±この角度）
#define PLAN_POSE_N {npose}

static const PlanPose PLAN_POSE[PLAN_POSE_N] PROGMEM = {{
{poses}
}};

static const PlanStep PLAN_STEP[PLAN_N] PROGMEM = {{
{steps}
}};

#endif  // PLAN_H
"""


def fmt_pose(p):
    return f"{{{p[0]:7.2f}f, {p[1]:7.2f}f, {p[2]:6.1f}f}}"


def write_plan(out_path, poses, loop_from, ctx, geo_cans):
    lines_pose, lines_step = [], []
    idx = 0
    max_pose = 1
    for p in poses:
        first = idx
        for k, seg in enumerate(p["ends"]):
            label = "測り直す位置" if k == len(p["ends"]) - 1 else f"折れ点 {k + 1}"
            lines_pose.append(f"  {fmt_pose(seg)},   // {idx}: {p['can'] + 1}番"
                              f"（{'前' if p['lead'] > 0 else '後ろ'}で取る）{label}")
            idx += 1
        n = len(p["ends"])
        max_pose = max(max_pose, n)
        stop_cm = math.hypot(p["stop"][0] - geo_cans[p["can"]][0], p["stop"][1] - geo_cans[p["can"]][1])
        st = p["stop"]
        lines_step.append(f"  {{{first}, {n}, {p['lead']:+d}, {p['can'] + 1}, {p['ap']:.1f}f,"
                          f" {stop_cm:.2f}f, {st[0]:.2f}f, {st[1]:.2f}f, {st[2]:.1f}f}},"
                          f"   // {p['step']}: {p['can'] + 1}番"
                          f"（{'前' if p['lead'] > 0 else '後ろ'}）缶まで {p['dist']:.1f} cm"
                          f"（寄る {p['ap']:.1f} cm）")
    ctx = dict(ctx)
    ctx.update(n=len(poses), loop=loop_from, loop1=loop_from + 1, npose=idx, max_pose=max_pose,
               poses="\n".join(lines_pose), steps="\n".join(lines_step))
    Path(out_path).parent.mkdir(parents=True, exist_ok=True)
    Path(out_path).write_text(TEMPLATE.format(**ctx), encoding="utf-8")


def copy_sketch(sketch_dir, engine):
    """エンジン（.ino）を写して、スケッチのフォルダを作る。Arduino はフォルダ名と .ino 名を揃える"""
    sketch_dir = Path(sketch_dir)
    sketch_dir.mkdir(parents=True, exist_ok=True)
    dst = sketch_dir / (sketch_dir.name + ".ino")
    if dst.exists() and dst.read_bytes() == Path(engine).read_bytes():
        return dst
    dst.write_bytes(Path(engine).read_bytes())
    return dst


# ---------------------------------------------------------------- コマンド
def main(argv=None):
    ap = argparse.ArgumentParser(description="計画（results.json）からファームウェアの手順表 plan.h を作る")
    ap.add_argument("--results", default=None, help="results.json（既定: 実測で再計算 → 解析計算の順に探す）")
    ap.add_argument("--config", default=str(DEFAULT_CONFIG), help="座標の基準になる設定 yaml")
    ap.add_argument("--strategy", default="10", help="results.json の detail のキー（10 = 作戦10 = 07）")
    ap.add_argument("--loop-from", type=int, default=None, metavar="N",
                    help="繰り返しに入る手順の番号を指定する（PLAN_LOOP_FROM と同じ 0 始まり。"
                         "指定しなければ、末尾の繰り返し（同じ並びが 2 周以上続く所）から自動で決める）")
    ap.add_argument("--out", default=None, help="書き出す plan.h")
    ap.add_argument("--sketch-dir", default=None, help="スケッチのフォルダ（指定するとエンジンも写す）")
    ap.add_argument("--engine", default=str(REPO / "firmware" / "strategy_07_alternate"
                                           / "strategy_07_alternate.ino"),
                    help="写すエンジンの .ino")
    ap.add_argument("--title", default=None, help="plan.h の見出し")
    ap.add_argument("--name", default=None, help="PLAN_NAME（シリアルに出る作戦の名前）")
    ap.add_argument("--strict", action="store_true", help="警告があれば plan.h を書かずに終わる（終了コード 1）")
    ap.add_argument("--list", action="store_true", help="results.json にある作戦キーを出す")
    args = ap.parse_args(argv)

    results = Path(args.results).resolve() if args.results else next((p for p in DEFAULT_RESULTS if p.exists()), None)
    if results is None:
        raise SystemExit("results.json が見つからない（--results で指定する）")

    if args.list:
        data = json.loads(results.read_text(encoding="utf-8"))
        for k, v in (data.get("detail") or {}).items():
            print(f"{k:>4}  {v.get('seq', '')[:80]}")
        return 0

    cfg_path = Path(args.config).resolve()
    if not cfg_path.is_absolute():
        cfg_path = HERE / cfg_path if (HERE / cfg_path).exists() else cfg_path
    geo = Geometry(load_cfg(cfg_path))
    steps, score_row, det = load_steps(results, args.strategy)
    poses, warn = integrate(steps, geo)
    n = len(poses)
    auto, auto_note, loop_warn = find_loop(poses)
    if args.loop_from is None:
        loop_from, loop_note = auto, auto_note
    else:
        loop_from = args.loop_from
        if not 0 <= loop_from < n:
            raise SystemExit(f"--loop-from {loop_from} は手順の範囲外（0〜{n - 1}）")
        loop_note = (f"--loop-from で指定（0 始まりで {loop_from}）。"
                     f"{n - loop_from} 手順を繰り返す。自動なら {auto} 番目から")
        loop_warn = ([] if poses[-1]["can"] != poses[loop_from]["can"] else
                     [f"継ぎ目で {poses[loop_from]['can'] + 1}番 が続く"
                      f"（{n} 番目の手順が同じ缶で 0 点になる）"])
    warn = loop_warn + warn
    seam = seam_of(poses, loop_from)      # 最後の手順のあと、繰り返しの手順へ移るときのずれ

    via = sum(1 for p in poses if len(p["ends"]) > 1)
    maxp = max(len(p["ends"]) for p in poses)
    via_note = ("スタートから止まった姿勢まで、1 手順 1 姿勢（まっすぐ）" if via == 0 else
                f"折れ線の手順が {via} 個ある（{len(poses)} 手順のうち）。1 手順の姿勢はいちばん多い所で "
                f"{maxp} 個")
    name = args.name or f"作戦{args.strategy}"
    title = args.title or f"作戦 {args.strategy} の手順表"
    out = Path(args.out) if args.out else HERE.parent / "firmware" / "strategy_07_alternate" / "plan.h"
    ctx = dict(title=title, key=args.strategy, keyname=name, name=name,
               results=results.relative_to(REPO).as_posix() if results.is_relative_to(REPO) else str(results),
               config=cfg_path.relative_to(REPO).as_posix() if cfg_path.is_relative_to(REPO) else str(cfg_path),
               sx=geo.start[0], sy=geo.start[1], sh=geo.start[2],
               via_note=via_note, loop_note=loop_note)

    print(f"results  : {results}")
    print(f"config   : {cfg_path}")
    npose = sum(len(p["ends"]) for p in poses)
    dist = {}
    for p in poses:
        dist[len(p["ends"])] = dist.get(len(p["ends"]), 0) + 1
    print(f"作戦キー : {args.strategy}（{len(poses)} 手順、姿勢 {npose} 個: " +
          "、".join(f"{k} 姿勢 {v} 手順" for k, v in sorted(dist.items())) + "）")
    print(f"繰り返し : 0 始まりで {loop_from}（{loop_from + 1} 個目）から（{loop_note}）")
    print(f"継ぎ目   : 位置 {seam[0]:.2f} cm、向き {seam[1]:.1f}° のずれ")
    if score_row:
        print(f"解析計算 : {score_row['score']} 点、完了 {score_row['n']} 回、"
              f"12個そろう {score_row['t12']:.1f} s、後ろで取る {score_row['rear']} 回")
    for w in warn:
        print("警告:", w)
    if args.strict and warn:
        print("--strict なので plan.h を書かない")
        return 1

    if args.sketch_dir:
        dst = copy_sketch(args.sketch_dir, args.engine)
        print(f"エンジン : {dst}")
        out = Path(args.sketch_dir) / "plan.h"
    write_plan(out, poses, loop_from, ctx, geo.cans)
    print(f"plan.h   : {out}（手順 {len(poses)} 個、姿勢 {npose} 個）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
