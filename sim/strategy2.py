"""作戦の比べ合わせ（解析計算、2026-12-15）

ファームウェアを動かすシミュレーター（run.py）とは別に、作戦ごとの3分間の点数をプログラムだけで計算する。

- 動きの時間は、robot_main.ino Rev.0.2 のモータ制御（10ms ごとに PWM を 20 ずつ、PWM_MIN から動き出し、
  旋回は目標の 25° 手前で遅く、直進は残り 6cm で遅く、終わりに SETTLE 80ms）を 10ms 刻みでなぞって出す。
- 車体の当たり判定（前 15.0・後ろ 14.5・幅 9.2cm の板 + 左右のタイヤ。実測 12-16）を、旋回と直進の途中で 3°・1cm ごとに調べ、
  缶と 1cm、テープと 0.5cm のすき間を守れない道は使わない（班共有資料の条件）。
- 「自由」の作戦は、缶ごとに止まる位置（方向・横ずれ・前後どちらで取るか・寄る距離）を候補から選び、
  動的計画法で順番どおりに取るときの時間がいちばん短くなる組み合わせを探す。
- 前提値は config/strategy2.yaml（ファームウェアの定数と計算の設定）と config/default.yaml（車体・缶・速さの表）。

使い方:  cd sim && python strategy2.py            （結果を ../作戦/00_作戦比較/結果/<日付>_解析計算/ に書く）
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import math
from contextlib import contextmanager
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parent


# ---------------------------------------------------------------- 設定
def _read(name: str):
    p = HERE / "config" / name
    if not p.exists():               # --config config/xxx.yaml のように config/ を付けて渡されたとき
        p = HERE / name
    if not p.exists():
        raise SystemExit(f"設定ファイルがありません: {name}（sim/config/ に置いてください）")
    return yaml.safe_load(p.read_text(encoding="utf-8"))


def _merge(a: dict, b: dict):
    """b で a を上書きする（辞書は中まで重ね、リストは b で置き換える）"""
    out = dict(a)
    for k, v in b.items():
        out[k] = _merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def _flatten(name: str, done: set):
    """設定ファイルを、継承（base: / extends:）の根から順に並べる。同じファイルは1回だけ。
    根（default.yaml）がいちばん弱く、並びのあとのファイルほど強い。
    base: は1つでも並びでもよい。"""
    if name in done:
        return []
    d = _read(name)
    done.add(name)                       # 循環を止めるため、たどる前に印を付ける
    out = []
    for nm in ([d["base"]] if isinstance(d.get("base"), str) else d.get("base", [])):
        out += _flatten(nm, done)
    if d.get("extends"):
        out += _flatten(d["extends"], done)
    return out + [d]


def _resolve(name: str):
    """base: と extends: を根から順に重ねた設定"""
    out = {}
    for d in _flatten(name, set()):
        out = _merge(out, d)
    return out


def load_config(name: str = "strategy2.yaml"):
    """作戦の設定（CFG）と、共通の前提値（BASE）。BASE は base: をたどって重ねたもの"""
    name = name.replace("config/", "", 1) if name.startswith("config/") else name
    return _read(name), _resolve(name)


def _sign(v):
    return 1 if v > 0 else (-1 if v < 0 else 0)


def _interior(c, size, margin):
    """壁から margin 以内なら内側の向き（+1 / -1）、そうでなければ 0"""
    if margin < c < size - margin:
        return 0
    return 1 if c < size / 2 else -1


def waypoints_from_cans(reach):
    """経由点（缶の手前で寄る点）。docs/FIELD.md 第2章の決め方を、缶の座標から計算する。
    缶から内側へ斜め45°・reach cm。角の缶は内側へ斜め、縁の途中の缶は来る側（前の缶の側）へ斜め。
    1番（最初の缶）だけは缶の真内側へ reach cm（FIELD.md「1番だけは缶の真左27cm」）"""
    out = []
    for k in range(NCAN):
        cx, cy = CANS[k]
        ix, iy = _interior(cx, FIELD_W, MARGIN), _interior(cy, FIELD_H, MARGIN)
        if k == 0:
            tx, ty = (ix or -1), 0
        elif ix and iy:
            tx, ty = ix, iy
        elif ix:
            tx, ty = ix, _sign(CANS[k - 1][1] - cy)
        elif iy:
            tx, ty = _sign(CANS[k - 1][0] - cx), iy
        else:
            tx, ty = _sign(CANS[k - 1][0] - cx), _sign(CANS[k - 1][1] - cy)
        if tx == 0 and ty == 0:
            tx, ty = FIELD_W / 2 - cx, FIELD_H / 2 - cy
        n = math.hypot(tx, ty)
        out.append((cx + reach * tx / n, cy + reach * ty / n))
    return np.array(out, dtype=float)


CFG: dict = {}
BASE: dict = {}
SET: dict = {}      # 作戦の設定（base を重ねたもの）。定数はここから読む

# 実測の設定（strategy2_measured.yaml）にだけ書いてある値の既定値。
# 12-15 の計算と同じ値にしてあるので、strategy2.yaml でも同じ結果になる。
PLANNER_DEFAULTS = dict(
    wall_margin_cm=15.0,     # 壁から何cm以内を「壁側の缶」とみなすか（車体の長さの半分ほど）
    waypoint_reach_cm=27.0,  # 経由点の缶からの距離【資料】docs/FIELD.md 第2章
    shuttle_min_cm=34.0, shuttle_max_cm=80.0,   # 往復に使う2個の組の距離
    diag_min_cm=50.0, diag_max_cm=60.0,         # 斜めの往復（作戦14）の距離
    cross_min_cm=50.0, cross_tol_cm=1.0,        # 向かい合う長辺の2個（作戦13）
    rear_new_reach_cm=60.0,                     # 作戦3 で、まだ取っていない缶を後ろに探す距離
)
FIRMWARE_DEFAULTS = dict(stop_ms=2200.0)        # 【資料】STOP_MS（complete_ms のうち SETTLE の手前まで）


def configure(name: str | None = None, beam: float | None = None):
    """設定ファイルを読んで、下の定数を入れ直す（--config / --beam 用）。import の最後にも1回呼ぶ"""
    global CFG, BASE, SET, FW, FIELD_W, FIELD_H, CANS, NCAN, ROB, CAN_R, CIRCLE_R
    global PHOTO, PHOTO_FWD, PHOTO_RIGHT, PHOTO_FRONT, PHOTO_REAR, PHOTO_SIDE
    global HL_F, HL_R, HW, TIRE_HA, TIRE_HL, TIRE_C, SHAPES
    global CLR_CAN, CLR_WALL, CLR_REPEAT, SONAR_A_F, SONAR_A_B, SONAR_BEAM, MARGIN, WP, START
    global _SA, _SL, _HA3, _HL3, _CX, _CY, _KA, _KL, _VIA, LOOP
    CFG, BASE = load_config(name) if name else load_config()
    SET = _merge(BASE, CFG)                     # 作戦の設定が base を上書きする
    if beam is not None:                        # --beam: 距離センサのビームの半角を差し替える
        SET = _merge(SET, {"sonar": {"beam_half_deg": float(beam)}})
    FW = SET["firmware"]
    if not isinstance(FW, dict):
        raise SystemExit(f"{name or 'strategy2.yaml'}: firmware:（タイミングの定数）がありません。"
                         "base: に strategy2.yaml か strategy2_measured.yaml を入れてください")
    FW = dict(FW, **{k: FW.get(k, v) for k, v in FIRMWARE_DEFAULTS.items()})
    SET["firmware"] = FW
    SET["planner"] = dict(SET["planner"], **{k: SET["planner"].get(k, v) for k, v in PLANNER_DEFAULTS.items()})
    FIELD_W = SET["field"]["w"]
    FIELD_H = SET["field"]["h"]
    CANS = np.array(list(zip(SET["cans"]["x"], SET["cans"]["y"])), dtype=float)
    NCAN = len(CANS)
    ROB = SET["robot"]
    CAN_R = ROB["can_r_cm"]
    CIRCLE_R = ROB["circle_r_cm"]
    PHOTO = SET["photo"]["sensors"]                   # 4 個（PF1, PF2, PB1, PB2 の順）
    PHOTO_FRONT = [s for s in PHOTO if s["forward_cm"] > 0]     # 前の 2 個（PF1, PF2）
    PHOTO_REAR = [s for s in PHOTO if s["forward_cm"] < 0]      # 後ろの 2 個（PB1, PB2）
    PHOTO_FWD = [s["forward_cm"] for s in PHOTO_FRONT]          # 前の 2 個の前後の位置【実測 12-16】13.3
    PHOTO_RIGHT = [s["right_cm"] for s in PHOTO_FRONT]          # 前の 2 個の左右の位置（-3.03 と +4.10）
    # 前で取るとき／後ろで取るときの（回転の中心からフォトセンサまでの距離, 左右の位置の並び）
    # 後ろは前と左右が入れ替わる（前 -3.03/+4.10、後ろ -4.10/+3.03）【実測 12-16】
    PHOTO_SIDE = {1: (PHOTO_FRONT[0]["forward_cm"], [s["right_cm"] for s in PHOTO_FRONT]),
                  -1: (-PHOTO_REAR[0]["forward_cm"], [s["right_cm"] for s in PHOTO_REAR])}
    # 車体の形は【実測 12-16】。前後で長さが違う
    HL_F = ROB["front_cm"]                            # 回転の中心から前の端まで
    HL_R = ROB["rear_cm"]                             # 回転の中心から後ろの端まで
    HW = ROB["body_width_cm"] / 2
    TIRE_HA = ROB["tire_len_cm"] / 2
    TIRE_HL = ROB["tire_width_cm"] / 2
    TIRE_C = ROB["tire_center_cm"] / 2                # タイヤの中心（左右）
    # 当たり判定の箱: (前後の中心, 左右の中心, 前後の半分, 左右の半分)
    SHAPES = np.array([
        [(HL_F - HL_R) / 2, 0.0, (HL_F + HL_R) / 2, HW],
        [0.0, TIRE_C, TIRE_HA, TIRE_HL],
        [0.0, -TIRE_C, TIRE_HA, TIRE_HL],
    ])
    CLR_CAN = SET["clearance"]["can_cm"]
    CLR_WALL = SET["clearance"]["wall_cm"]
    # 2 周目以降（1 周のあとの往復）だけ別のすき間にするときは clearance.repeat: に書く。
    #   書かなければ 1 周目と同じ（＝どの作戦の結果も変わらない）
    rep = SET["clearance"].get("repeat") or {}
    CLR_REPEAT = (float(rep.get("can_cm", CLR_CAN)), float(rep.get("wall_cm", CLR_WALL)))
    SONAR_A_F = FW["sonar_offset_front_cm"]   # 回転の中心から前の距離センサの面まで【実測 12-16】
    SONAR_A_B = FW["sonar_offset_back_cm"]    # 回転の中心から後ろの距離センサの面まで【実測 12-16】
    SONAR_BEAM = SET["sonar"]["beam_half_deg"]
    MARGIN = SET["planner"]["wall_margin_cm"]  # 壁から何cm以内を「壁側の缶」とみなすか
    WP = waypoints_from_cans(SET["planner"]["waypoint_reach_cm"])   # 経由点（FIELD.md 第2章）
    START = (float(SET["start"]["x"]), float(SET["start"]["y"]), float(SET["start"]["h"]))
    _SA = SHAPES[:, 0][None, :]
    _SL = SHAPES[:, 1][None, :]
    _HA3 = SHAPES[:, 2][None, :, None]
    _HL3 = SHAPES[:, 3][None, :, None]
    _CX = CANS[:, 0][None, None, :]
    _CY = CANS[:, 1][None, None, :]
    _KA = (np.array([-1, -1, 1, 1])[None, :] * SHAPES[:, 2][:, None])[None]   # (1,3,4)
    _KL = (np.array([-1, 1, -1, 1])[None, :] * SHAPES[:, 3][:, None])[None]
    LOOP = list(range(NCAN))        # 1→2→…12（0始まりの番号）
    _VIA = None                     # 経由点の候補はフィールドの大きさで決まるので作り直す
    _SEG_CACHE.clear()              # 道の計算の記憶も作り直す
    CFG = SET                       # 外から読むときも CFG[...] で全部の設定が見えるようにする


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def bearing(x0, y0, x1, y1):
    return math.degrees(math.atan2(x1 - x0, -(y1 - y0))) % 360.0


def fvec(h):
    r = math.radians(h)
    return math.sin(r), -math.cos(r)


# ---------------------------------------------------------------- 時間の模型（ファームウェアをなぞる）
class Timing:
    def __init__(self, table="firmware", scale=1.0, complete_ms=None, scan_scale=1.0):
        tab = BASE["physics"]["tables"][table]
        self.tp = [p for p, _ in tab]
        self.tv = [v * scale for _, v in tab]
        self.track = BASE["physics"]["track_cm"]
        self.dt = FW["tick_ms"] / 1000.0
        self.settle = FW["settle_ms"] / 1000.0
        self.complete = (complete_ms if complete_ms is not None else FW["complete_ms"]) / 1000.0
        half, step = FW["scan_half_deg"], FW["scan_step_deg"]
        n = 2 * half // step + 1
        move = (half * FW["servo_ms_per_deg"] + 40) / 1000.0
        self.scan = scan_scale * (2 * move + n * FW["ping_ms"] / 1000.0 + (n - 1) * FW["servo_step_ms"] / 1000.0)
        self.align = self.settle
        self._turn = lru_cache(maxsize=None)(self._turn_raw)
        self._drive = lru_cache(maxsize=None)(self._drive_raw)
        self._appr = lru_cache(maxsize=None)(self._approach_raw)
        self._tg = np.arange(0, 180.5, 0.5)
        self._tt = np.array([self.turn(a) for a in self._tg])
        self._dg = np.arange(0, 220.5, 0.5)
        self._df = np.array([self.drive(d) for d in self._dg])
        self._db = np.array([self.drive(d, True) for d in self._dg])

    def turn_v(self, deg):
        return np.interp(np.abs(deg), self._tg, self._tt)

    def drive_v(self, d, rev=False):
        return np.interp(d, self._dg, self._db if rev else self._df)

    def speed(self, pwm):
        a = abs(pwm)
        tp, tv = self.tp, self.tv
        if a <= tp[0]:
            return 0.0
        for i in range(1, len(tp)):
            if a <= tp[i]:
                r = (a - tp[i - 1]) / (tp[i] - tp[i - 1])
                return tv[i - 1] + r * (tv[i] - tv[i - 1])
        return tv[-1] * a / tp[-1]

    @staticmethod
    def step(cur, tgt):
        a = abs(cur)
        if a < FW["pwm_min"]:
            return min(tgt, FW["pwm_min"])
        if tgt > a:
            return min(tgt, a + FW["pwm_ramp"])
        return max(tgt, a - FW["pwm_ramp"])

    def _turn_raw(self, deg10):
        e = deg10 / 10.0
        if e <= FW["turn_tol_deg"]:
            return self.settle
        ang = t = 0.0
        cur = 0
        while e - ang > FW["turn_tol_deg"]:
            p = FW["pwm_turn"] if e - ang > FW["turn_slow_deg"] else FW["pwm_turn_slow"]
            cur = self.step(cur, p)
            ang += math.degrees(2 * self.speed(cur) / self.track) * self.dt
            t += self.dt
        return t + self.settle

    def turn(self, deg):
        return self._turn(int(round(abs(deg) * 10)))

    def _drive_raw(self, mm, pwm):
        d = mm / 10.0
        if d <= 0.3:
            return self.settle
        x = t = 0.0
        cur = 0
        while d - x > 0.3:
            p = min(pwm, FW["pwm_slow"]) if d - x < FW["drive_slow_rem_cm"] else pwm
            cur = self.step(cur, p)
            x += self.speed(cur) * self.dt
            t += self.dt
        return t + self.settle

    def drive(self, d, rev=False):
        return self._drive(int(round(d * 10)), FW["pwm_back"] if rev else FW["pwm_cruise"])

    def _approach_raw(self, start_mm, stop_mm, lead):
        """APPROACH: 先頭側の距離センサの読みで速さを決め、円を踏んだら止まる（止めた後の 0.2秒は COMPLETE に入る）。
        遠い缶（読み > FAR_CM、前で寄るとき）は RESCAN_CM で止まって測り直す。戻り値: (時間, 測り直しの回数)"""
        s, stop = start_mm / 10.0, stop_mm / 10.0
        far_pwm = FW["pwm_cruise"] if lead > 0 else FW["pwm_back"]
        read = lambda c: c - (SONAR_A_F if lead > 0 else SONAR_A_B) - CAN_R
        t = 0.0
        rescans = 0
        x = s
        cur = 0
        apfar = read(s) > FW["far_cm"] and lead > 0
        while x > stop:
            if apfar and read(x) <= FW["rescan_cm"]:
                t += self.scan + self.align   # FRONT_SCAN → ALIGN
                rescans += 1
                apfar = False
                cur = 0
            p = far_pwm if read(x) - FW["done_cm"] > FW["slow_zone_cm"] else FW["pwm_slow"]
            cur = self.step(cur, p)
            x -= self.speed(cur) * self.dt
            t += self.dt
        return t, rescans

    def approach(self, start, stop, lead):
        return self._appr(int(round(start * 10)), int(round(stop * 10)), lead)[0]


# ---------------------------------------------------------------- 当たり判定
def poses_clearance(px, py, ph):
    """姿勢の列（numpy 配列）について、(缶とのすき間の最小, テープとのすき間の最小) を返す"""
    r = np.radians(ph)
    fx, fy = np.sin(r)[:, None], -np.cos(r)[:, None]          # (N,1)
    rx, ry = -fy, fx
    cx = px[:, None] + _SA * fx + _SL * rx                    # (N,3) 箱の中心
    cy = py[:, None] + _SA * fy + _SL * ry
    qx = _CX - cx[:, :, None]                                 # (N,3,12)
    qy = _CY - cy[:, :, None]
    qa = np.abs(qx * fx[:, :, None] + qy * fy[:, :, None]) - _HA3
    ql = np.abs(qx * rx[:, :, None] + qy * ry[:, :, None]) - _HL3
    can_min = float((np.hypot(np.maximum(qa, 0), np.maximum(ql, 0))).min()) - CAN_R
    xx = cx[:, :, None] + _KA * fx[:, :, None] + _KL * rx[:, :, None]   # (N,3,4) 角
    yy = cy[:, :, None] + _KA * fy[:, :, None] + _KL * ry[:, :, None]
    wall_min = float(min(xx.min(), FIELD_W - xx.max(), yy.min(), FIELD_H - yy.max()))
    return can_min, wall_min


def rot_clear(x, y, h0, dh):
    return _rot_clear(round(x, 2), round(y, 2), round(h0 % 360, 2), round(dh, 2))


def drive_clear(x0, y0, x1, y1, h):
    return _drive_clear(round(x0, 2), round(y0, 2), round(x1, 2), round(y1, 2), round(h % 360, 2))


@lru_cache(maxsize=None)
def _rot_clear(x, y, h0, dh):
    n = max(2, int(abs(dh) / 3) + 2)
    hs = h0 + np.linspace(0, dh, n)
    return poses_clearance(np.full(n, x), np.full(n, y), hs)


@lru_cache(maxsize=None)
def _drive_clear(x0, y0, x1, y1, h):
    d = math.hypot(x1 - x0, y1 - y0)
    n = max(2, int(d) + 2)
    s = np.linspace(0, 1, n)
    return poses_clearance(x0 + s * (x1 - x0), y0 + s * (y1 - y0), np.full(n, h))


def ok(c):
    return c[0] >= CLR_CAN - 1e-9 and c[1] >= CLR_WALL - 1e-9


@contextmanager
def clearance(clr):
    """このブロックの中だけ、道の判定に使うすき間を差し替える（clr が None ならそのまま）。
    1 周目と往復で別のすき間を使う作戦（06）のため。道の計算の記憶はすき間ごとに分けて持つ"""
    global CLR_CAN, CLR_WALL
    old = (CLR_CAN, CLR_WALL)
    if clr is not None:
        CLR_CAN, CLR_WALL = float(clr[0]), float(clr[1])
    try:
        yield
    finally:
        CLR_CAN, CLR_WALL = old


# ---------------------------------------------------------------- 道の計画
@dataclass
class Leg:
    time: float
    moves: list            # [("turn", deg) | ("drive", cm, rev)]
    can_clear: float
    wall_clear: float
    end_h: float


_SEG_CACHE: dict = {}


def seg_plan(T: Timing, x0, y0, h0, x1, y1, h1):
    """(x0,y0,h0) から (x1,y1) へ回って直進し、h1 を向く（h1=None なら向きは自由）。前進・後退の速いほう"""
    key = (CLR_CAN, CLR_WALL,                     # すき間が違えば通る道も変わる
           id(T), round(x0, 2), round(y0, 2), round(h0 % 360, 2), round(x1, 2), round(y1, 2),
           None if h1 is None else round(h1 % 360, 2))
    if key not in _SEG_CACHE:
        _SEG_CACHE[key] = _seg_plan(T, x0, y0, h0, x1, y1, h1)
    return _SEG_CACHE[key]


def _seg_plan(T: Timing, x0, y0, h0, x1, y1, h1):
    d = math.hypot(x1 - x0, y1 - y0)
    best = None
    if d <= 0.3:
        dirs = [(None, False)]
    else:
        b = bearing(x0, y0, x1, y1)
        dirs = [(b, False), ((b + 180) % 360, True)]
    for hm, rev in dirs:
        moves, t = [], 0.0
        cmin, wmin = np.inf, np.inf
        hcur = h0
        if hm is not None:
            r1 = wrap180(hm - h0)
            if abs(r1) > FW["turn_tol_deg"]:
                c = rot_clear(x0, y0, h0, r1)
                if not ok(c):
                    continue
                cmin, wmin = min(cmin, c[0]), min(wmin, c[1])
                t += T.turn(r1)
                moves.append(("turn", r1))
            elif abs(r1) > 0.05:
                # TURN_TOL_DEG（2°）以下はファームウェアが回らない。計画はその向きで走ったものとして
                # 止まる位置を置いているので、moves にも向きだけ書く（時間は足さない）。
                # 書かないと moves を積分した終点が pre と d·sin(r1) だけ食い違う【2026-12-16 追加】
                moves.append(("turn", r1))
            hcur = hm
            c = drive_clear(x0, y0, x1, y1, hcur)
            if not ok(c):
                continue
            cmin, wmin = min(cmin, c[0]), min(wmin, c[1])
            t += T.drive(d, rev)
            moves.append(("drive", d, rev))
        if h1 is not None:
            r2 = wrap180(h1 - hcur)
            if abs(r2) > FW["turn_tol_deg"]:
                c = rot_clear(x1, y1, hcur, r2)
                if not ok(c):
                    continue
                cmin, wmin = min(cmin, c[0]), min(wmin, c[1])
                t += T.turn(r2)
                moves.append(("turn", r2))
            elif abs(r2) > 0.05:
                moves.append(("turn", r2))     # 上と同じ（2° 以下は時間を足さず、向きだけ残す）
            hcur = h1
        if best is None or t < best.time:
            best = Leg(t, moves, cmin, wmin, hcur)
    return best


_VIA = None


def via_points():
    global _VIA
    if _VIA is None:
        g = SET["planner"]["via_grid_cm"]
        pts = [(x, y) for x in np.arange(g, FIELD_W, g / 2) for y in np.arange(g, FIELD_H, g / 2)]
        _VIA = np.array(pts, dtype=float)
    return _VIA


def _join(a: Leg, b: Leg):
    return Leg(a.time + b.time, a.moves + b.moves, min(a.can_clear, b.can_clear),
               min(a.wall_clear, b.wall_clear), b.end_h)


def plan(T: Timing, p0, p1, via2=False):
    """姿勢 p0 から p1 へ。まっすぐ行けなければ経由点を1つ使う（via2 なら、それでもだめなとき2つ使う）"""
    leg = seg_plan(T, *p0, *p1)
    if leg is not None:
        return leg
    V = via_points()
    est = np.hypot(V[:, 0] - p0[0], V[:, 1] - p0[1]) + np.hypot(V[:, 0] - p1[0], V[:, 1] - p1[1])
    best = None
    for i in np.argsort(est)[: SET["planner"]["via_try"]]:
        vx, vy = V[i]
        a = seg_plan(T, p0[0], p0[1], p0[2], vx, vy, None)
        if a is None:
            continue
        b = seg_plan(T, vx, vy, a.end_h, *p1)
        if b is None:
            continue
        leg = _join(a, b)
        if best is None or leg.time < best.time:
            best = leg
    if best is not None or not via2:
        return best
    # 経由点2つ: p0 から出やすい点と、p1 に入りやすい点を組み合わせる
    k = SET["planner"]["via_try"]
    near0 = np.argsort(np.hypot(V[:, 0] - p0[0], V[:, 1] - p0[1]) + 0.3 * np.hypot(V[:, 0] - p1[0], V[:, 1] - p1[1]))
    near1 = np.argsort(np.hypot(V[:, 0] - p1[0], V[:, 1] - p1[1]) + 0.3 * np.hypot(V[:, 0] - p0[0], V[:, 1] - p0[1]))
    outs = []
    for i in near0[: 4 * k]:
        a = seg_plan(T, p0[0], p0[1], p0[2], *V[i], None)
        if a is not None:
            outs.append((i, a))
        if len(outs) >= k:
            break
    ins = []
    for j in near1[: 4 * k]:
        vx, vy = V[j]
        # 入る点では、p1 への向きで止まっている姿勢から逆にたどる（向きは直進の向きで決まる）
        for rev in (False, True):
            hm = bearing(vx, vy, p1[0], p1[1]) + (180 if rev else 0)
            b = seg_plan(T, vx, vy, hm, *p1)
            if b is not None:
                ins.append((j, hm % 360, b))
        if len(ins) >= k:
            break
    for i, a in outs:
        for j, hm, b in ins:
            m = seg_plan(T, *V[i], a.end_h, *V[j], hm)
            if m is None:
                continue
            leg = _join(_join(a, m), b)
            if best is None or leg.time < best.time:
                best = leg
    return best


# ---------------------------------------------------------------- 止まる位置（ゴール）
@dataclass(frozen=True)
class Goal:
    can: int
    lead: int          # +1 前で取る / -1 後ろで取る
    stop: tuple        # 止まる姿勢 (x, y, h)
    pre: tuple         # 測り直す姿勢 (x, y, h)
    lateral: float
    phi: float


def stop_dist(o, lead=1):
    """止まる距離（回転の中心から缶の中心までの前後の距離）。o は車体の中心線から缶の中心までの横ずれ（右が +）。
    前で取るときは前のフォトセンサ（左右 -3.03 と +4.10）、後ろで取るときは後ろの（-4.10 と +3.03）を使う。
    後ろで取るときは車体が缶に背を向けるので、缶の左右は前で取るときと裏返しになる（符号を反転する）"""
    fwd, rights = PHOTO_SIDE[1 if lead > 0 else -1]
    off = min(abs((o if lead > 0 else -o) - r) for r in rights)
    if off >= CIRCLE_R:
        return None
    return fwd + math.sqrt(CIRCLE_R ** 2 - off ** 2)


def sonar_sees(goal_pre, can, lead, beam=None):
    """測り直しの位置から、先頭側の距離センサで標的の缶がいちばん近くに見えるか（ほかの缶が手前でじゃましない）"""
    if beam is None:
        beam = SONAR_BEAM            # 実測のビームの半角（measured_20261216.yaml）
    x, y, h = goal_pre
    hs = h if lead > 0 else h + 180
    fx, fy = fvec(hs)
    a = SONAR_A_F if lead > 0 else SONAR_A_B
    sx, sy = x + a * fx, y + a * fy
    bt = bearing(sx, sy, *CANS[can])
    dt_ = math.hypot(*(CANS[can] - (sx, sy)))
    for j in range(NCAN):
        if j == can:
            continue
        bj = bearing(sx, sy, *CANS[j])
        dj = math.hypot(*(CANS[j] - (sx, sy)))
        if dj < dt_ and abs(wrap180(bj - bt)) < beam:
            return False
    return True


def align_turn(pre, can, lead):
    """測り直したあとの向き合わせ（ファームウェアの M_ALIGN）で回る角度 [度]。
    計画の止まる向きは缶の中心線に平行（横ずれ o だけ横）なので、測った缶を先頭側の軸の
    正面に捉え直すと、その分だけ余分に回る（横ずれ 4.6cm・缶まで 20.1cm なら 12.9°）。
    上限は設定 errors.align_deg【仮】（向き合わせは推定のずれでこれより大きくは回らない、と見る）。

    ファームウェアの alignAngle（サーボの位置から測った向き θ を atan2(r·sinθ, a + r·cosθ) で
    車体の回転に直す）と同じ値になる（缶が軸から横へ o、中心から先へ L なら atan(o / L)）。"""
    axis = pre[2] if lead > 0 else pre[2] + 180.0
    a = wrap180(bearing(pre[0], pre[1], *CANS[can]) - axis)
    cap = SET["errors"]["align_deg"]
    return max(-cap, min(cap, a))


def make_goals(can, leads=(1, -1), laterals=None, approaches=None, phis=None):
    laterals = SET["planner"]["lateral_cm"] if laterals is None else laterals
    approaches = SET["planner"]["approach_cm"] if approaches is None else approaches
    step = SET["planner"]["phi_step_deg"]
    phis = np.arange(0, 360, step) if phis is None else phis
    cx, cy = CANS[can]
    out = []
    for phi in phis:
        ux, uy = fvec(phi)                 # 缶から車体の中心への向き
        px_, py_ = math.cos(math.radians(phi)), math.sin(math.radians(phi))
        for o in laterals:
            for lead in leads:
                ds = stop_dist(o, lead)
                if ds is None:
                    continue
                h = (phi + 180) % 360 if lead > 0 else phi % 360
                for ap in approaches:
                    sx, sy = cx + ds * ux + o * px_, cy + ds * uy + o * py_
                    qx, qy = cx + (ds + ap) * ux + o * px_, cy + (ds + ap) * uy + o * py_
                    c = drive_clear(sx, sy, qx, qy, h)
                    if not ok(c):
                        continue
                    pre = (qx, qy, h)
                    # 測り直したあと、その場で向きを合わせる分も当たり判定に入れる
                    a = align_turn(pre, can, lead)
                    if abs(a) > 0.0:
                        c = rot_clear(qx, qy, h, a)
                        if not ok(c):
                            continue
                    if not sonar_sees(pre, can, lead):
                        continue
                    out.append(Goal(can, lead, (sx, sy, h), pre, o, float(phi)))
    return out


# ---------------------------------------------------------------- 1回の「取る」までの時間
@dataclass
class Step:
    can: int
    lead: int
    t_stop: float          # 止まった時刻
    leg: Leg | None
    backoff: float
    goal: Goal | None
    note: str = ""


def leg_to_goal(T: Timing, pose, lead_prev, goal: Goal, backoffs, stop_scan=False, scan_mult=1.0, via2=False):
    """直前の止まる姿勢から、次の缶で止まるまで（下がる → 移動 → 測り直し → 向き合わせ → 寄る）"""
    best = None
    for b in backoffs:
        x, y, h = pose
        tb = 0.0
        moves = []
        cmin = wmin = np.inf
        if b > 0 and lead_prev != 0:
            # 直前の缶から離れる向きへ b だけ動く。前で取った缶なら後ろへ（PWM_BACK）、
            # 後ろで取った缶なら前へ動く【2026-12-16 変更: 後ろで取ったあとも後退と書いていたため、
            # moves を積分した終点が pre と 10cm（往復で 20cm）食い違っていた】
            fx, fy = fvec(h)
            s = -lead_prev                     # 缶から離れる向き（+1 前 / -1 後ろ）
            rev = s < 0
            nx, ny = x + s * b * fx, y + s * b * fy
            c = drive_clear(x, y, nx, ny, h)
            if not ok(c):
                continue
            cmin, wmin = c
            tb = T.drive(b, rev=rev)           # 後ろへ動くときは PWM_BACK
            moves.append(("drive", b, rev))
            x, y = nx, ny
        leg = plan(T, (x, y, h), goal.pre, via2)
        if leg is None:
            continue
        # 停止中に次の缶を測れるのは、止まった姿勢のまま（回らずに）次の缶が先頭側の正面にあるときだけ。
        # 2° 以下の「向きだけ残した」旋回はファームウェアが回らないので、回ったことにしない
        turned = b > 0 or any(m[0] == "turn" and abs(m[1]) > FW["turn_tol_deg"] for m in leg.moves)
        scan = 0.0 if (stop_scan and not turned) else T.scan * scan_mult
        appr_len = math.hypot(goal.pre[0] - goal.stop[0], goal.pre[1] - goal.stop[1])
        ds = stop_dist(goal.lateral, goal.lead)
        d0 = ds + appr_len
        # 向き合わせ（M_ALIGN）は、その場で缶の側へ a だけ回ってから寄る（回る時間も入れる）
        t = tb + leg.time + scan + T.align + T.turn(abs(align_turn(goal.pre, goal.can, goal.lead))) + \
            T.approach(d0, ds, goal.lead)
        if best is None or t < best[0]:
            best = (t, b, Leg(leg.time + tb, moves + leg.moves, min(cmin, leg.can_clear),
                              min(wmin, leg.wall_clear), leg.end_h))
    return best


class DPPlanner:
    """缶の順番を決めたうえで、缶ごとの止まる位置を動的計画法で選ぶ"""

    def __init__(self, T: Timing, goal_kw=None, backoffs=(0.0, 2.0, 10.0), stop_scan=False, goal_filter=None,
                 scan_mult=1.0, via2=False, clearance=None, seam_clearance=None):
        self.T = T
        self.via2 = via2
        self.scan_mult = scan_mult
        self.goal_kw = goal_kw or {}
        self.backoffs = backoffs
        self.stop_scan = stop_scan
        self.goal_filter = goal_filter
        self.clearance = clearance              # この DP の道を判定するすき間（None なら設定のまま）
        self.seam_clearance = seam_clearance    # 継ぎ目（prev から最初の 1 手）だけ別のすき間で判定するとき
        self._goals = {}
        self._cost = {}

    def goals(self, can):
        if can not in self._goals:
            kw = dict(self.goal_kw)
            by_can = kw.pop("phis_by_can", None)
            if by_can is not None:
                kw["phis"] = by_can[can]
            g = make_goals(can, **kw)
            if self.goal_filter:
                g = [x for x in g if self.goal_filter(x)]
            self._goals[can] = g
        return self._goals[can]

    def cost(self, ga: Goal | None, gb: Goal, start_pose=None):
        key = (CLR_CAN, CLR_WALL, ga, gb) if ga is not None else (CLR_CAN, CLR_WALL, "start", gb)
        if key not in self._cost:
            if ga is None:
                r = leg_to_goal(self.T, start_pose, 0, gb, (0.0,), self.stop_scan, self.scan_mult, self.via2)
            else:
                r = leg_to_goal(self.T, ga.stop, ga.lead, gb, self.backoffs, self.stop_scan, self.scan_mult,
                                self.via2)
            self._cost[key] = r
        return self._cost[key]

    def lower_bounds(self, gas, gbs, start_pose):
        """当たり判定を省いた、まっすぐ行くときの時間（下限の目安）。行列 [len(gas), len(gbs)]"""
        T = self.T
        P = np.array([(ga.stop if ga is not None else start_pose) for ga in gas])
        Q = np.array([gb.pre for gb in gbs])
        dx = Q[None, :, 0] - P[:, None, 0]
        dy = Q[None, :, 1] - P[:, None, 1]
        d = np.hypot(dx, dy)
        b = np.degrees(np.arctan2(dx, -dy)) % 360
        best = np.full(d.shape, np.inf)
        for rev in (False, True):
            hm = (b + (180 if rev else 0)) % 360
            r1 = np.abs((hm - P[:, None, 2] + 180) % 360 - 180)
            r2 = np.abs((Q[None, :, 2] - hm + 180) % 360 - 180)
            t = T.turn_v(r1) + T.drive_v(d, rev) + T.turn_v(r2)
            best = np.minimum(best, t)
        # その場で回るだけ
        r0 = np.abs((Q[None, :, 2] - P[:, None, 2] + 180) % 360 - 180)
        best = np.where(d <= 0.3, T.turn_v(r0), best)
        fixed = np.array([T.align + T.turn(abs(align_turn(gb.pre, gb.can, gb.lead)))
                          + T.approach(stop_dist(gb.lateral, gb.lead) + math.hypot(gb.pre[0] - gb.stop[0],
                                                                                  gb.pre[1] - gb.stop[1]),
                                       stop_dist(gb.lateral, gb.lead), gb.lead) for gb in gbs])
        scan = 0.0 if self.stop_scan else T.scan * self.scan_mult
        return best + fixed[None, :] + scan

    def run(self, order, t0, start_pose=None, prev: Goal | None = None, horizon=None):
        """order の順に取る（道の判定はこの DP のすき間、継ぎ目は seam_clearance）"""
        with clearance(self.clearance):
            return self._run(order, t0, start_pose, prev, horizon)

    def _run(self, order, t0, start_pose=None, prev: Goal | None = None, horizon=None):
        """各段で、止まる位置ごとの最も早い時刻を持つ。horizon を超えたら打ち切る。
        下限の目安の小さい順に調べ、下限が今の最良を超えたら打ち切る（分枝限定）"""
        horizon = horizon if horizon is not None else SET["judge"]["duration_s"]
        start_pose = START if start_pose is None else start_pose
        T = self.T
        layers = []
        if prev is None:
            cur = {None: (t0 - T.complete, None, None)}  # 開始の「止まり」を仮に置く
        else:
            cur = {prev: (t0 - T.complete, None, None)}
        for k, can in enumerate(order):
            nxt = {}
            gas = list(cur.keys())
            tas = np.array([cur[g][0] for g in gas])
            gbs = self.goals(can)
            if not gbs:
                break   # すき間の条件を満たす止まる位置が1つも無い缶は取れない（そこで打ち切る）
            LB = self.lower_bounds(gas, gbs, start_pose) + tas[:, None] + T.complete
            for j, gb in enumerate(gbs):
                best = None
                for tries, i in enumerate(np.argsort(LB[:, j])):
                    if best is not None and LB[i, j] >= best[0] - 1e-9:
                        break
                    if best is None and tries >= SET["planner"]["max_tries"]:
                        break
                    ga = gas[i]
                    # 継ぎ目（1 周目の最後 → 往復の最初）は 1 周目側のすき間で判定する
                    seam = self.seam_clearance if (k == 0 and prev is not None) else None
                    with clearance(seam):
                        r = self.cost(ga, gb, start_pose)
                    if r is None:
                        continue
                    t = tas[i] + T.complete + r[0]
                    if best is None or t < best[0]:
                        best = (t, ga, r)
                if best is not None:
                    nxt[gb] = best
            # 同じ段で、ほかより明らかに遅い止まり方は捨てる（次の段の下限計算を軽くする）
            if nxt:
                tmin = min(v[0] for v in nxt.values())
                nxt = {g: v for g, v in nxt.items() if v[0] <= tmin + 6.0}
            if not nxt:
                break
            layers.append(nxt)
            cur = nxt
            if min(v[0] for v in nxt.values()) > horizon:
                break
        # いちばん多く取れて、最後が早い道をたどる
        steps = []
        if not layers:
            return steps
        last = min(layers[-1].items(), key=lambda kv: kv[1][0])
        g, (t, ga, r) = last
        for k in range(len(layers) - 1, -1, -1):
            t, ga, r = layers[k][g]
            steps.append(Step(g.can, g.lead, t, r[2], r[1], g))
            g = ga
        steps.reverse()
        return steps


# ---------------------------------------------------------------- 今のファームウェアの動き（01・作戦5・作戦3）
def legacy_run(T: Timing, rear=None, t0=None, horizon=None):
    """robot_main.ino Rev.0.2 の状態遷移をそのまま時間に直す。
    rear: None（後ろで取らない）/ dict(half=20, read=20)（作戦5: 直前の缶以外で、真後ろ±half°・読み read cm 以内）
          new_half / new_read を足すと、まだ取っていない缶はその範囲まで後ろで取る（作戦3）"""
    horizon = horizon if horizon is not None else SET["judge"]["duration_s"]
    t = ((FW["start_delay_ms"] + FW["setup_delay_ms"]) / 1000.0) if t0 is None else t0
    x, y, h = START
    steps = []
    last = -1
    lead = 0
    target = 0
    taken = set()
    breakdown = {}

    def add(k, v):
        breakdown[k] = breakdown.get(k, 0.0) + v

    def stopdist():
        return stop_dist(0.0)

    first = True
    rear_done_for = None
    while t < horizon:
        moves = []
        cmin = wmin = np.inf
        if not first:
            # BACKOFF
            fx, fy = fvec(h)
            nx, ny = x - lead * FW["backoff_cm"] * fx, y - lead * FW["backoff_cm"] * fy
            c = drive_clear(x, y, nx, ny, h)
            cmin, wmin = min(cmin, c[0]), min(wmin, c[1])
            dtb = T.drive(FW["backoff_cm"], rev=True)
            add("BACKOFF", dtb)
            t += dtb
            x, y = nx, ny
            # GOTO_TURN / GOTO_DRIVE
            wx, wy = WP[target]
            if math.hypot(wx - x, wy - y) >= 3:
                b = bearing(x, y, wx, wy)
                e = wrap180(b - h)
                rev = abs(e) > 90
                hm = b if not rev else (b + 180) % 360
                r1 = wrap180(hm - h)
                c = rot_clear(x, y, h, r1)
                cmin, wmin = min(cmin, c[0]), min(wmin, c[1])
                d1 = T.turn(r1)
                add("GOTO_TURN", d1)
                d = math.hypot(wx - x, wy - y)
                c = drive_clear(x, y, wx, wy, hm)
                cmin, wmin = min(cmin, c[0]), min(wmin, c[1])
                d2 = T.drive(d, rev)
                add("GOTO_DRIVE", d2)
                t += d1 + d2
                moves += [("turn", r1), ("drive", d, rev)]
                x, y, h = wx, wy, hm
        # FACE
        hb = bearing(x, y, *CANS[target])
        r = wrap180(hb - h)
        c = rot_clear(x, y, h, r)
        cmin, wmin = min(cmin, c[0]), min(wmin, c[1])
        d = T.turn(r)
        add("FACE", d)
        t += d
        moves.append(("turn", r))
        h = hb
        grab, glead = target, +1
        if rear is not None and last >= 0:
            d = T.scan
            add("REAR_SCAN", d)
            t += d
            best = None
            for j in range(NCAN):
                if j == last or j == target:
                    continue
                sx, sy = x - SONAR_A_B * fvec(h)[0], y - SONAR_A_B * fvec(h)[1]
                bj = bearing(sx, sy, *CANS[j])
                ang = wrap180(bj - (h + 180))
                rd = math.hypot(*(CANS[j] - (sx, sy))) - CAN_R
                near = abs(ang) <= rear["half"] and rd <= rear["read"]
                far_new = (j not in taken and "new_half" in rear
                           and abs(ang) <= rear["new_half"] and rd <= rear["new_read"])
                if near or far_new:
                    # 後ろへ下がる道が缶・テープとぶつからないこと
                    hn = (bj + 180) % 360
                    dd = math.hypot(*(CANS[j] - (x, y))) - stop_dist(0.0)
                    fx_, fy_ = fvec(hn)
                    if not ok(rot_clear(x, y, h, wrap180(hn - h))) or \
                            not ok(drive_clear(x, y, x - dd * fx_, y - dd * fy_, hn)):
                        continue
                    if best is None or rd < best[1]:
                        best = (j, rd)
            if best is not None:
                grab, glead = best[0], -1
        if glead > 0:
            d = T.scan
            add("FRONT_SCAN", d)
            t += d
        # ALIGN
        hc = bearing(x, y, *CANS[grab])
        hn = hc if glead > 0 else (hc + 180) % 360
        r = wrap180(hn - h)
        c = rot_clear(x, y, h, r)
        cmin, wmin = min(cmin, c[0]), min(wmin, c[1])
        d = T.turn(r)
        add("ALIGN", d)
        t += d
        h = hn
        # APPROACH
        dc = math.hypot(*(CANS[grab] - (x, y)))
        ds = stopdist()
        d = T.approach(dc, ds, glead)
        add("APPROACH", d)
        fx, fy = fvec(h)
        nx, ny = x + glead * (dc - ds) * fx, y + glead * (dc - ds) * fy
        c = drive_clear(x, y, nx, ny, h)
        cmin, wmin = min(cmin, c[0]), min(wmin, c[1])
        t += d
        x, y = nx, ny
        steps.append(Step(grab, glead, t, Leg(0, moves, cmin, wmin, h), FW["backoff_cm"], None,
                          "後ろ" if glead < 0 else ""))
        add("COMPLETE", T.complete)
        t += T.complete
        taken.add(grab)
        last = grab
        lead = glead
        first = False
        if glead > 0:
            target = (grab + 1) % NCAN
    return steps, breakdown


# ---------------------------------------------------------------- 点数
def score(steps, horizon=None, hold=None):
    J = SET["judge"]
    horizon = horizon if horizon is not None else J["duration_s"]
    hold = hold if hold is not None else J["hold_s"]
    settle = (FW["complete_ms"] - FW["stop_ms"]) / 1000.0      # STOP_MS のあと SETTLE してから数える
    seen = set()
    last = None
    pts = n = 0
    t12 = None
    for s in steps:
        if s.t_stop + settle + hold > horizon:
            break
        if s.can == last:
            continue
        n += 1
        if s.can not in seen:
            seen.add(s.can)
            pts += J["score_new"]
            if len(seen) == NCAN:
                t12 = s.t_stop
        else:
            pts += J["score_repeat"]
        last = s.can
    return pts, n, len(seen), t12


def robustness(steps):
    """各移動のすき間と、速さ・旋回のずれ e に対する位置のずれの目安から、許せる e [%] を出す。
    ずれは最悪の向きにそろうとし、移動の終わりでのずれ = Σ d_j·(e + e·Σ|θ|) を、移動中の最小のすき間と比べる"""
    emax = np.inf
    worst = None
    min_can = min_wall = np.inf
    rot_total = drive_total = rev_total = 0.0
    for s in steps:
        if s.leg is None:
            continue
        min_can = min(min_can, s.leg.can_clear)
        min_wall = min(min_wall, s.leg.wall_clear)
        th = 0.0
        err = 0.0
        for m in s.leg.moves:
            if m[0] == "turn":
                th += math.radians(abs(m[1]))
                rot_total += abs(m[1])
            else:
                err += m[1] * (1 + th)
                drive_total += m[1]
                if m[2]:
                    rev_total += m[1]
        clr = min(s.leg.can_clear, s.leg.wall_clear)
        if err > 1e-6:
            e = clr / err
            if e < emax:
                emax, worst = e, s
    return dict(e_allow=emax, min_can=min_can, min_wall=min_wall,
                rot_total=rot_total, drive_total=drive_total, rev_total=rev_total,
                worst_can=None if worst is None else worst.can + 1)


# ---------------------------------------------------------------- 作戦
def loop_order(n_loops=5):
    return LOOP * n_loops


def shuttle_pairs():
    """往復に使う2個の組（缶の中心の距離。範囲は config の planner.shuttle_min_cm / shuttle_max_cm）"""
    lo, hi = SET["planner"]["shuttle_min_cm"], SET["planner"]["shuttle_max_cm"]
    out = []
    for i in range(NCAN):
        for j in range(i + 1, NCAN):
            d = float(np.hypot(*(CANS[i] - CANS[j])))
            if lo <= d <= hi:
                out.append((i, j, d))
    return out


def cross_pairs():
    """向かい合う長辺の2個（x がそろっていて、y が cross_min_cm 以上離れた組）。作戦13 用"""
    P = SET["planner"]
    lo, tol = P["cross_min_cm"], P["cross_tol_cm"]
    out = []
    for i in range(NCAN):
        for j in range(i + 1, NCAN):
            d = float(np.hypot(*(CANS[i] - CANS[j])))
            if abs(CANS[i][0] - CANS[j][0]) <= tol and d >= lo:
                out.append((i, j, d))
    return out


@dataclass
class Result:
    key: str
    name: str
    group: str
    steps: list
    note: str = ""
    extra: dict = field(default_factory=dict)


def legacy_as_goal(step: Step):
    """legacy_run の最後の止まり方を Goal に直す（往復の DP につなぐため）"""
    can = step.can
    ds = stop_dist(0.0)
    # 止まった姿勢: 缶から経由点の方向に ds
    if step.lead > 0:
        b = bearing(*CANS[can], *WP[can])
    else:
        b = step.leg.end_h
    ux, uy = fvec(b)
    x, y = CANS[can][0] + ds * ux, CANS[can][1] + ds * uy
    h = (b + 180) % 360 if step.lead > 0 else b
    return Goal(can, step.lead, (x, y, h), (x, y, h), 0.0, b)


def best_shuttle(T, prefix_steps, prev_goal, dp_sh: DPPlanner, pairs):
    """1周のあとの往復に使う組を選ぶ。(段の列, 組, 成り立たない理由) を返す。
    1周が無い、どの組でも1個も取れない（すき間が足りない）ときは、落ちずに 1周だけと理由を返す。"""
    if not prefix_steps or prev_goal is None:
        return list(prefix_steps), None, "1周が成り立たず、往復に進めない"
    best = None
    t0 = prefix_steps[-1].t_stop + T.complete
    for a, b, d in pairs:
        for p, q in ((a, b), (b, a)):
            if prev_goal.can == p:
                continue
            sh = dp_sh.run([p, q] * 40, t0, prev=prev_goal)
            if not sh:          # その組では1個も取れない（止まる位置が作れない）
                continue
            st = prefix_steps + sh
            sc = score(st)
            # 同じ点なら、往復の最初の完了が早い組（1周の終わりから近い組）を選ぶ
            key = (sc[0], -sh[0].t_stop)
            if best is None or key > best[0]:
                best = (key, st, (p, q, d))
    if best is None:
        return list(prefix_steps), None, "成り立つ往復の組が無い（缶とのすき間が足りない）"
    return best[1], best[2], ""


def run_all(T: Timing, quick=False):
    t0 = (FW["start_delay_ms"] + FW["setup_delay_ms"]) / 1000.0
    # 1 周目と往復（2 周目以降）で別のすき間を使う作戦（06）のため、往復を計算する DP には
    # 設定 clearance.repeat: のすき間を渡し、継ぎ目（1 周の最後 → 往復の最初）だけは
    # 1 周目側（clearance.can_cm / wall_cm）で判定させる。
    #   repeat: を書いていない設定では 1 周目と同じ値なので、結果は今までと同じ。
    REP = dict(clearance=CLR_REPEAT, seam_clearance=(CLR_CAN, CLR_WALL))
    res = []

    # --- 班の資料の作戦（ギア 114.7:1 で計算し直し）
    s7, bd7 = legacy_run(T, rear=None)
    res.append(Result("7", "作戦7（=01）外周を前だけで回る（今のファームウェア）", "外周", s7, extra=dict(breakdown=bd7)))
    s5, bd5 = legacy_run(T, rear=dict(half=20, read=FW["rear_grab_cm"]))
    res.append(Result("5", "作戦5 外周 + 真後ろが近いときだけ後ろ", "外周", s5, extra=dict(breakdown=bd5)))

    # 作戦6: 毎回、前と後ろのどちらで取るかを選ぶ（両側を見回す）。止まり方は今のファームウェアと同じ型（真っすぐ寄る・10cm下がる）
    dp6 = DPPlanner(T, goal_kw=dict(laterals=[0.0], approaches=[8.0]), backoffs=(10.0,), scan_mult=2.0)
    s6 = dp6.run(loop_order(), t0)
    res.append(Result("6", "作戦6 前後を毎回自分で選ぶ（両側を見回す）", "外周", s6))

    # 作戦1・2・4: 1周（今のファームウェア）→ 往復
    adj = [(i, (i + 1) % NCAN, float(np.hypot(*(CANS[i] - CANS[(i + 1) % NCAN])))) for i in range(NCAN)]
    g7 = legacy_as_goal(s7[NCAN - 1]) if s7 else None
    pre7 = s7[:NCAN]
    # 作戦1: 隣の2個を前だけで往復。止まり方は壁に直角、10cm下がって壁と平行に移る
    dp1 = DPPlanner(T, goal_kw=dict(leads=(1,), laterals=[0.0], approaches=[8.0]), backoffs=(10.0,),
                    goal_filter=lambda g: _perpendicular(g), **REP)
    st, pr, nt = best_shuttle(T, pre7, g7, dp1, adj)
    res.append(Result("1", "作戦1 一周 → 隣の2個を平行に往復（前だけ）", "往復", st, note=nt,
                      extra=dict(pair=pr)))
    # 作戦2: V字。2個の間の頂点から斜め45°で寄る
    dp2 = DPPlanner(T, goal_kw=dict(leads=(1,), laterals=[0.0], approaches=[8.0]), backoffs=(10.0,),
                    goal_filter=lambda g: _diagonal(g), **REP)
    st, pr, nt = best_shuttle(T, pre7, g7, dp2, adj)
    res.append(Result("2", "作戦2 一周 → V字で往復（前だけ・斜め45°）", "往復", st, note=nt,
                      extra=dict(pair=pr)))
    # 作戦3: 遠くの新しい缶も後ろで取る（±90°・中心60cm）→ 往復（前と後ろ、車体の軸上）
    s3, _ = legacy_run(T, rear=dict(half=FW["scan_half_deg"], read=FW["rear_grab_cm"], new_half=90,
                                    new_read=SET["planner"]["rear_new_reach_cm"] - SONAR_A_B - CAN_R))
    k12 = _first_all(s3)
    dp34 = DPPlanner(T, goal_kw=dict(laterals=[0.0], approaches=[8.0]), backoffs=(0.0, 10.0), **REP)
    if k12 is not None:
        st, pr, nt = best_shuttle(T, s3[:k12 + 1], legacy_as_goal(s3[k12]), dp34, shuttle_pairs())
        res.append(Result("3", "作戦3 前+後ろ（遠くの新しい缶も後ろ）→ 往復", "往復", st, note=nt,
                          extra=dict(pair=pr)))
    # 作戦4: 作戦5の1周 → 前と後ろで往復
    k12 = _first_all(s5)
    if k12 is None:
        res.append(Result("4", "作戦4 作戦5の1周 → 隣の2個を前と後ろで往復", "往復", s5,
                          note="1周で12個そろわず、往復に進めない"))
    else:
        st, pr, nt = best_shuttle(T, s5[:k12 + 1], legacy_as_goal(s5[k12]), dp34, adj)
        res.append(Result("4", "作戦4 作戦5の1周 → 隣の2個を前と後ろで往復", "往復", st, note=nt,
                          extra=dict(pair=pr)))

    # --- 新しい作戦
    # 8: 外周直結（前だけ、止まる位置を自由に、下がる距離 0/2/10 から選ぶ）
    dp8 = DPPlanner(T, goal_kw=dict(leads=(1,), laterals=[0.0]))
    s8 = dp8.run(loop_order(), t0)
    res.append(Result("8", "外周直結（前だけ。止まる位置と下がる距離を選び、経由点を省く）", "外周", s8))
    # 9: 外周・前後自由（止まる位置・横ずれ・前後を自由に）= 背中合わせを含む最適な外周
    dp9 = DPPlanner(T)
    s9 = dp9.run(loop_order(), t0)
    res.append(Result("9", "外周・前後自由（背中合わせ込みの最適な外周）", "外周", s9))
    # 10: 外周・前後交互（奇数番を前、偶数番を後ろで取る。止まる位置は自由）
    dp10 = DPPlanner(T, goal_filter=lambda g: g.lead == (1 if g.can % 2 == 0 else -1))
    s10 = dp10.run(loop_order(), t0)
    res.append(Result("10", "外周・前後交互（奇数番は前、偶数番は後ろで取る）", "外周", s10))
    # 10p: ポケット外周。(1,2)(3,4)…の2個の間に入り、奇数番を前で取ったら、そのまま下がって偶数番を後ろで取る
    phis = {}
    for i in range(NCAN):
        j = i + 1 if i % 2 == 0 else i - 1
        phis[i] = [bearing(*CANS[i], *CANS[j])]
    dp10p = DPPlanner(T, goal_kw=dict(phis_by_can=phis), via2=True,
                      goal_filter=lambda g: g.lead == (1 if g.can % 2 == 0 else -1))
    s10p = dp10p.run(loop_order(), t0)
    res.append(Result("10p", "ポケット外周（隣の2個の間に入って前後で取り、次の間へ）", "外周", s10p))
    # 11: 外周・前だけ・ふつうの止まり方（横ずれなし）で、経由点だけ省く（9 の横ずれの効き目を見る）
    dp11 = DPPlanner(T, goal_kw=dict(laterals=[0.0]))
    s11 = dp11.run(loop_order(), t0)
    res.append(Result("11", "外周・前後自由（横ずれなし）", "外周", s11))

    # 12〜15: 1周（外周・前後自由）→ 往復（往復のすき間は上の REP）
    pre9 = s9[:NCAN]
    g9 = pre9[-1].goal if pre9 else None
    # 12: ポケット往復（隣の2個の間で、前後に数cm動くだけ）
    dp12 = DPPlanner(T, goal_kw=dict(laterals=[HW, -HW, 0.0], approaches=[0.5]), backoffs=(0.0,), **REP)
    st, pr, nt = best_shuttle(T, pre9, g9, dp12, adj)
    res.append(Result("12", "1周 → ポケット往復（隣の2個の間で前後に数cm）", "往復", st, note=nt,
                      extra=dict(pair=pr)))
    dp12s = DPPlanner(T, goal_kw=dict(laterals=[HW, -HW, 0.0], approaches=[0.5]), backoffs=(0.0,), stop_scan=True, **REP)
    st, pr, nt = best_shuttle(T, pre9, g9, dp12s, adj)
    res.append(Result("12s", "1周 → ポケット往復（停止中に次の缶を測る）【要確認】", "往復", st, note=nt,
                      extra=dict(pair=pr)))
    # 12a: 1周目を 10（前後交互）で取り、そのあと 12 と同じポケット往復
    pre10 = s10[:NCAN]
    st, pr, nt = best_shuttle(T, pre10, pre10[-1].goal if pre10 else None, dp12, adj)
    res.append(Result("12a", "外周・前後交互の1周 → ポケット往復", "往復", st, note=nt,
                      extra=dict(pair=pr)))
    # 13: 中央の縦の往復（向かい合う長辺の2個）
    dp13 = DPPlanner(T, goal_kw=dict(laterals=[0.0], approaches=[0.5, 8.0]), backoffs=(0.0,), **REP)
    st, pr, nt = best_shuttle(T, pre9, g9, dp13, cross_pairs())
    res.append(Result("13", "1周 → 向かい合う長辺の2個を縦に往復（回らない）", "往復", st, note=nt,
                      extra=dict(pair=pr)))
    # 14: 斜め55cmの往復（回らない）
    P = SET["planner"]
    diag = [p for p in shuttle_pairs() if P["diag_min_cm"] <= p[2] <= P["diag_max_cm"]]
    st, pr, nt = best_shuttle(T, pre9, g9, dp13, diag)
    res.append(Result("14", "1周 → 斜め55cmの2個を往復（回らない）", "往復", st, note=nt,
                      extra=dict(pair=pr)))
    # 15: 1周 → どの2個でも自由に往復（最適）
    dp15 = DPPlanner(T, **REP)      # 1 周目（dp9）とはすき間が違うので別に持つ
    st, pr, nt = best_shuttle(T, pre9, g9, dp15, shuttle_pairs())
    res.append(Result("15", "1周 → いちばん速い2個を自由な止まり方で往復", "往復", st, note=nt,
                      extra=dict(pair=pr)))
    # 16: 3個まわし（同じ2個の往復を避け、隣の3個を A→B→C→B→A…ではなく A→B→C→A… で回す）
    if not pre9:
        res.append(Result("16", "1周 → 隣の3個をぐるぐる（A→B→C→A…）", "往復", [],
                          note="1周が成り立たず、3個まわしに進めない"))
    else:
        best = None
        t0s = pre9[-1].t_stop + T.complete
        for i in range(NCAN):
            trip = [i, (i + 1) % NCAN, (i + 2) % NCAN]
            sh = dp15.run(trip * 30, t0s, prev=g9)
            if not sh:          # その3個では1個も取れない
                continue
            st = pre9 + sh
            sc = score(st)
            if best is None or sc[0] > best[0][0]:
                best = (sc, st, trip)
        if best is None:
            res.append(Result("16", "1周 → 隣の3個をぐるぐる（A→B→C→A…）", "往復", list(pre9),
                              note="成り立つ3個の組が無い（缶とのすき間が足りない）"))
        else:
            res.append(Result("16", "1周 → 隣の3個をぐるぐる（A→B→C→A…）", "往復", best[1],
                              extra=dict(pair=tuple(best[2]))))
    return res


def _perpendicular(g: Goal):
    """壁に直角（缶から見て内向きの法線）から寄る"""
    cx, cy = CANS[g.can]
    nx = _interior(cx, FIELD_W, MARGIN)
    ny = _interior(cy, FIELD_H, MARGIN)
    if nx and ny:      # 角は内向き45°
        n = bearing(0, 0, nx, ny)
    elif nx:
        n = bearing(0, 0, nx, 0)
    else:
        n = bearing(0, 0, 0, ny)
    return abs(wrap180(g.phi - n)) < 1


def _diagonal(g: Goal):
    cx, cy = CANS[g.can]
    ny = 1 if cy < FIELD_H / 2 else -1
    nx = 1 if cx < FIELD_W / 2 else -1
    ok_ = []
    for sx in (-1, 1):
        ok_.append(bearing(0, 0, sx, ny))
    if not (MARGIN < cx < FIELD_W - MARGIN) or not (MARGIN < cy < FIELD_H - MARGIN):
        ok_ += [bearing(0, 0, nx, sy) for sy in (-1, 1)]
    return any(abs(wrap180(g.phi - a)) < 1 for a in ok_) and g.lateral == 0


def _first_all(steps):
    seen = set()
    for k, s in enumerate(steps):
        seen.add(s.can)
        if len(seen) == NCAN:
            return k
    return None


# ---------------------------------------------------------------- まとめ
def summarize(r: Result):
    DUR = SET["judge"]["duration_s"]
    stop_s = FW["stop_ms"] / 1000.0
    pts, n, m, t12 = score(r.steps)
    inside = [s for s in r.steps if s.t_stop <= DUR]
    rb = robustness(inside)
    k = _first_all(inside)
    rl = robustness(inside[: k + 1]) if k is not None else rb
    rr = robustness(inside[k + 2:]) if k is not None and len(inside) > k + 2 else None
    rb["e_loop"] = rl["e_allow"]
    rb["e_rep"] = rr["e_allow"] if rr else None
    rb["clr_rep"] = (min(rr["min_can"], rr["min_wall"]) if rr else None)
    rear = sum(1 for s in r.steps if s.lead < 0 and s.t_stop + stop_s <= DUR)
    per = None
    reps = [s for s in r.steps if s.t_stop <= DUR]
    if len(reps) > NCAN + 1:
        per = (reps[-1].t_stop - reps[NCAN].t_stop) / (len(reps) - NCAN - 1)
    return dict(key=r.key, name=r.name, group=r.group, score=pts, n=n, m=m, note=r.note,
                t12=t12, rep_s=per, rear=rear, **rb, extra={k: v for k, v in r.extra.items() if k != "breakdown"})


def seq_text(steps, limit=60):
    out = []
    for s in steps[:limit]:
        if s.t_stop > SET["judge"]["duration_s"]:
            break
        out.append(f"{s.can + 1}{'(後)' if s.lead < 0 else ''}")
    return " → ".join(out)


def _photo_seen(lateral, lead):
    """缶をいちばん近く見るフォトセンサの名前と、その左右のずれ [cm]"""
    p = lateral if lead > 0 else -lateral          # 後ろで取るときは缶の左右が裏返る
    sides = PHOTO_FRONT if lead > 0 else PHOTO_REAR
    off, name = min((abs(p - s["right_cm"]), s["name"]) for s in sides)
    return name, off


def moves_json(start_h, moves):
    """動きの列に、そのときの車体の向き h を付ける（ファームウェアの手順表に直すため）"""
    h, out = start_h, []
    for m in moves:
        if m[0] == "turn":
            h0 = h
            h = h + m[1]
            out.append(dict(kind="turn", deg=round(m[1], 2), h_from=round(h0, 1), h_to=round(h % 360, 1)))
        else:
            out.append(dict(kind="drive", cm=round(m[1], 2), back=bool(m[2]), h=round(h % 360, 1)))
    return out


def step_json(s: Step, pose0):
    """1回の「取る」を、ファームウェアの手順表に直せる形で書く。pose0 はこの段の始まりの姿勢"""
    d = dict(can=s.can + 1, lead=s.lead, side=("前" if s.lead > 0 else "後ろ"),
             t_stop=round(s.t_stop, 2), move_s=round(s.leg.time, 2) if s.leg else None,
             backoff_cm=s.backoff, start=dict(x=round(pose0[0], 2), y=round(pose0[1], 2), h=round(pose0[2], 1)),
             moves=moves_json(pose0[2], s.leg.moves if s.leg else []))
    g = s.goal
    if g is not None:
        name, off = _photo_seen(g.lateral, g.lead)
        d.update(phi=round(g.phi, 1), lateral=g.lateral,
                 lateral_side=("右" if g.lateral > 0 else ("左" if g.lateral < 0 else "中央")),
                 photo=name, photo_off_cm=round(off, 2),
                 pre=dict(x=round(g.pre[0], 2), y=round(g.pre[1], 2), h=round(g.pre[2], 1)),
                 stop=dict(x=round(g.stop[0], 2), y=round(g.stop[1], 2), h=round(g.stop[2], 1)),
                 approach_cm=round(math.hypot(g.pre[0] - g.stop[0], g.pre[1] - g.stop[1]), 2))
    return d


def steps_json(steps):
    """段の列（止まる位置と動き）。pose0 は直前の段の止まった姿勢（最初は START）"""
    out, pose = [], START
    for s in steps:
        if s.t_stop > SET["judge"]["duration_s"]:
            break
        out.append(step_json(s, pose))
        if s.goal is not None:
            pose = s.goal.stop
    return out


def premise_rows(T: Timing):
    """計算に使った前提値（設定から読んだ値。出どころは 計算結果.md の「前提値の出どころ」）"""
    ph = lambda xs: " / ".join(f"{s['name']} 前{s['forward_cm']:g} 右{s['right_cm']:g}" for s in xs)
    return [
        ("フィールド（白い面） w × h [cm]", f"{FIELD_W} × {FIELD_H}"),
        ("スタート (x, y, h)", f"({START[0]:g}, {START[1]:g}, {START[2]:g})"),
        ("缶 [cm]", " ".join(f"{i + 1}({x:g},{y:g})" for i, (x, y) in enumerate(CANS))),
        ("缶の半径 / 円形シートの半径 [cm]", f"{CAN_R} / {CIRCLE_R}"),
        ("車体 回転の中心から 前 / 後ろ [cm]", f"{HL_F} / {HL_R}"),
        ("車体 幅 / タイヤ 中心どうし・長さ・幅 [cm]", f"{HW * 2:g} / {TIRE_C * 2:g} / {TIRE_HA * 2:g} / {TIRE_HL * 2:g}"),
        ("フォトセンサ 前の2個", ph(PHOTO_FRONT)),
        ("フォトセンサ 後ろの2個", ph(PHOTO_REAR)),
        ("距離センサの面 前 / 後ろ [cm]", f"{SONAR_A_F} / {SONAR_A_B}"),
        ("距離センサのビーム半角 [度]", f"{SONAR_BEAM}"),
        ("旋回の実効トレッド [cm]", f"{BASE['physics']['track_cm']}"),
        ("速さの表 PWM→cm/s", str(BASE["physics"]["tables"]["firmware"])),
        ("すき間の条件 缶 / テープ [cm]", f"{CLR_CAN} / {CLR_WALL}" +
         ("" if CLR_REPEAT == (CLR_CAN, CLR_WALL) else
          f"（2 周目以降の往復は {CLR_REPEAT[0]:g} / {CLR_REPEAT[1]:g}）")),
        ("測り直したあとの向き合わせ [度]", f"{SET['errors']['align_deg']}（上限。【仮】"
                                          "横ずれ 4.6cm・缶まで 20.1cm のとき 12.9）"),
        ("止まる位置の横ずれ [cm]", str(SET["planner"]["lateral_cm"])),
        ("往復の組の距離 [cm]", f"{SET['planner']['shuttle_min_cm']} 〜 {SET['planner']['shuttle_max_cm']}"),
        ("経由点 缶からの距離 / 壁とみなす幅 [cm]", f"{SET['planner']['waypoint_reach_cm']} / {MARGIN}"),
        ("1回の旋回の時間 90° / 45° / 180° [s]", f"{T.turn(90):.2f} / {T.turn(45):.2f} / {T.turn(180):.2f}"),
        ("止まって採点対象になるまで [s]", f"{T.complete + FW['stop_ms'] / 1000.0:.2f}"),
    ]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None, help="sim/config/ の設定ファイル（既定 strategy2.yaml）")
    ap.add_argument("--beam", type=float, default=None, help="距離センサのビームの半角 [度]（設定より優先）")
    ap.add_argument("--out", default=None)
    ap.add_argument("--base-only", action="store_true", help="基本の速さだけ計算する")
    ap.add_argument("--compare", default=None, help="前に計算した results.json。点の差を表に足す")
    args = ap.parse_args()
    configure(args.config, args.beam)
    today = dt.date.today().isoformat()
    out = Path(args.out) if args.out else REPO / "作戦" / "00_作戦比較" / "結果" / f"{today}_解析計算"
    out.mkdir(parents=True, exist_ok=True)
    cfg_name = args.config or "strategy2.yaml"
    print(f"設定 {cfg_name}: フィールド {FIELD_W}×{FIELD_H} 缶 {NCAN} 個 "
          f"ビーム ±{SONAR_BEAM}° track {BASE['physics']['track_cm']}cm")

    cases = [
        ("基本（ファームウェアの速さの表）", dict(table="firmware", scale=1.0)),
        ("速さ −20%", dict(table="firmware", scale=0.8)),
        ("速さ +20%", dict(table="firmware", scale=1.2)),
        ("理論の速さの表（約15%速い）", dict(table="theory", scale=1.0)),
    ]
    if args.base_only:
        cases = cases[:1]
    all_rows = {}
    detail = {}
    for label, kw in cases:
        T = Timing(**kw)
        res = run_all(T)
        rows = [summarize(r) for r in res]
        all_rows[label] = rows
        if label.startswith("基本"):
            detail = {r.key: dict(seq=seq_text(r.steps), breakdown=r.extra.get("breakdown"),
                                  pairs=r.extra.get("pair"), steps=steps_json(r.steps))
                      for r in res}
        print(f"\n== {label}")
        for row in rows:
            print(f"{row['key']:>4} {row['score']:>4}点 n={row['n']:>2} m={row['m']:>2} "
                  f"12個={_num(row['t12'], 1)}s 往復1回={_num(row['rep_s'], 2)}s "
                  f"許せるずれ 1周={row['e_loop'] * 100:.1f}% 往復={_pct(row['e_rep'])} "
                  f"缶すき間={row['min_can']:.2f} 壁={row['min_wall']:.2f} "
                  f"旋回={row['rot_total']:.0f}° 後退={row['rev_total']:.0f}cm  {row['name']}")
            if row["note"]:
                print(f"   ※ {row['key']}: 不可（{row['note']}）")
    T = Timing()
    meta = dict(config=cfg_name, beam_deg=SONAR_BEAM, date=today,
                field=dict(w=FIELD_W, h=FIELD_H), start=START, track_cm=BASE["physics"]["track_cm"],
                speed_table=BASE["physics"]["tables"]["firmware"], n_can=NCAN,
                turn90=T.turn(90), turn45=T.turn(45), turn180=T.turn(180), drive40=T.drive(40),
                drive10back=T.drive(10, True), scan=T.scan, complete=T.complete,
                stop_dist_0=stop_dist(0.0, 1), stop_dist_0_rear=stop_dist(0.0, -1),
                stop_dist_45=stop_dist(HW, 1))
    prev = None
    if args.compare:                      # 前の計算の点（作戦の番号ごと）を読む
        old = json.loads(Path(args.compare).read_text(encoding="utf-8"))
        first = next(iter(old["cases"].values()))
        prev = {r["key"]: r["score"] for r in first}
    (out / "results.json").write_text(json.dumps(dict(meta=meta, premise=premise_rows(T),
                                                      cases=all_rows, detail=detail),
                                                 ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    lines = [f"# 作戦の比べ合わせ 計算結果（{today}、sim/strategy2.py）", "",
             f"- 設定: `sim/config/{cfg_name}`（フィールド {FIELD_W}×{FIELD_H}cm、缶 {NCAN} 個、"
             f"距離センサのビーム ±{SONAR_BEAM}°、track {BASE['physics']['track_cm']}cm、"
             f"速さの表 {BASE['physics']['tables']['firmware']}）",
             "- 列: 点 / 完了の回数 n / 種類 m / 12個そろった時刻 / 2周目以降の1回あたり / "
             "許せる速さ・旋回のずれ（1周・往復）/ 最小のすき間（缶・テープ）/ 旋回の合計 / 後退の合計", ""]
    lines += ["## 計算に使った前提値", "", "| 名前 | 値 |", "| --- | --- |"]
    lines += [f"| {k} | {v} |" for k, v in premise_rows(T)]
    lines.append("")
    for label, rows in all_rows.items():
        head = "| # | 作戦 | 点 | n | m | 12個 [s] | 1回 [s] | ずれ 1周 | ずれ 往復 | 缶 [cm] | テープ [cm] | 旋回 [°] | 後退 [cm] |"
        sep = "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"
        if prev is not None:
            head = head[:-1] + "| 前の点 | 差 |"
            sep = sep[:-1] + "| ---: | ---: |"
        lines += [f"## {label}", "", head, sep]
        for r in rows:
            t12 = "" if r["t12"] is None else f"{r['t12']:.1f}"
            rep = "" if r["rep_s"] is None else f"{r['rep_s']:.2f}"
            row = (f"| {r['key']} | {r['name']} | {r['score']} | {r['n']} | {r['m']} | {t12} | {rep} | "
                   f"{r['e_loop'] * 100:.1f}% | {_pct(r['e_rep'])} | {r['min_can']:.2f} | {r['min_wall']:.2f} | "
                   f"{r['rot_total']:.0f} | {r['rev_total']:.0f} |")
            if prev is not None:
                p = prev.get(r["key"])
                row += f" {'' if p is None else p} | {'' if p is None else r['score'] - p:+d} |"
            lines.append(row)
        nt = [(r["key"], r["note"]) for r in rows if r["note"]]
        if nt:                          # 成り立たない作戦は、点 0 の行に理由を付ける
            lines += ["", "成り立たない作戦（点 0 の行）:", ""]
            lines += [f"- {k}: 不可（{v}）" for k, v in nt]
        lines.append("")
    lines += ["## 順番（基本の速さ）", ""]
    for k, v in detail.items():
        lines += [f"- {k}: {v['seq']}"]
    (out / "計算結果.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\nmeta", meta)
    print("書き出し:", out)


def _pct(v):
    return "-" if v is None or not np.isfinite(v) else f"{v * 100:.1f}%"


def _num(v, nd=1):
    return "-" if v is None or not np.isfinite(v) else f"{v:.{nd}f}"


configure()      # import したときの前提値（--config / --beam を付けたときは main() で読み直す）

if __name__ == "__main__":
    main()
