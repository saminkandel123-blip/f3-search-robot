# -*- coding: utf-8 -*-
"""2026-12-16 の実測から誤差率・経由点を計算する。

入力（すべて既存のファイル。ここでは書き換えない）
  docs/FIELD.md、docs/ROBOT.md                            … 実測値の表
  作戦/00_作戦比較/結果/2026-12-16_前距離センサ/静止_10回.csv … 静止の生データ
  作戦/00_作戦比較/結果/2026-12-16_前距離センサ/動的.csv      … 動的の生データ

出力は標準出力だけ（実測まとめ.md に書き写す）。
"""
import csv
import math
import os
import statistics as st

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", "..", ".."))
SONAR_DIR = os.path.join(REPO, "作戦", "00_作戦比較", "結果", "2026-12-16_前距離センサ")


def f(x, n=2):
    return f"{x:.{n}f}"


def ratio(a, b):
    """a の b に対する差の率 [%]"""
    return (a - b) / b * 100.0


def pct(a, b):
    return f"{ratio(a, b):+.1f}%"


def head(title):
    print()
    print("=" * 70)
    print(title)
    print("=" * 70)


def read_rows(path):
    with open(path, encoding="utf-8-sig", newline="") as fp:
        return list(csv.reader(fp))


# ---------------------------------------------------------------- A. フィールド
head("A. フィールド")

EST_W, EST_H = 180.0, 90.0        # 【資料】実施要項の推定（FIELD.md の缶の表と同じ枠）
OUT_L, OUT_S = 180.8, 90.0        # 【実測 12-16】黒い枠の外側まで
FRAME = {"上": 5.0, "下": 5.0, "左": 5.3, "右": 5.0}   # 【実測 12-16】右は読み取り不確か
W = OUT_L - FRAME["左"] - FRAME["右"]
H = OUT_S - FRAME["上"] - FRAME["下"]
print(f"白い面（枠の内側） 長辺 {OUT_L} - {FRAME['左']} - {FRAME['右']} = {f(W,1)}")
print(f"白い面（枠の内側） 短辺 {OUT_S} - {FRAME['上']} - {FRAME['下']} = {f(H,1)}")
print(f"推定との差 長辺 {f(W-EST_W,1)}cm ({pct(W, EST_W)})、短辺 {f(H-EST_H,1)}cm ({pct(H, EST_H)})")
print(f"外側 180.8 と 180 の差 {f(OUT_L-180,1)}cm ({pct(OUT_L,180.0)})")

# 円の間隔の検算
R_CIRCLE, D_CAN_LABEL = 7.0, 6.5     # 円形シート半径 7、缶の直径 6.5
DIA = 2 * R_CIRCLE                   # 円形シートの外径 14.0
long_meas, long_gap_meas = 41.3, 27.45
long_calc = (W - 2 * 3.0) / 4.0      # 角の円は両端から 3
print()
print(f"長辺 円の中心どうし 計算 ({f(W,1)} - 3 - 3) / 4 = {f(long_calc,2)}  実測 {long_meas}")
print(f"  差 {f(long_meas-long_calc,2)}cm ({pct(long_meas, long_calc)})、4つ分で {f(4*(long_meas-long_calc),2)}cm")
print(f"  すき間からの検算 {long_gap_meas} + {f(DIA,1)} = {f(long_gap_meas+DIA,2)}  "
      f"→ 実測の中心どうし {long_meas} との差 {f(long_gap_meas+DIA-long_meas,2)}cm ({pct(long_gap_meas+DIA, long_meas)})")
short_gap_calc = (H / 2.0 - 3.0) - DIA      # 中央の円 y=40 と角の円 y=3
print(f"短辺 中央の円と角の円の間隔 40 - 3 = 37、すき間 37 - 14 = {f(short_gap_calc,1)}  実測 約23")

CANS_EST = [(172, 45), (170, 81), (130, 81), (90, 81), (50, 81), (10, 81),
            (8, 45), (10, 9), (50, 9), (90, 9), (130, 9), (170, 9)]
CANS = [(169.0, 40.0), (167.5, 77.0), (126.4, 78.5), (85.3, 78.5), (44.1, 78.5), (3.0, 77.0),
        (1.5, 40.0), (3.0, 3.0), (44.1, 1.5), (85.3, 1.5), (126.4, 1.5), (167.5, 3.0)]

print()
print("缶ごとのずれ（推定 → 実測）")
print("番号  推定           実測            Δx      Δy     ずれcm")
dists = []
for i, ((ex, ey), (mx, my)) in enumerate(zip(CANS_EST, CANS), 1):
    d = math.hypot(mx - ex, my - ey)
    dists.append(d)
    print(f"{i:2d}  ({ex:5.1f},{ey:5.1f})  ({mx:5.1f},{my:5.1f})  {mx-ex:+6.1f}  {my-ey:+6.1f}  {d:6.2f}")
print(f"平均 {f(st.mean(dists))}cm  中央 {f(st.median(dists))}cm  最大 {f(max(dists))}cm  最小 {f(min(dists))}cm")
print(f"Δx 平均 {st.mean([m-e for (e, _), (m, _) in zip(CANS_EST, CANS)]):+.2f}  "
      f"Δy 平均 {st.mean([m-e for (_, e), (_, m) in zip(CANS_EST, CANS)]):+.2f}")
print()
print("推定座標を白い面の大きさに比例で縮めた場合（枠が 5cm 食い込む分だけ縮むとみる）")
dists2 = []
for i, ((ex, ey), (mx, my)) in enumerate(zip(CANS_EST, CANS), 1):
    sx, sy = ex * W / EST_W, ey * H / EST_H
    d = math.hypot(mx - sx, my - sy)
    dists2.append(d)
    print(f"{i:2d}  縮めた推定 ({sx:6.2f},{sy:6.2f})  実測 ({mx:5.1f},{my:5.1f})  ずれ {d:5.2f}")
print(f"平均 {f(st.mean(dists2))}cm  最大 {f(max(dists2))}cm  最小 {f(min(dists2))}cm")

print()
print("缶から枠の内側の縁までの距離（cm）")
for i, (mx, my) in enumerate(CANS, 1):
    print(f"{i:2d} ({mx:5.1f},{my:5.1f})  左 {f(mx)}  右 {f(W-mx)}  上 {f(my)}  下 {f(H-my)}")
clear = [min(x, W - x, y, H - y) for x, y in CANS]
print(f"最小 {f(min(clear))}cm / 最大 {f(max(clear))}cm")
print(f"円の半径 7 が枠の下に入る量: 1.5 の缶で {f(7-1.5)}cm、3.0 の缶で {f(7-3.0)}cm")

print()
print("実測座標での隣り合う缶の間隔（cm）")
for i in range(12):
    a, b = CANS[i], CANS[(i + 1) % 12]
    print(f"{i+1:2d}→{(i+1)%12+1:2d}  {f(math.hypot(b[0]-a[0], b[1]-a[1]))}")
print(f"長辺 2→3 {f(math.hypot(CANS[2][0]-CANS[1][0], CANS[2][1]-CANS[1][1]))}"
      f"（円の実測 41.3 との差 {f(math.hypot(CANS[2][0]-CANS[1][0], CANS[2][1]-CANS[1][1]) - 41.3)}）")
print(f"短辺 1→2 {f(math.hypot(CANS[1][0]-CANS[0][0], CANS[1][1]-CANS[0][1]))}"
      f"（計算 37 との差 {f(math.hypot(CANS[1][0]-CANS[0][0], CANS[1][1]-CANS[0][1]) - 37)}）")

# ---------------------------------------------------------------- B. 距離センサ
head("B. 距離センサ")


def rows_to_table(rows):
    """csv の行を (ラベル, [値...]) にする。動的.csv の『今』列は値に含めない。"""
    hdr = rows[0]
    skip = hdr.index("今") - 1 if "今" in hdr else -1   # ラベル列を除いた位置
    out = []
    for r in rows[1:]:
        label, vals = (r[0].strip() or "(空)"), r[1:]
        vals = [v for k, v in enumerate(vals) if k != skip]
        try:
            nums = [float(v) for v in vals if v.strip() != ""]
        except ValueError:
            continue
        if nums:
            out.append((label, nums))
    return out


def show(rows, title):
    print()
    print(title)
    print("  ラベル        平均    標準偏差  最小   最大    n   誤差    誤差率")
    groups = {}
    for label, nums in rows:
        groups.setdefault(label, []).append(nums)
    for label, blocks in groups.items():
        for nums in blocks:
            m = st.mean(nums)
            sd = st.stdev(nums) if len(nums) > 1 else 0.0
            nominal = None
            try:
                nominal = float(label)
            except ValueError:
                pass
            if nominal is not None:
                err = m - nominal
                print(f"  {label:<10} {m:7.2f}  {sd:7.3f}  {min(nums):6.2f} {max(nums):6.2f} {len(nums):3d} "
                      f" {err:+6.2f}  {ratio(m, nominal):+5.1f}%")
            else:
                print(f"  {label:<10} {m:7.2f}  {sd:7.3f}  {min(nums):6.2f} {max(nums):6.2f} {len(nums):3d}")


static_rows = read_rows(os.path.join(SONAR_DIR, "静止_10回.csv"))
dyn_rows = read_rows(os.path.join(SONAR_DIR, "動的.csv"))
show(rows_to_table(static_rows), "静止_10回.csv（ラベルは置いた距離）")
show(rows_to_table(dyn_rows), "動的.csv（r1〜r10。ラベルは置いた距離）")

print()
print("動的.csv の『今』列（Enter の瞬間）")
hdr = dyn_rows[0]
idx_now = hdr.index("今")
for r in dyn_rows[1:]:
    print(f"  {r[0]:<8} 今 {r[idx_now]:>6}")
print()

# 代表値のまとめ（表①a・結果.md と同じ行を採る）
groups = {}
for label, nums in rows_to_table(static_rows):
    groups.setdefault(label, []).append(nums)

picks = [("kokokara3", 0, 3.0), ("4", 0, 4.0), ("5", 0, 5.0), ("8", 0, 8.0), ("8", 1, 8.0),
         ("10", 0, 10.0), ("10", 1, 10.0), ("20", 0, 20.0), ("30", 0, 30.0), ("40", 0, 40.0)]
print("静止の代表値（結果.md 表①a と同じ行）")
errs = []
for label, k, nom in picks:
    nums = groups[label][k]
    m = st.mean(nums)
    errs.append(abs(m - nom))
    print(f"  置いた {nom:4.0f}cm  行[{label}]#{k}  平均 {m:6.2f}  誤差 {m-nom:+5.2f} ({ratio(m, nom):+5.1f}%)  "
          f"sd {st.stdev(nums):.3f}")
print(f"  3〜40cm の |誤差| 平均 {f(st.mean(errs))}cm  最大 {f(max(errs))}cm")

dg = {}
for label, nums in rows_to_table(dyn_rows):
    dg.setdefault(label, []).append(nums)
picks_d = [("3", 0, 3.0), ("5", 0, 5.0), ("15", 0, 15.0), ("30", 0, 30.0), ("45", 0, 45.0), ("70", 0, 70.0)]
print()
print("動的の代表値")
errs_d = []
for label, k, nom in picks_d:
    nums = dg[label][k]
    m = st.mean(nums)
    errs_d.append(abs(m - nom))
    print(f"  置いた {nom:4.0f}cm  平均 {m:6.2f}  誤差 {m-nom:+5.2f} ({ratio(m, nom):+5.1f}%)  "
          f"sd {st.stdev(nums):.3f}  最小 {min(nums):.2f} 最大 {max(nums):.2f}")
print(f"  3〜70cm の |誤差| 平均 {f(st.mean(errs_d))}cm  最大 {f(max(errs_d))}cm")
print(f"  70cm: 誤差 {f(st.mean(dg['70'][0]) - 70)}cm ({ratio(st.mean(dg['70'][0]), 70):+.1f}%)")

# ビーム半角
print()
R_CAN = 3.25
print("ビーム半角 θ = atan(s/D) - asin(r/D)（シミュレーターの判定 world.cpp:311 に合わせる）")
print("  と、結果.md の表の角度（asin の中を r/(D-r) にした値）")
beam = [(30, 17, 22), (30, 25, 33), (30, 20, 26), (30, 22, 29), (70, 20, 13), (70, 35, 23)]
for D, s, doc in beam:
    t1 = math.degrees(math.atan(s / D) - math.asin(R_CAN / D))
    t2 = math.degrees(math.atan(s / D) - math.asin(R_CAN / (D - R_CAN)))
    print(f"  D={D:3d} s={s:2d}  θ(sim)={t1:5.1f}°  θ(sim, r/(D-r))={t2:5.1f}°  結果.md {doc:3d}°")

print()
print("横にずらしたときの読み（静止・30cm 線）。計算値 = √(30² + s²)（缶の中心まで）")
print("  横ずれ  平均    中央値  標準偏差  計算値   差")
off30 = {}
for label, nums in rows_to_table(static_rows):
    s_cm = None
    for key in ("３０うえ", "30ue", "30uえ", "３００うえ"):
        if label.startswith(key):
            try:
                s_cm = float(label[len(key):].translate(str.maketrans("０１２３４５６７８９", "0123456789")))
            except ValueError:
                s_cm = None
            break
    if s_cm is None:
        continue
    off30.setdefault(s_cm, []).append(nums)
for s_cm in sorted(off30):
    for nums in off30[s_cm]:
        m, med = st.mean(nums), st.median(nums)
        calc = math.hypot(30.0, s_cm)
        print(f"  {s_cm:5.0f}  {m:6.2f}  {med:6.2f}  {st.stdev(nums):7.3f}  {calc:6.2f}  {m-calc:+5.2f}")

print()
print("横にずらしたときの読み（動的・70cm 線）。計算値 = √(70² + s²)")
off70 = {}
for label, nums in rows_to_table(dyn_rows):
    if label.startswith("70ue"):
        try:
            off70.setdefault(float(label[4:]), []).append(nums)
        except ValueError:
            pass
for s_cm in sorted(off70):
    for nums in off70[s_cm]:
        m, med = st.mean(nums), st.median(nums)
        calc = math.hypot(70.0, s_cm)
        print(f"  {s_cm:5.0f}  {m:6.2f}  {med:6.2f}  {st.stdev(nums):7.3f}  {calc:6.2f}  {med-calc:+5.2f}（中央値）")

# ---------------------------------------------------------------- C. 速さ
head("C. 速さ")

SPEED_RUNS = {  # 【実測 12-16】ROBOT.md 8b
    100: {"2500": [43.7, 43.1], "1000": 16.0, "drift": [-1.5, +1.2]},
    150: {"2500": [67.0, 68.0, 68.0], "1000": 25.2, "drift": [+8.7, -1.1, -2.7]},
    200: {"2500": [87.2, 88.0], "1000": 32.5, "drift": [+6.4, -0.3]},
}
FW_OLD = {100: 15.0, 150: 24.0, 200: 32.0}
print("PWM  2500ms の距離        平均   1000ms  速さ = (平均-1000ms)/1.5s")
speed = {}
for pwm, d in SPEED_RUNS.items():
    m = st.mean([float(x) for x in d["2500"]])
    v = (m - d["1000"]) / 1.5
    speed[pwm] = v
    print(f"{pwm:3d}  {d['2500']}  {m:6.2f}  {d['1000']:6.2f}  {v:6.2f}cm/s")

print()
print("2500ms の繰り返しのばらつき")
for pwm, d in SPEED_RUNS.items():
    xs = [float(x) for x in d["2500"]]
    m = st.mean(xs)
    sd = st.stdev(xs) if len(xs) > 1 else 0.0
    rng = max(xs) - min(xs)
    print(f"  p{pwm}: n={len(xs)} 平均 {m:6.2f}cm 標準偏差 {sd:.3f}cm ({sd/m*100:4.2f}%) "
          f"幅 {rng:.2f}cm ({rng/m*100:4.2f}%)")

print()
print("ファームウェアの【仮】の表との差")
for pwm, old in FW_OLD.items():
    print(f"  p{pwm}: 実測 {speed[pwm]:5.2f} 仮 {old:5.1f}  差 {speed[pwm]-old:+5.2f}cm/s ({ratio(speed[pwm], old):+5.1f}%)")

print()
print("横ずれ率（横ずれ ÷ その回の走行距離）")
for pwm, d in SPEED_RUNS.items():
    rates = [dr / float(x) * 100 for dr, x in zip(d["drift"], d["2500"])]
    print(f"  p{pwm}: " + "  ".join(f"{dr:+.1f}/{x:.1f}={r:+.2f}%" for dr, x, r in zip(d["drift"], d["2500"], rates))
          + f"   |横ずれ率| の平均 {st.mean([abs(r) for r in rates]):.2f}%")

print()
print("動き出し・止まりで損する分（速さ × 2.5s − 2500ms の距離）")
for pwm, d in SPEED_RUNS.items():
    m = st.mean([float(x) for x in d["2500"]])
    loss = speed[pwm] * 2.5 - m
    print(f"  p{pwm}: {speed[pwm]*2.5:6.2f} - {m:6.2f} = {loss:5.2f}cm  = {loss/speed[pwm]*1000:.0f}ms 分")

# 230 の外挿
v230 = speed[200] + (speed[200] - speed[150]) * (230 - 200) / (200 - 150)
print(f"  230 の外挿（150→200 の傾き）{v230:.2f}cm/s（シミュレーションの表は 41.7）")

# ---------------------------------------------------------------- D. 旋回
head("D. 旋回")

TURN = {"r1000": 270.0, "r2000": 570.0, "l1000": 250.0, "l2000": 405.0}
w_r = (TURN["r2000"] - TURN["r1000"]) / 1.0
w_l = (TURN["l2000"] - TURN["l1000"]) / 1.0
print(f"右回り (r2000 570 - r1000 270) / 1s = {w_r:.0f}°/s")
print(f"左回り (l2000 405 - l1000 250) / 1s = {w_l:.0f}°/s（l2000 は要再測定）")
print(f"仮の 240°/s との差: 右 {pct(w_r, 240)}, 左 {pct(w_l, 240)}")
print(f"右と左の食い違い {pct(w_l, w_r)}（比 {w_l/w_r:.2f}）")
print(f"r2000 と r1000 の差そのもの {TURN['r2000']-TURN['r1000']:.0f}°（1秒で 1 回転半近く回っている前提の確認）")

V150 = speed[150]
TRACKS = {"12.0（仮）": 12.0, "9.45（接地中心）": 9.45, "10.8（実効・計算）": 10.8}
print()
print(f"p150 の直進 {V150:.2f}cm/s。ω = 2v/track で出る旋回の速さ")
for name, tr in TRACKS.items():
    w = 2 * V150 / tr
    print(f"  track {name:20s} ω = 2×{V150:.2f}/{tr:5.2f} = {w:.3f}rad/s = {math.degrees(w):6.1f}°/s "
          f"（実測 {w_r:.0f}°/s との差 {pct(math.degrees(w), w_r)}）")
print()
print(f"実測 {w_r:.0f}°/s から逆算した実効トレッド = 2×{V150:.2f}/({math.radians(w_r):.3f}rad/s) = "
      f"{2*V150/math.radians(w_r):.2f}cm")
print(f"  仮の 12.0 との差 {pct(2*V150/math.radians(w_r), 12.0)}、接地中心 9.45 との差 "
      f"{pct(2*V150/math.radians(w_r), 9.45)}")
print(f"左回り {w_l:.0f}°/s から逆算すると {2*V150/math.radians(w_l):.2f}cm（右と合わない → 要再測定）")
print(f"10.8 と 9.45 の差 {pct(10.8, 9.45)}、10.8 と 12.0 の差 {pct(10.8, 12.0)}")

# ---------------------------------------------------------------- E. 車体
head("E. 車体")

BODY = [
    ("全長 [cm]", 23.0, 29.5, "板21 + 取り付け → 回転中心から前15.0 + 後ろ14.5"),
    ("幅（板）[cm]", 9.0, 9.2, "板9 → 板9.2（フォトセンサの突起の外側どうし）"),
    ("幅（タイヤ込み）[cm]", 14.0, 11.7, "タイヤ込み約14 → 11.7"),
    ("距離センサの面 [cm]", 9.0, None, "SONAR_OFFSET 9.0 → 前11.5・後ろ10.3（前後別）"),
    ("フォトセンサ [cm]", 10.5, 13.3, "PHOTO_OFFSET 10.5 → 13.3（前後とも）"),
]
print("項目                     旧【仮】  実測  差      差の率")
for name, old, new, note in BODY:
    if new is None:
        print(f"{name:24s} {old:6.1f}  前11.5/後ろ10.3  "
              f"前 {old and (11.5-old):+.1f}({ratio(11.5, old):+.1f}%) 後ろ {11.5 and (10.3-old):+.1f}({ratio(10.3, old):+.1f}%)")
    else:
        print(f"{name:24s} {old:6.1f} {new:6.1f} {new-old:+6.2f}  {ratio(new, old):+6.1f}%   {note}")
print(f"実効トレッド [cm]           12.0   10.8  -1.20  {ratio(10.8, 12.0):+6.1f}%   TRACK_CM 12.0 → 10.8")
print(f"接地中心 [cm]               12.0    9.45 -2.55  {ratio(9.45, 12.0):+6.1f}%   タイヤ中心どうし（全幅11.7 - 2.25）")
print(f"左右のセンサの位置 [cm]      なし  前左-3.03 前右+4.10 後左-4.10 後右+3.03（左右で 7.13cm ずれる）")

# ---------------------------------------------------------------- F. 経由点
head("F. 経由点（缶から来る側の内側へ斜め45°・27cm。1番は真左27cm）")

D45 = 27.0 / math.sqrt(2.0)
H_IN = [180.0, 180.0, 270.0, 270.0, 270.0, 270.0, 0.0, 0.0, 90.0, 90.0, 90.0, 90.0]
print(f"27/√2 = {D45:.4f}cm（x と y に同じだけ動かす）")
print("番号  缶 (x, y)        経由点 (x, y)      缶→経由点の向き  経由点から缶へ向く角度")
WP = []
for i, ((mx, my), h) in enumerate(zip(CANS, H_IN), 1):
    if i == 1:
        wx, wy = mx - 27.0, my
        used = "真左27cm"
    else:
        tx, ty = math.sin(math.radians(h)), -math.cos(math.radians(h))   # 進行方向
        rx, ry = math.cos(math.radians(h)), math.sin(math.radians(h))    # 進行方向の右（内側）
        wx, wy = mx - D45 * tx + D45 * rx, my - D45 * ty + D45 * ry
        used = f"h_in {h:.0f}°"
    face = math.degrees(math.atan2(mx - wx, -(my - wy))) % 360.0
    WP.append((wx, wy, face))
    print(f"{i:2d}  ({mx:6.1f},{my:5.1f})  ({wx:7.2f},{wy:6.2f})  {used:12s}  {face:5.1f}°")

print()
print("経由点の確認（白い面 0〜170.5 / 0〜80 に入っているか、ほかの缶に近すぎないか）")
for i, ((wx, wy, face), h) in enumerate(zip(WP, H_IN), 1):
    inside = (0 <= wx <= W) and (0 <= wy <= H)
    edge = min(wx, W - wx, wy, H - wy)
    near = min((math.hypot(wx - cx, wy - cy) - R_CAN) for j, (cx, cy) in enumerate(CANS) if j + 1 != i)
    print(f"{i:2d} ({wx:7.2f},{wy:6.2f})  枠から {edge:5.2f}cm  ほかの缶の縁まで {near:5.2f}cm  内側 {inside}")

print()
print("経由点どうしの移動距離（1→2→…→12→1）")
total = 0.0
for i in range(12):
    a, b = WP[i], WP[(i + 1) % 12]
    d = math.hypot(b[0] - a[0], b[1] - a[1])
    total += d
    print(f"{i+1:2d}→{(i+1)%12+1:2d}  {d:6.2f}cm")
print(f"1周 {total:.1f}cm")

print()
print("経由点の座標を 0.5cm 単位に丸めた値（ファームウェアに入れるとき用）")
for i, (wx, wy, face) in enumerate(WP, 1):
    print(f"{i:2d}  WP_X {round(wx*2)/2:6.1f}  WP_Y {round(wy*2)/2:6.1f}  face {face:5.1f}°  "
          f"（丸めの誤差 {math.hypot(round(wx*2)/2-wx, round(wy*2)/2-wy):.2f}cm）")
