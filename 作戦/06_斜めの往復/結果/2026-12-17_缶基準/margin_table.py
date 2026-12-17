# 各手順の「車体の角がテープに残す余裕」と「缶とのすき間」を、エンジンと同じ式で出す。
#   エンジン（strategy_06_canrel.ino）の bodyClearance / canDist2 / legMinClear /
#   turnMinClearAt をそのまま Python に写した。plan.h を読むだけで、ファームウェアは動かさない。
#   使い方: python margin_table.py > margin.txt（結果は標準出力）
import math, re, json
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
SKETCH = REPO / "firmware" / "strategy_06_canrel"
PLAN = SKETCH / "plan.h"

FIELD_W, FIELD_H = 170.5, 80.0
HL_F, HL_R, HW = 15.0, 14.5, 4.6
TIRE_C, TIRE_HL, TIRE_HW = 4.725, 2.8, 1.125
CAN_R = 3.25
START = (85.3, 40.0, 90.0)
CAN = [(169.0,40.0),(167.5,77.0),(126.4,78.5),(85.3,78.5),(44.1,78.5),(3.0,77.0),
       (1.5,40.0),(3.0,3.0),(44.1,1.5),(85.3,1.5),(126.4,1.5),(167.5,3.0)]

def wrap180(a):
    while a > 180.0: a -= 360.0
    while a <= -180.0: a += 360.0
    return a

def body_clearance(x, y, h, tires=False):
    s, c = math.sin(math.radians(h)), math.cos(math.radians(h))
    m = 1e9
    corners = []
    for i in range(4):
        u = HL_F if (i & 1) else -HL_R
        r = HW if (i & 2) else -HW
        corners.append((u, r))
    if tires:
        for i in range(4):
            u = TIRE_HL if (i & 1) else -TIRE_HL
            rr = TIRE_C + TIRE_HW
            corners.append((u, (i & 2) and rr or -rr))
    for u, r in corners:
        wx = x + u * s + r * c
        wy = y - u * c + r * s
        m = min(m, min(wx, FIELD_W - wx, wy, FIELD_H - wy))
    return m

def rect_dist2(u, r, u0, u1, r0, r1):
    du = (u0 - u) if (u < u0) else ((u - u1) if (u > u1) else 0.0)
    dr = (r0 - r) if (r < r0) else ((r - r1) if (r > r1) else 0.0)
    return du * du + dr * dr

def can_dist2(x, y, h, cans=CAN, tires=False):
    s, c = math.sin(math.radians(h)), math.cos(math.radians(h))
    m = 1e9
    for (cx, cy) in cans:
        dx, dy = cx - x, cy - y
        u = dx * s - dy * c
        r = dx * c + dy * s
        d = rect_dist2(u, r, -HL_R, HL_F, -HW, HW)
        if tires:
            rt = TIRE_C + TIRE_HW
            d = min(d, rect_dist2(u, r, -TIRE_HL, TIRE_HL, TIRE_C - TIRE_HW, rt))
            d = min(d, rect_dist2(u, r, -TIRE_HL, TIRE_HL, -rt, -(TIRE_C - TIRE_HW)))
        m = min(d, m)
    return m

def can_clearance(x, y, h, cans=CAN, tires=False):
    return math.sqrt(can_dist2(x, y, h, cans, tires)) - CAN_R

def turn_min(x, y, h0, h1, tires=False):
    e = wrap180(h1 - h0)
    n = int(abs(e) / 6.0) + 1
    return min(body_clearance(x, y, h0 + e * i / n, tires) for i in range(n + 1))

def turn_can_min(x, y, h0, h1, tires=False):
    e = wrap180(h1 - h0)
    n = int(abs(e) / 6.0) + 1
    return min(can_clearance(x, y, h0 + e * i / n, CAN, tires) for i in range(n + 1))

def leg_min(x0, y0, x1, y1, h, tires=False):
    d = math.hypot(x1 - x0, y1 - y0)
    n = int(d / 5.0) + 1
    if n < 1: return 1e9
    return min(body_clearance(x0 + (x1-x0)*i/n, y0 + (y1-y0)*i/n, h, tires) for i in range(1, n + 1))

def bearing(x0, y0, x1, y1):
    return math.degrees(math.atan2(x1 - x0, -(y1 - y0)))

def parse_plan(path):
    src = path.read_text(encoding="utf-8")
    poses = []
    for m in re.finditer(r"\{\s*(-?[\d.]+)f,\s*(-?[\d.]+)f,\s*(-?[\d.]+)f\},\s*//", src):
        poses.append(tuple(float(v) for v in m.groups()))
    steps = []
    for m in re.finditer(r"\{\s*(\d+),\s*(\d+),\s*([-+]?\d+),\s*(\d+),\s*([\d.]+)f,\s*([\d.]+)f,\s*([\d.]+)f,\s*([\d.]+)f,\s*([\d.]+)f\},\s*//\s*(\d+):\s*(.+)$",
                         src, re.M):
        g = m.groups()
        steps.append(dict(first=int(g[0]), n=int(g[1]), lead=int(g[2]), can=int(g[3]),
                          approach=float(g[4]), stop_cm=float(g[5]),
                          stop=(float(g[6]), float(g[7]), float(g[8])),
                          idx=int(g[9]), note=g[10].strip()))
    return poses, steps

def main():
    poses, steps = parse_plan(PLAN)
    assert len(steps) == 42, len(steps)
    cur = START
    rows = []
    for si, st in enumerate(steps):
        cand = CAN[st["can"] - 1]
        turn = 1e9; turn_where = None
        leg = 1e9; leg_where = None
        cant = 1e9
        turn_pose = 1e9
        for k in range(st["n"]):
            p = poses[st["first"] + k]
            b = bearing(cur[0], cur[1], p[0], p[1])
            t1 = turn_min(cur[0], cur[1], cur[2], b)
            if t1 < turn: turn, turn_where = t1, ("%.1f,%.1f" % (cur[0], cur[1]))
            cant = min(cant, turn_can_min(cur[0], cur[1], cur[2], b))
            lg = leg_min(cur[0], cur[1], p[0], p[1], b)
            if lg < leg: leg, leg_where = lg, ("%.1f,%.1f->%.1f,%.1f" % (cur[0], cur[1], p[0], p[1]))
            t2 = turn_min(p[0], p[1], b, p[2])
            if t2 < turn: turn, turn_where = t2, ("%.1f,%.1f" % (p[0], p[1]))
            cant = min(cant, turn_can_min(p[0], p[1], b, p[2]))
            cur = p
        turn_pose = turn
        # 寄りの前の向き合わせ: 姿勢の向きから、止まる姿勢の向きへ（計画の上限 13°）
        sx, sy, sh = st["stop"]
        t3 = turn_min(cur[0], cur[1], cur[2], sh)
        if t3 < turn: turn, turn_where = t3, ("%.1f,%.1f(align)" % (cur[0], cur[1]))
        cant = min(cant, turn_can_min(cur[0], cur[1], cur[2], sh))
        a_leg = leg_min(cur[0], cur[1], sx, sy, sh)
        if a_leg < leg: leg, leg_where = a_leg, "%.1f,%.1f->stop" % (cur[0], cur[1])
        stop_clr = body_clearance(sx, sy, sh)
        stop_can = can_clearance(sx, sy, sh, [cand])
        rows.append(dict(i=si, can=st["can"], lead=st["lead"], note=st["note"],
                         turn=turn, turn_at=turn_where, leg=leg, leg_at=leg_where,
                         stop=stop_clr, stop_can=stop_can, cant=cant,
                         align=t3, align_can=cant, turn_pose=turn_pose,
                         allmin=min(turn, leg, stop_clr, stop_can)))
        cur = (sx, sy, sh)
    # 表
    print("| 手順 | 缶 | 前後 | 姿勢の旋回 | 寄りの旋回 | 道の余裕 | 停止姿勢 | 缶（停止） | 缶（旋回中） | 最小 | 最小の場所 |")
    print("| ---: | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |")
    for r in rows:
        where = ("turn" if r["allmin"] == r["turn"] else "leg" if r["allmin"] == r["leg"] else
                 "stop" if r["allmin"] == r["stop"] else "can")
        print("| %d | %d | %s | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %s %s |" % (
            r["i"], r["can"], "前" if r["lead"] > 0 else "後ろ", r["turn_pose"], r["align"],
            r["leg"], r["stop"], r["stop_can"], r["cant"], r["allmin"], where,
            r["turn_at"] if where == "turn" else (r["leg_at"] if where == "leg" else "")))
    lap = [r for r in rows if r["i"] < 12]
    rt = [r for r in rows if r["i"] >= 12]
    print()
    for name, rs in (("1周目(0-11)", lap), ("往復(12-41)", rt)):
        print("%s: 旋回 min %.2f / 道 min %.2f / 停止 min %.2f / 缶 min %.2f" % (
            name, min(r["turn"] for r in rs), min(r["leg"] for r in rs),
            min(r["stop"] for r in rs), min(min(r["stop_can"], r["cant"]) for r in rs)))
    print()
    print("タイヤを含めた余裕（CLEAR_TIRES=true 相当）:")
    cur = START
    for si, st in enumerate(steps):
        cand = CAN[st["can"] - 1]
        turn = 1e9; leg = 1e9
        for k in range(st["n"]):
            p = poses[st["first"] + k]
            b = bearing(cur[0], cur[1], p[0], p[1])
            turn = min(turn, turn_min(cur[0], cur[1], cur[2], b, True), turn_min(p[0], p[1], b, p[2], True))
            leg = min(leg, leg_min(cur[0], cur[1], p[0], p[1], b, True))
            cur = p
        sx, sy, sh = st["stop"]
        turn = min(turn, turn_min(cur[0], cur[1], cur[2], sh, True))
        leg = min(leg, leg_min(cur[0], cur[1], sx, sy, sh, True))
        stop = body_clearance(sx, sy, sh, True)
        print("%2d can%2d %s  turn %5.2f  leg %5.2f  stop %5.2f" % (
            si, st["can"], "前" if st["lead"] > 0 else "後", turn, leg, stop))
        cur = (sx, sy, sh)
    Path(__file__).with_name("margin_rows.json").write_text(json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf-8")

main()
