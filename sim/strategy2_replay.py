"""作戦の比べ合わせ（strategy2.py）の結果を、再生.html で見られる形（runs/<名前>/）に書き出す。

strategy2.py は動きの時間と道だけを計算するので、ここで 20ms ごとの姿勢・状態・サーボ・フォトセンサ・得点に直し、
ファームウェアのシミュレーターと同じファイル（traj.csv・events.jsonl・serial.log・params.txt・summary.json）にする。
再生.html は simlib/viewer.py の generate でそのまま作れる。

- 推定位置（ex, ey, eh）は本当の位置と同じ（strategy2.py には推定のずれが無い）。
- 動きの途中の姿勢は、旋回・直進ごとに時間で一様に動かした近似（加速・減速の形は入れていない）。各動きの時間と、止まる時刻は strategy2.py と同じ。
- 首振りは、先頭側のサーボを ±20° で一往復させる絵。停止中に測る作戦（12s）では、測る時間が 0 の回は振らない。

使い方:  cd sim && python strategy2_replay.py 12s 12 16 14 10     （runs/s2_<作戦番号>/ に書く。約5分）
"""
from __future__ import annotations

import argparse
import json
import math

import numpy as np

import strategy2 as s2
from simlib import paths

DT_MS = 20


def _flat_params():
    """viewer が読む params.txt の中身（default.yaml の値）"""
    b = s2.BASE
    p = {
        "field.w": b["field"]["w"], "field.h": b["field"]["h"],
        "cans.x": ",".join(str(v) for v in b["cans"]["x"]),
        "cans.y": ",".join(str(v) for v in b["cans"]["y"]),
        "sonar.beam_half_deg": b["sonar"]["beam_half_deg"],
        "sonar.dir_F": b["sonar"]["dir_F"], "sonar.dir_B": b["sonar"]["dir_B"],
    }
    for k, v in b["robot"].items():
        p[f"robot.{k}"] = v
    for i, sn in enumerate(b["sonar"]["sensors"]):
        for k, v in sn.items():
            p[f"sonar.sensors.{i}.{k}"] = v
    for i, ph in enumerate(b["photo"]["sensors"]):
        for k, v in ph.items():
            p[f"photo.sensors.{i}.{k}"] = v
    return p


def _photos_black(x, y, h):
    """フォトセンサ4個（PF1, PF2, PB1, PB2 の順）が黒（円かフィールドの外）か"""
    fx, fy = s2.fvec(h)
    rx, ry = -fy, fx
    out = []
    for s in s2.PHOTO:
        px = x + s["forward_cm"] * fx + s["right_cm"] * rx
        py = y + s["forward_cm"] * fy + s["right_cm"] * ry
        outside = px < 0 or px > s2.FIELD_W or py < 0 or py > s2.FIELD_H
        near = np.any(np.hypot(s2.CANS[:, 0] - px, s2.CANS[:, 1] - py) < s2.CIRCLE_R)
        out.append(int(outside or near))
    return out   # pf1, pf2, pb1, pb2


class Track:
    """区間（開始時刻・長さ・状態・姿勢の始点と終点・サーボ）を並べ、あとで 20ms ごとに標本化する"""

    def __init__(self):
        self.segs = []
        self.events = []
        self.serial = []

    def add(self, t0, dur, state, p0, p1, target, lead, servo=None, alarm=0):
        self.segs.append(dict(t0=t0, dur=max(dur, 0.0), state=state, p0=p0, p1=p1,
                              target=target, lead=lead, servo=servo, alarm=alarm))
        if dur > 0:
            self.serial.append([int(t0 * 1000), f"# {int(t0 * 1000)} -> {state} target={target}"])


def build_track(steps, T: s2.Timing, horizon):
    tr = Track()
    x, y, h = s2.START
    t = 0.0
    t_start = (s2.FW["start_delay_ms"] + s2.FW["setup_delay_ms"]) / 1000.0
    tr.add(0.0, t_start, "WAIT", (x, y, h), (x, y, h), steps[0].can + 1, 1)
    t = t_start
    prev_lead = 0
    score = 0
    seen = set()
    last = None
    for st in steps:
        if t >= horizon:
            break
        tgt = st.can + 1
        moves = st.leg.moves
        k = 0
        # 下がる（DP の作戦では、最初の動きが下がる動き。缶から離れる向き = -prev_lead）
        if st.backoff > 0 and prev_lead != 0 and moves and moves[0][0] == "drive":
            d = moves[0][1]
            fx, fy = s2.fvec(h)
            nx, ny = x - prev_lead * d * fx, y - prev_lead * d * fy
            dur = T.drive(d, True)
            tr.add(t, dur, "BACKOFF", (x, y, h), (nx, ny, h), tgt, st.lead)
            t += dur
            x, y = nx, ny
            k = 1
        for m in moves[k:]:
            if m[0] == "turn":
                dur = T.turn(m[1])
                nh = h + m[1]
                tr.add(t, dur, "GOTO_TURN", (x, y, h), (x, y, nh), tgt, st.lead)
                h = nh % 360
            else:
                d, rev = m[1], m[2]
                fx, fy = s2.fvec(h)
                sg = -1 if rev else 1
                nx, ny = x + sg * d * fx, y + sg * d * fy
                dur = T.drive(d, rev)
                tr.add(t, dur, "GOTO_DRIVE", (x, y, h), (nx, ny, h), tgt, st.lead)
                x, y = nx, ny
            t += dur
        g = st.goal
        # 計画の終わりの姿勢を、ゴールの測り直しの位置にそろえる（丸めの誤差を消す）
        x, y, h = g.pre
        appr_len = math.hypot(g.pre[0] - g.stop[0], g.pre[1] - g.stop[1])
        ds = s2.stop_dist(g.lateral)
        t_appr = T.approach(ds + appr_len, ds, g.lead)
        scan = st.t_stop - t - T.align - t_appr          # 首振り（停止中に測ったときは 0）
        side = "F" if g.lead > 0 else "B"
        if scan > 1e-3:
            tr.add(t, scan, "FRONT_SCAN" if g.lead > 0 else "REAR_SCAN", (x, y, h), (x, y, h), tgt, g.lead,
                   servo=side)
            t += scan
        tr.add(t, T.align, "ALIGN", (x, y, h), (x, y, h), tgt, g.lead)
        t += T.align
        tr.add(t, t_appr, "APPROACH", (x, y, h), g.stop, tgt, g.lead)
        t += t_appr
        x, y, h = g.stop
        tr.add(t, T.complete, "COMPLETE", (x, y, h), (x, y, h), tgt, g.lead, alarm=1)
        tj = t + 0.2 + s2.CFG["judge"]["hold_s"]
        if tj <= horizon and st.can != last:
            pts = s2.CFG["judge"]["score_new"] if st.can not in seen else s2.CFG["judge"]["score_repeat"]
            seen.add(st.can)
            score += pts
            dc = math.hypot(*(s2.CANS[st.can] - (x, y)))
            # 車体の端は前後で長さが違う【実測 12-16: 前 15.0・後ろ 14.5】。缶を取る側の端で測る
            # 【2026-12-16 修正: 車体の寸法が HL から HL_F・HL_R に分かれたのに合わせた】
            half = s2.HL_F if g.lead > 0 else s2.HL_R
            tr.events.append(dict(t_ms=round(tj * 1000), type="judge_complete", can=tgt,
                                  side="front" if g.lead > 0 else "rear", score=pts,
                                  x=round(x, 2), y=round(y, 2), h=round(h % 360, 1),
                                  d_center=round(dc, 2), d_edge=round(dc - half, 2), total=score))
        last = st.can
        t += T.complete
        prev_lead = g.lead
    return tr


def sample(tr: Track, horizon):
    rows = []
    segs = tr.segs
    ev = sorted(tr.events, key=lambda e: e["t_ms"])
    j = 0
    score = 0
    si = 0
    n = int(horizon * 1000 / DT_MS) + 1
    for i in range(n):
        tm = i * DT_MS / 1000.0
        while si + 1 < len(segs) and segs[si + 1]["t0"] <= tm:
            si += 1
        sg = segs[si]
        u = 1.0 if sg["dur"] <= 0 else min(1.0, max(0.0, (tm - sg["t0"]) / sg["dur"]))
        if tm > sg["t0"] + sg["dur"] and si == len(segs) - 1:
            u = 1.0
        (x0, y0, h0), (x1, y1, h1) = sg["p0"], sg["p1"]
        dh = h1 - h0 if sg["state"] == "GOTO_TURN" else s2.wrap180(h1 - h0)
        x, y, h = x0 + u * (x1 - x0), y0 + u * (y1 - y0), (h0 + u * dh) % 360
        sf = sb = 90.0
        if sg["servo"]:
            ang = 90.0 + 20.0 * math.sin(2 * math.pi * u)
            if sg["servo"] == "F":
                sf = ang
            else:
                sb = ang
        while j < len(ev) and ev[j]["t_ms"] <= i * DT_MS:
            score = ev[j]["total"]
            j += 1
        pf1, pf2, pb1, pb2 = _photos_black(x, y, h)
        rows.append((i * DT_MS, x, y, h, sg["state"], sg["target"], sg["lead"], sf, sb, pf1, pf2, pb1, pb2,
                     sg["alarm"], score))
    return rows


def export(key, steps, T, name=None, horizon=None):
    horizon = horizon if horizon is not None else s2.CFG["judge"]["duration_s"]
    name = name or f"s2_{key}"
    d = paths.RUNS / name
    d.mkdir(parents=True, exist_ok=True)
    tr = build_track(steps, T, horizon)
    rows = sample(tr, horizon)
    with open(d / "traj.csv", "w", encoding="utf-8", newline="") as f:
        f.write("t_ms,x,y,h,ex,ey,eh,state,target,lead_side,vL,vR,servoF_deg,servoB_deg,pf1,pf2,pb1,pb2,alarm,judge_score\n")
        for (tm, x, y, h, stt, tg, ld, sf, sb, a, b_, c, e, al, sc) in rows:
            f.write(f"{tm},{x:.2f},{y:.2f},{h:.2f},{x:.2f},{y:.2f},{h:.2f},{stt},{tg},{ld},0.00,0.00,"
                    f"{sf:.1f},{sb:.1f},{a},{b_},{c},{e},{al},{sc}\n")
    with open(d / "events.jsonl", "w", encoding="utf-8") as f:
        for e in tr.events:
            e2 = {k: v for k, v in e.items() if k != "total"}
            f.write(json.dumps(e2, ensure_ascii=False, default=lambda o: o.item()) + "\n")
    with open(d / "serial.log", "w", encoding="utf-8") as f:
        for tm, txt in tr.serial:
            f.write(f"{tm}\t{txt}\n")
    (d / "params.txt").write_text("\n".join(f"{k}={v}" for k, v in _flat_params().items()) + "\n", encoding="utf-8")
    pts, n, m, t12 = s2.score(steps)
    comps = [dict(t=round(e["t_ms"] / 1000, 2), can=e["can"], side=e["side"], score=e["score"],
                  d_center_cm=e["d_center"], d_edge_cm=e["d_edge"], x=e["x"], y=e["y"], h=e["h"])
             for e in tr.events]
    summary = dict(judge_score=pts, firmware_score=pts, firmware_n_done=n, n_completions=n, distinct_cans=m,
                   termination="time_up", termination_t_s=horizon, collisions=0, no_counts=0,
                   t12_s=None if t12 is None else round(t12, 2), completions=comps,
                   source="sim/strategy2.py（解析計算）+ sim/strategy2_replay.py")
    (d / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=1, default=lambda o: o.item()), encoding="utf-8")
    assert summary["judge_score"] == sum(c["score"] for c in comps), (key, pts, comps)
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("keys", nargs="+", help="作戦の番号（strategy2.py の Result.key）")
    args = ap.parse_args()
    T = s2.Timing()
    res = {r.key: r for r in s2.run_all(T)}
    for k in args.keys:
        d = export(k, res[k].steps, T)
        print(k, res[k].name, "->", d)


if __name__ == "__main__":
    main()
