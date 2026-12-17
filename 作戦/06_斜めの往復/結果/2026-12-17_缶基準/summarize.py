# 比較表を作る。地図基準 = runs_t_map_all.json、調整後 = runs_t10_all.json。
# 缶基準 v3 は 作戦/06_斜めの往復/結果/2026-12-17_缶基準エンジン/レポート.md の表から写したもの（ここでは再走行しない）。
#   python summarize.py
import json, re, statistics
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
SIM = REPO / "sim"
PLAN = REPO / "firmware" / "strategy_06_canrel" / "plan.h"

src = PLAN.read_text(encoding="utf-8")
step_can = {}
for m in re.finditer(r"\{\s*(\d+),\s*(\d+),\s*([-+]?\d+),\s*(\d+),\s*([\d.]+)f", src):
    step_can[len(step_can)] = int(m.group(4))
NSTEP = len(step_can)
LOOP_FROM = 14

def plan_can(step):
    if step < NSTEP:
        return step_can[step]
    return step_can[LOOP_FROM + (step - LOOP_FROM) % (NSTEP - LOOP_FROM)]

STEP_RE = re.compile(r"# next step=(\d+)")
CMP_RE = re.compile(r"# complete can (\d+)")

def read_run(name):
    rdir = SIM / "runs" / name
    sm = json.loads((rdir / "summary.json").read_text(encoding="utf-8"))
    bnd = body = skips = 0
    timeline = []
    for ln in (rdir / "serial.log").read_text(encoding="utf-8", errors="replace").splitlines():
        if "# BOUNDARY" in ln:
            bnd += 1
        elif "# body near tape" in ln:
            body += 1
        elif "# skip step=" in ln:
            skips += 1
            m = re.search(r"# skip step=(\d+)", ln)
            if m:
                skips_at = float(ln.split("\t", 1)[0])
        m = STEP_RE.search(ln)
        if m:
            timeline.append((float(ln.split("\t", 1)[0]), int(m.group(1))))
    t_rt = None                     # 手順 12（往復の 1 手順目）に入った時刻
    for t, st in timeline:
        if st >= 12:
            t_rt = t
            break
    evs = []
    for ln in (rdir / "events.jsonl").read_text(encoding="utf-8").splitlines():
        if ln.strip():
            evs.append(json.loads(ln))
    tgt = [(e["t_ms"], e.get("target")) for e in evs
           if e["type"] == "state" and e.get("target") is not None]
    jc = [e for e in evs if e["type"] == "judge_complete"]
    mism = 0
    rt_comp = 0
    for c in jc:
        last = None
        for t, g in tgt:
            if t <= c["t_ms"]:
                last = g
        if last is not None and last != c["can"]:
            mism += 1
        if t_rt is not None and c["t_ms"] > t_rt:
            rt_comp += 1
    oob = next((e for e in evs if e["type"] == "out_of_bounds"), None)
    oob_step = None
    if oob:
        for t, st in timeline:
            if t <= oob["t_ms"]:
                oob_step = st
    return dict(name=name, score=sm["judge_score"], n=sm["n_completions"], term=sm["termination"],
                t=sm["termination_t_s"], coll=sm["collisions"], stall=sm["stall_count"],
                bnd=bnd, body=body, skips=skips, mism=mism, rt_comp=rt_comp,
                oob=oob, oob_step=oob_step,
                rt_oob=1 if (oob and (oob_step is not None and oob_step >= 12)) else 0)

def load(f):
    d = {}
    for r in json.loads((HERE / f).read_text(encoding="utf-8"))["rows"]:
        key = re.sub(r"^c06t_t(_map|10)_", "", r["name"])
        d[key] = read_run(r["name"])
    return d

MINE_MAP = load("runs_t_map_all.json")
MINE_REL = load("runs_t10_all.json")
ORDER = list(MINE_MAP)

V3_MAP = """a_b13 128/36/0/time_up/0/0+0/0/5.0
a_b22 134/35/0/time_up/1/0+0/0/5.1
j2_s1 118/35/0/time_up/2/0+0/0/5.1
j2_s2 30/3/0/out_of_bounds/1/0+0/0/7.3
j2_s3 20/2/0/out_of_bounds/0/0+0/0/10.7
j2_s4 136/36/0/time_up/1/0+0/0/5.0
j2_s5 20/2/0/out_of_bounds/1/0+0/0/10.2
j2_s6 20/2/0/out_of_bounds/1/0+0/0/11.4
j2_s7 48/19/0/time_up/1/0+0/0/9.5
j2_s8 136/36/0/time_up/0/0+1/0/5.0
j2_s9 10/1/0/out_of_bounds/2/0+0/0/26.8
j2_s10 40/4/0/out_of_bounds/0/0+1/0/10.4
j4_s1 20/2/0/out_of_bounds/4/0+0/2/21.1
j4_s2 10/1/0/out_of_bounds/2/0+0/0/22.8
j4_s3 20/2/0/out_of_bounds/0/0+0/0/12.6
j4_s4 40/4/0/out_of_bounds/2/1+2/0/10.3
j4_s5 40/4/0/out_of_bounds/3/0+1/0/12.0
j4_s6 52/6/0/out_of_bounds/1/0+4/0/8.3
j4_s7 62/22/0/out_of_bounds/3/16+1/0/6.2
j4_s8 20/2/0/out_of_bounds/1/0+0/0/11.0
j4_s9 20/2/0/out_of_bounds/4/0+0/0/20.7
j4_s10 50/19/15/time_up/3/18+0/0/9.5
c_shift 120/36/0/time_up/0/0+0/0/5.0
c_sp39 122/37/0/time_up/1/0+1/0/4.9
e_sc095 20/2/0/out_of_bounds/0/0+2/0/10.8
e_sc105 10/1/0/out_of_bounds/1/0+0/0/9.3
e_lr_p 0/0/0/out_of_bounds/0/0+0/0/None
e_lr_m 20/2/0/out_of_bounds/0/0+0/0/7.6
e_tr103 20/2/0/out_of_bounds/0/0+0/0/6.8
e_tr113 20/2/0/out_of_bounds/0/0+3/0/11.1
e_sc098 20/2/0/out_of_bounds/0/0+2/0/10.7
e_sc102 20/2/0/out_of_bounds/1/0+0/0/7.8
e_lr_p05 20/2/0/out_of_bounds/0/1+2/0/14.3
e_lr_m05 10/1/0/out_of_bounds/1/0+0/0/16.2
e_tr1055 20/2/0/out_of_bounds/2/0+0/0/10.4
e_tr1105 20/2/0/out_of_bounds/0/0+3/0/11.2"""

V3_REL = """a_b13 148/34/0/time_up/0/0+1/0/5.3
a_b22 146/33/0/time_up/0/0+0/0/5.5
j2_s1 50/5/0/out_of_bounds/2/0+2/0/13.7
j2_s2 20/2/0/out_of_bounds/1/0+1/0/13.1
j2_s3 60/6/0/out_of_bounds/1/0+0/0/10.0
j2_s4 20/2/0/out_of_bounds/1/0+2/0/13.2
j2_s5 140/34/0/time_up/0/0+0/0/5.3
j2_s6 10/1/0/out_of_bounds/1/0+2/0/25.2
j2_s7 106/22/0/time_up/2/0+0/0/8.2
j2_s8 126/31/0/time_up/0/0+3/0/5.8
j2_s9 20/2/0/out_of_bounds/2/0+1/1/23.4
j2_s10 146/33/0/time_up/0/0+1/0/5.5
j4_s1 10/1/0/out_of_bounds/2/4+2/1/42.5
j4_s2 32/4/0/out_of_bounds/2/0+5/1/19.9
j4_s3 40/4/0/out_of_bounds/2/0+0/1/14.4
j4_s4 82/25/0/time_up/0/0+11/0/7.2
j4_s5 52/10/0/time_up/3/0+3/1/18.0
j4_s6 52/10/0/out_of_bounds/1/0+8/0/10.2
j4_s7 30/3/0/out_of_bounds/1/0+0/0/9.5
j4_s8 30/3/0/out_of_bounds/0/0+4/0/14.2
j4_s9 70/19/0/time_up/4/0+3/2/9.5
j4_s10 62/8/1/out_of_bounds/1/0+4/0/9.9
c_shift 10/1/0/out_of_bounds/0/0+2/0/30.1
c_sp39 54/12/0/time_up/2/0+1/0/15.0
e_sc095 10/1/1/out_of_bounds/0/1+5/0/32.0
e_sc105 10/1/0/out_of_bounds/1/0+0/0/9.6
e_lr_p 10/1/0/out_of_bounds/0/0+0/0/11.5
e_lr_m 0/0/0/out_of_bounds/1/0+3/0/None
e_tr103 20/2/0/out_of_bounds/0/0+0/0/8.5
e_tr113 20/2/0/out_of_bounds/1/1+3/0/14.1
e_sc098 20/2/0/out_of_bounds/0/0+2/0/14.2
e_sc102 20/2/0/out_of_bounds/1/0+0/0/8.2
e_lr_p05 0/0/0/out_of_bounds/0/0+1/0/None
e_lr_m05 20/2/0/time_up/1/0+0/1/90.0
e_tr1055 20/2/0/out_of_bounds/1/0+0/0/9.0
e_tr1105 20/2/0/out_of_bounds/0/0+1/0/12.9"""

def parse(block):
    d = {}
    for ln in block.splitlines():
        k, v = ln.split(None, 1)
        parts = v.strip().split("/")
        d[k] = dict(score=int(parts[0]), n=int(parts[1]), mism=int(parts[2]), term=parts[3],
                    coll=int(parts[4]), sec=parts[7])
    return d

V3M, V3R = parse(V3_MAP), parse(V3_REL)

def v3_str(d):
    return "%d/%d/%d/%s/%d/-/-/-/%s" % (d["score"], d["n"], d["mism"], d["term"], d["coll"], d["sec"])

def agg_v3(rows, keys):
    sc = [rows[k]["score"] for k in keys]
    return dict(sum=sum(sc), mean=sum(sc) / len(keys), med=statistics.median(sc),
                oob=sum(1 for k in keys if rows[k]["term"] == "out_of_bounds"))

def mine_str(r):
    sec = ("%.1f" % (r["t"] / r["n"])) if r["n"] else "None"
    return "%d/%d/%d/%s/%d/%d+%d/%d/%s" % (r["score"], r["n"], r["mism"], r["term"], r["coll"],
                                           r["bnd"], r["body"], r["stall"], sec)

def agg(rows, keys):
    sc = [rows[k]["score"] for k in keys]
    return dict(sum=sum(sc), mean=sum(sc) / len(keys), med=statistics.median(sc),
                oob=sum(1 for k in keys if rows[k]["term"] == "out_of_bounds"),
                comp=sum(rows[k]["n"] for k in keys),
                coll=sum(rows[k]["coll"] for k in keys),
                mism=sum(rows[k]["mism"] for k in keys),
                rt=sum(rows[k]["rt_comp"] for k in keys),
                rt_oob=sum(rows[k]["rt_oob"] for k in keys))

def main():
    print("### 36 条件の比較（地図基準 / 缶基準 v3 / 調整後）")
    print("| 条件 | 地図基準（v3 の表） | 地図基準（今回の再走行） | 缶基準 v3 | 調整後（缶基準 + STEER_ON） |")
    print("|---|---|---|---|---|")
    for k in ORDER:
        print("| %s | %s | %s | %s | %s |" % (k, v3_str(V3M[k]), mine_str(MINE_MAP[k]), v3_str(V3R[k]), mine_str(MINE_REL[k])))
    print()
    groups = [("(a) 地図どおり", ["a_b13", "a_b22"]),
              ("(b) j2 10 本", ["j2_s%d" % i for i in range(1, 11)]),
              ("(b) j4 10 本", ["j4_s%d" % i for i in range(1, 11)]),
              ("(c) 全体のずれ", ["c_shift", "c_sp39"]),
              ("(e) 強い 6 本", ["e_sc095", "e_sc105", "e_lr_p", "e_lr_m", "e_tr103", "e_tr113"]),
              ("(e) 弱い 6 本", ["e_sc098", "e_sc102", "e_lr_p05", "e_lr_m05", "e_tr1055", "e_tr1105"]),
              ("全部", ORDER)]
    print("| まとめ | 地図基準 合計/平均/中央値/場外 | 缶基準 v3 合計/平均/中央値/場外 | 調整後 合計/平均/中央値/場外 |")
    print("|---|---|---|---|")
    for name, keys in groups:
        a = agg(MINE_MAP, keys)
        b = agg(MINE_REL, keys)
        vb = agg_v3(V3R, keys)
        print("| %s | %.0f / %.1f / %.1f / %d | %.0f / %.1f / %.1f / %d | %.0f / %.1f / %.1f / %d |" % (
            name, a["sum"], a["mean"], a["med"], a["oob"],
            vb["sum"], vb["mean"], vb["med"], vb["oob"],
            b["sum"], b["mean"], b["med"], b["oob"]))
    print()
    print("### 往復区間（手順 12 以降）の別集計")
    print("取り違え（全 36 本）: 地図基準 %d / 調整後 %d（v3 は 2）" % (
        sum(r["mism"] for r in MINE_MAP.values()), sum(r["mism"] for r in MINE_REL.values())))
    print("衝突（全 36 本）: 地図基準 %d / 調整後 %d" % (
        sum(r["coll"] for r in MINE_MAP.values()), sum(r["coll"] for r in MINE_REL.values())))
    print("stall（全 36 本）: 地図基準 %d / 調整後 %d" % (
        sum(r["stall"] for r in MINE_MAP.values()), sum(r["stall"] for r in MINE_REL.values())))
    print("境界 # BOUNDARY / body near tape（全 36 本）: 地図基準 %d / %d、調整後 %d / %d" % (
        sum(r["bnd"] for r in MINE_MAP.values()), sum(r["body"] for r in MINE_MAP.values()),
        sum(r["bnd"] for r in MINE_REL.values()), sum(r["body"] for r in MINE_REL.values())))
    print("| 版 | 成立（往復） | 成立（全体） | 往復での場外 | 全体の場外 | 場外になった手順 |")
    print("|---|---|---|---|---|---|")
    for tag, rows in (("地図基準", MINE_MAP), ("調整後", MINE_REL)):
        rt = sum(r["rt_comp"] for r in rows.values())
        tot = sum(r["n"] for r in rows.values())
        rto = sum(1 for r in rows.values() if r["rt_oob"])
        oo = sum(1 for r in rows.values() if r["term"] == "out_of_bounds")
        steps = sorted(set(r["oob_step"] for r in rows.values() if r["oob_step"] is not None))
        print("| %s | %d | %d | %d | %d | %s |" % (tag, rt, tot, rto, oo, " ".join(map(str, steps))))
    print()
    print("### 場外になった位置")
    for tag, rows in (("地図基準", MINE_MAP), ("調整後", MINE_REL)):
        print(tag + ":")
        for k, r in sorted(rows.items(), key=lambda kv: -(kv[1]["oob"] or {}).get("t_ms", 0) if False else 0):
            o = r["oob"]
            if o:
                print("  %-10s step=%s  x=%.1f y=%.1f h=%.0f" % (k, r["oob_step"], o["x"], o["y"], o["h"]))

main()
