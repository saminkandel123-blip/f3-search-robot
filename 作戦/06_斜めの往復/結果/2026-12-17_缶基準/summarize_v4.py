# v4 の比較表を作る。地図基準 = runs_t_map_all.json、v3 調整後 = runs_t10_all.json、v4 = runs_v4_all.json。
#   python summarize_v4.py            … 表・群別・往復区間・場外の場所
#   python summarize_v4.py <json>     … 追加の版（案）を 4 列目に足す
import json, re, statistics, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
SIM = REPO / "sim"

STEP_RE = re.compile(r"# next step=(\d+)")
CMP_RE = re.compile(r"# complete can (\d+)")
RT_FROM = 12


def read_run(name):
    rdir = SIM / "runs" / name
    sm = json.loads((rdir / "summary.json").read_text(encoding="utf-8"))
    bnd = body = 0
    skips = []
    timeline = []
    comp_step = []
    cur = 0
    for ln in (rdir / "serial.log").read_text(encoding="utf-8", errors="replace").splitlines():
        m = STEP_RE.search(ln)
        if m:
            cur = int(m.group(1))
            try:
                timeline.append((float(ln.split("\t", 1)[0]), cur))
            except ValueError:
                pass
            continue
        if "# skip step=" in ln:
            skips.append(cur)
            continue
        if "# complete can " in ln:
            comp_step.append(cur)
            continue
        if "# BOUNDARY" in ln:
            bnd += 1
        elif "# body near tape" in ln:
            body += 1
    evs = [json.loads(l) for l in (rdir / "events.jsonl").read_text(encoding="utf-8").splitlines() if l.strip()]
    states = [(e["t_ms"], e.get("to"), e.get("target")) for e in evs if e["type"] == "state"]
    tgt = [(t, g) for t, _, g in states if g is not None]
    jc = [e for e in evs if e["type"] == "judge_complete"]
    mism = 0
    for c in jc:
        last = None
        for t, g in tgt:
            if t <= c["t_ms"]:
                last = g
        if last is not None and last != c["can"]:
            mism += 1
    # 往復の成立は events の judge_complete の時刻で数える（v4 は LOG_DETAIL が既定 false で
    #   "# complete can" を出さないため、serial からは数えられない）。前回の summarize.py と同じ数え方。
    t_rt = None
    for t, st in timeline:
        if st >= RT_FROM:
            t_rt = t
            break
    rt_comp = sum(1 for c in jc if t_rt is not None and c["t_ms"] > t_rt)
    oob = next((e for e in evs if e["type"] == "out_of_bounds"), None)
    oob_step = oob_state = oob_tgt = None
    if oob:
        for t, st in timeline:
            if t <= oob["t_ms"]:
                oob_step = st
        for t, to, g in states:
            if t <= oob["t_ms"]:
                oob_state, oob_tgt = to, g
    return dict(name=name, score=sm["judge_score"], n=sm["n_completions"], term=sm["termination"],
                t=sm["termination_t_s"], coll=sm["collisions"], stall=sm["stall_count"],
                bnd=bnd, body=body, skips=len(skips), mism=mism,
                rt_comp=rt_comp, comp_step=comp_step,
                rt_skip=sum(1 for s in skips if s >= RT_FROM),
                oob=oob, oob_step=oob_step, oob_state=oob_state, oob_tgt=oob_tgt,
                rt_oob=1 if (oob and oob_step is not None and oob_step >= RT_FROM) else 0)


def load(f):
    d = {}
    for r in json.loads((HERE / f).read_text(encoding="utf-8"))["rows"]:
        key = re.sub(r"^c06t_t(_map|10)_", "", r["name"])
        key = re.sub(r"^c06v4_(c\d+_)?", "", key)
        d[key] = read_run(r["name"])
    return d


MAP = load("runs_t_map_all.json")
V3 = load("runs_t10_all.json")
V4 = load("runs_v4_all.json")
EXTRA = load(sys.argv[1]) if len(sys.argv) > 1 else None
ORDER = list(MAP)

GROUPS = [("(a) 地図どおり", ["a_b13", "a_b22"]),
          ("(b) j2 10 本", ["j2_s%d" % i for i in range(1, 11)]),
          ("(b) j4 10 本", ["j4_s%d" % i for i in range(1, 11)]),
          ("(c) 全体のずれ", ["c_shift", "c_sp39"]),
          ("(e) 強い 6 本", ["e_sc095", "e_sc105", "e_lr_p", "e_lr_m", "e_tr103", "e_tr113"]),
          ("(e) 弱い 6 本", ["e_sc098", "e_sc102", "e_lr_p05", "e_lr_m05", "e_tr1055", "e_tr1105"]),
          ("全 36 本", ORDER)]


def row(r):
    # 得点 / 成立 / 取り違え / 終わり方 / 衝突 / 境界+body near tape / skip step の数 / stall / 1 個あたりの秒
    sec = ("%.1f" % (r["t"] / r["n"])) if r["n"] else "None"
    return "%d/%d/%d/%s/%d/%d+%d/%d/%d/%s" % (r["score"], r["n"], r["mism"], r["term"], r["coll"],
                                              r["bnd"], r["body"], r["skips"], r["stall"], sec)


def agg(rows, keys):
    sc = [rows[k]["score"] for k in keys]
    return dict(sum=sum(sc), mean=sum(sc) / len(keys), med=statistics.median(sc),
                oob=sum(1 for k in keys if rows[k]["term"] == "out_of_bounds"))


def total(rows):
    ks = list(rows)
    return dict(sum=sum(rows[k]["score"] for k in ks),
                mean=sum(rows[k]["score"] for k in ks) / len(ks),
                med=statistics.median([rows[k]["score"] for k in ks]),
                oob=sum(1 for k in ks if rows[k]["term"] == "out_of_bounds"),
                comp=sum(rows[k]["n"] for k in ks),
                mism=sum(rows[k]["mism"] for k in ks),
                coll=sum(rows[k]["coll"] for k in ks),
                stall=sum(rows[k]["stall"] for k in ks),
                skip=sum(rows[k]["skips"] for k in ks),
                bnd=sum(rows[k]["bnd"] for k in ks),
                body=sum(rows[k]["body"] for k in ks),
                rt=sum(rows[k]["rt_comp"] for k in ks),
                rt_oob=sum(1 for k in ks if rows[k]["rt_oob"]),
                rt_skip=sum(rows[k]["rt_skip"] for k in ks),
                t180=sum(1 for k in ks if rows[k]["t"] and rows[k]["t"] >= 179.9),
                stuck=sum(1 for k in ks if rows[k]["t"] and rows[k]["t"] >= 179.9 and rows[k]["n"] <= 2))


def main():
    print("### 全条件")
    head = "| 条件 | 地図基準 | v3 調整後 | v4 |"
    sep = "|---|---|---|---|"
    if EXTRA:
        head += " 案 |"
        sep += "---|"
    print(head)
    print(sep)
    for k in ORDER:
        line = "| %s | %s | %s | %s |" % (k, row(MAP[k]), row(V3[k]), row(V4[k]))
        if EXTRA:
            line = line[:-2] + " " + row(EXTRA[k]) + " |"
        print(line)
    print()
    print("### 群別（合計 / 平均 / 中央値 / 場外）")
    head = "| 群 | 地図基準 | v3 調整後 | v4 |"
    sep = "|---|---|---|---|"
    if EXTRA:
        head += " 案 |"
        sep += "---|"
    print(head)
    print(sep)
    for name, keys in GROUPS:
        cells = []
        for rows in (MAP, V3, V4, EXTRA):
            if rows is None:
                continue
            a = agg(rows, keys)
            cells.append("%.0f / %.1f / %.1f / %d" % (a["sum"], a["mean"], a["med"], a["oob"]))
        print("| %s | %s |" % (name, " | ".join(cells)))
    print()
    print("### 群別の内訳（成立 / 取り違え / skip / stall / 場外 / 180 秒で 2 個以下）")
    head = "| 群 | 地図基準 | v3 調整後 | v4 |"
    sep = "|---|---|---|---|"
    if EXTRA:
        head += " 案 |"
        sep += "---|"
    print(head)
    print(sep)
    for name, keys in GROUPS:
        cells = []
        for rows in (MAP, V3, V4, EXTRA):
            if rows is None:
                continue
            t = total({k: rows[k] for k in keys})
            cells.append("%d / %d / %d / %d / %d / %d" % (
                t["comp"], t["mism"], t["skip"], t["stall"], t["oob"], t["stuck"]))
        print("| %s | %s |" % (name, " | ".join(cells)))
    print()
    print("### 36 本の合計")
    head = "| 項目 | 地図基準 | v3 調整後 | v4 |"
    sep = "|---|---:|---:|---:|"
    if EXTRA:
        head += " 案 |"
        sep += "---:|"
    print(head)
    print(sep)
    T = [total(x) for x in (MAP, V3, V4, EXTRA) if x is not None]
    for key, label in [("comp", "成立"), ("mism", "取り違え"), ("coll", "衝突"), ("stall", "stall"),
                       ("bnd", "# BOUNDARY"), ("body", "# body near tape"), ("skip", "skip step の合計"),
                       ("oob", "場外（本）"), ("t180", "終了が 180 秒の本数"),
                       ("stuck", "180 秒で 2 個以下の本数"),
                       ("rt", "成立（往復）"), ("rt_oob", "場外（往復）"), ("rt_skip", "skip（往復）"),
                       ("mean", "得点の平均")]:
        if key == "mean":
            print("| %s | %s |" % (label, " | ".join("%.1f" % t[key] for t in T)))
        else:
            print("| %s | %s |" % (label, " | ".join(str(t[key]) for t in T)))
    print()
    print("### 往復区間（手順 12 以降）の別集計")
    print("| 版 | 往復での成立 | 全体の成立 | 往復での場外 | 全体の場外 | 往復での skip |")
    print("|---|---:|---:|---:|---:|---:|")
    for tag, rows in (("地図基準", MAP), ("v3 調整後", V3), ("v4", V4), ("案", EXTRA)):
        if rows is None:
            continue
        t = total(rows)
        print("| %s | %d | %d | %d | %d | %d |" % (tag, t["rt"], t["comp"], t["rt_oob"], t["oob"], t["rt_skip"]))
    print()
    print("### 場外の場所（x, y, 直前の状態, 手順, target）")
    for tag, rows in (("地図基準", MAP), ("v3 調整後", V3), ("v4", V4), ("案", EXTRA)):
        if rows is None:
            continue
        print("- " + tag)
        for k in ORDER:
            r = rows[k]
            if r["oob"]:
                o = r["oob"]
                print("  - %s: (%.1f, %.1f) %s step=%s target=%s" % (
                    k, o["x"], o["y"], r["oob_state"], r["oob_step"], r["oob_tgt"]))
    print()
    print("### 場外になった手順")
    for tag, rows in (("地図基準", MAP), ("v3 調整後", V3), ("v4", V4), ("案", EXTRA)):
        if rows is None:
            continue
        steps = sorted(set(r["oob_step"] for r in rows.values() if r["oob_step"] is not None))
        print("%s: %s" % (tag, " ".join(map(str, steps))))
    if EXTRA:
        print()
        print("### 追加の版の合計")
        for key, label in [("sum", "得点"), ("mean", "平均"), ("oob", "場外"), ("comp", "成立"),
                           ("mism", "取り違え"), ("skip", "skip"), ("t180", "180 秒"),
                           ("rt", "成立（往復）"), ("rt_oob", "場外（往復）")]:
            t = total(EXTRA)
            print("%s: %s" % (label, ("%.1f" % t[key]) if key == "mean" else t[key]))


main()
