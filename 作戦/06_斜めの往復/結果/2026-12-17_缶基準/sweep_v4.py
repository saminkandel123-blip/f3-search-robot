# 条件を指定して並列で走らせ、集計を JSON に出す（sweep.py の条件指定版）。
#   python sweep_v4.py v4 all                 … strategy_06_canrel_v4.yaml の全条件
#   python sweep_v4.py v4c1 j2_s1,j2_s4,...   … 条件名（シナリオ名の末尾）を並べて指定
# 注意: config.h の #define はこの設定では変えられない。config.h を書き換えてから走らせること。
import json, re, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
SIM = REPO / "sim"
sys.path.insert(0, str(SIM))

from simlib import paths                       # noqa: E402
from simlib.build import build_variant          # noqa: E402
from simlib.config import load_config, scenario_params  # noqa: E402
from simlib.run import run_one                 # noqa: E402

STEP_RE = re.compile(r"# next step=(\d+)")
SKIP_RE = re.compile(r"# skip step=(\d+)")
CMP_RE = re.compile(r"# complete can (\d+)")
SCORE_RE = re.compile(r"# score=(\d+)")


def scan_serial(p):
    cur = 0
    d = dict(comp_step=[], skips=[], boundary=[], body_near=[], score=0)
    if not p.exists():
        return d
    for ln in p.read_text(encoding="utf-8", errors="replace").splitlines():
        m = STEP_RE.search(ln)
        if m:
            cur = int(m.group(1)); continue
        m = SKIP_RE.search(ln)
        if m:
            d["skips"].append(int(m.group(1))); continue
        if "# complete can " in ln:
            m = CMP_RE.search(ln)
            d["comp_step"].append((cur, int(m.group(1)))); continue
        if "# BOUNDARY" in ln:
            d["boundary"].append(cur)
        elif "# body near tape" in ln:
            d["body_near"].append(cur)
        m = SCORE_RE.search(ln)
        if m:
            d["score"] = int(m.group(1))
    return d


def collect(name):
    rdir = paths.RUNS / name
    sm = json.loads((rdir / "summary.json").read_text(encoding="utf-8"))
    ser = scan_serial(rdir / "serial.log")
    oob = None
    for ln in (rdir / "events.jsonl").read_text(encoding="utf-8").splitlines():
        if '"out_of_bounds"' in ln:
            oob = json.loads(ln)
    oob_step = None
    if oob:
        timeline = []
        for ln in (rdir / "serial.log").read_text(encoding="utf-8", errors="replace").splitlines():
            m = STEP_RE.search(ln)
            if m:
                try:
                    timeline.append((float(ln.split("\t", 1)[0]), int(m.group(1))))
                except ValueError:
                    pass
        for t, st in timeline:
            if t <= oob.get("t_ms", 0):
                oob_step = st
    rt_from = 12
    comp_rt = sum(1 for s, c in ser["comp_step"] if s >= rt_from)
    return dict(name=name, score=sm["judge_score"], fw_score=sm["firmware_score"],
                n=sm["n_completions"], kinds=sm["distinct_cans"],
                term=sm["termination"], t=sm["termination_t_s"],
                coll=sm["collisions"], stall=sm["stall_count"],
                n_boundary=len(ser["boundary"]), n_body_near=len(ser["body_near"]),
                n_skip=len(ser["skips"]),
                rt_comp=comp_rt, rt_comp_tot=len(ser["comp_step"]),
                rt_boundary=sum(1 for s in ser["boundary"] if s >= rt_from),
                rt_skip=sum(1 for s in ser["skips"] if s >= rt_from),
                oob=oob, oob_step=oob_step,
                rt_oob_now=(1 if (oob and (oob_step or 0) >= rt_from) else 0))


def main(argv):
    tag = argv[1]
    which = argv[2] if len(argv) > 2 else "all"
    jobs = int(argv[3]) if len(argv) > 3 else 6
    cfgp = SIM / "config" / ("strategy_06_canrel_%s.yaml" % tag)
    cfg = load_config(cfgp)
    fw = paths.firmware_path(cfg)
    subs = None if which == "all" else which.split(",")
    sel = [sc for sc in cfg["scenarios"]
           if subs is None or any(sc["name"].endswith("_" + s) for s in subs)]
    if not sel:
        raise SystemExit("条件が無い: " + which)
    print("config:", cfgp.name, "firmware:", fw.name, "scenarios:", len(sel), flush=True)
    todo = []
    for sc in sel:
        flat, ov = scenario_params(cfg, sc)
        todo.append((sc["name"], flat, ov))
    variants = {}
    for name, flat, ov in todo:
        key = tuple(sorted(ov.items()))
        if key not in variants:
            variants[key] = build_variant(ov, fw=fw)
    print("builds:", len(variants), flush=True)
    by_key = {key: exe for key, (vid, exe) in variants.items()}
    results = {}

    def work(item):
        name, flat, ov = item
        exe = by_key[tuple(sorted(ov.items()))]
        return name, run_one(exe, name, flat)

    with ThreadPoolExecutor(max_workers=jobs) as ex:
        for name, summary in ex.map(work, todo):
            print("[%s] %s score=%d n=%d term=%s" % (tag, name, summary["judge_score"],
                  summary["n_completions"], summary["termination"]), flush=True)
            results[name] = summary
    rows = [collect(n) for n in [t[0] for t in todo]]
    outp = HERE / ("runs_%s_%s.json" % (tag, which if which == "all" else "screen"))
    payload = dict(tag=tag, which=which, cfg=str(cfgp), firmware=str(fw),
                   config_h=(fw.parent / "config.h").read_text(encoding="utf-8"),
                   rows=rows)
    outp.write_text(json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8")
    term = {}
    for r in rows:
        term[r["term"]] = term.get(r["term"], 0) + 1
    print(json.dumps(dict(n=len(rows), term=term, oob=sum(1 for r in rows if r["term"] == "out_of_bounds"),
                          score=sum(r["score"] for r in rows),
                          comp=sum(r["n"] for r in rows),
                          rt_comp=sum(r["rt_comp"] for r in rows),
                          rt_oob=sum(1 for r in rows if r["oob"] and r["oob"].get("t_ms", 0) > 0)),
                     ensure_ascii=False), flush=True)
    print("out:", outp, flush=True)


if __name__ == "__main__":
    main(sys.argv)
