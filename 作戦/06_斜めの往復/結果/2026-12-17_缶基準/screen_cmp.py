# 選別（少ない条件）の比較。基準 = runs_v4_all.json の同じ条件、案 = 引数の json。
#   python screen_cmp.py runs_v4c1_screen.json [runs_v4c2_screen.json ...]
import json, re, statistics, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent


def load(f):
    d = {}
    for r in json.loads((HERE / f).read_text(encoding="utf-8"))["rows"]:
        key = re.sub(r"^c06v4_(c\d+_)?", "", r["name"])
        sec = (r["t"] / r["n"]) if r["n"] else None
        d[key] = dict(name=r["name"], score=r["score"], n=r["n"], term=r["term"],
                      coll=r["coll"], stall=r["stall"], bnd=r["n_boundary"],
                      body=r["n_body_near"], skip=r["n_skip"],
                      oob=r["oob"], oob_step=r["oob_step"], sec=sec,
                      mism=None)
    return d


BASE = load("runs_v4_all.json")


def line(rows, k):
    r = rows[k]
    return "%d/%d/%s/%d/%d+%d/%d" % (r["score"], r["n"], r["term"][:5], r["coll"], r["bnd"], r["body"], r["skip"])


def main():
    for f in sys.argv[1:]:
        rows = load(f)
        keys = list(rows)
        print("### " + f)
        print("| 条件 | v4 | 案 | 差 |")
        print("|---|---|---|---|")
        for k in keys:
            b, c = BASE[k], rows[k]
            print("| %s | %s | %s | %+d |" % (k, line(BASE, k), line(rows, k), c["score"] - b["score"]))
        bs = sum(BASE[k]["score"] for k in keys)
        cs = sum(rows[k]["score"] for k in keys)
        print("合計点: v4 %d → 案 %d (%+d)" % (bs, cs, cs - bs))
        print("場外: %d → %d、成立: %d → %d、skip: %d → %d、衝突: %d → %d" % (
            sum(1 for k in keys if BASE[k]["term"] == "out_of_bounds"),
            sum(1 for k in keys if rows[k]["term"] == "out_of_bounds"),
            sum(BASE[k]["n"] for k in keys), sum(rows[k]["n"] for k in keys),
            sum(BASE[k]["skip"] for k in keys), sum(rows[k]["skip"] for k in keys),
            sum(BASE[k]["coll"] for k in keys), sum(rows[k]["coll"] for k in keys)))
        print()


main()
