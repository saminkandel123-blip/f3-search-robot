# 追加のシードで STEER_ON の有無を確かめる yaml を作る（本番の 36 条件とは別）。
#   python make_yaml_seeds.py v4seed "2026-12-17_缶基準/v4_シード追加"
#     … strategy_06_canrel_v4seed.yaml（j2・j4 のシード 11〜20、20 本）
# 条件は strategy_06_canrel_t10.yaml の j2_s1・j4_s1 の行の seed だけを 11〜20 に変えて作る。
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
CFG = REPO / "sim" / "config"
SRC = CFG / "strategy_06_canrel_t10.yaml"

HEAD = """# 2026-12-17 缶基準/v4: STEER_ON の有無を追加のシードで確かめる（本番の 36 条件とは別）。
#   j2（can_jitter 2cm）と j4（4cm）のシード 11〜20 の 20 本。条件は t10 の j2_s1・j4_s1 と同じ。
#   作ったのは make_yaml_seeds.py。走行は sim/runs/%s*/。
extends: strategy_06.yaml

firmware: firmware/strategy_06_canrel/strategy_06_canrel.ino

output:
  strategy: 06_斜めの往復
  title: %s

scenarios:
"""


def main(tag, title):
    txt = SRC.read_text(encoding="utf-8").splitlines()
    tmpl = {}
    for ln in txt:
        if "name: c06t_t10_j2_s1," in ln:
            tmpl["j2"] = ln
        elif "name: c06t_t10_j4_s1," in ln:
            tmpl["j4"] = ln
    out = [HEAD % (tag, title)]
    for kind in ("j2", "j4"):
        base = tmpl[kind]
        for seed in range(11, 21):
            ln = base.strip()
            if ln.startswith("- "):
                ln = ln[2:].strip()
            ln = ln.replace("name: c06t_t10_%s_s1," % kind, "name: c06v4_%s_%s_s%d," % (tag, kind, seed))
            ln = ln.replace("seed: 1,", "seed: %d," % seed)
            out.append("  - " + ln)
    name = "strategy_06_canrel_%s.yaml" % tag
    (CFG / name).write_text("\n".join(out) + "\n", encoding="utf-8", newline="\n")
    print("wrote", name, "scenarios:", len(out) - len(HEAD.splitlines()))


main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "2026-12-17_缶基準/v4_%s" % sys.argv[1])
