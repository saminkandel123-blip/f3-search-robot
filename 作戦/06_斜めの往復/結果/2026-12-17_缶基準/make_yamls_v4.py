# 2026-12-17 缶基準/v4 の比較用 yaml を作る。
#   条件は strategy_06_canrel_t10.yaml（前回の本番 36 条件）をそのまま写し、
#   シナリオ名・title・overrides だけ変える。元のファイルは読むだけで書き換えない。
#     python make_yamls_v4.py                     … strategy_06_canrel_v4.yaml（本番、名前 c06v4_<条件>）
#     python make_yamls_v4.py c1 "TURN_GUARD: false" … strategy_06_canrel_v4c1.yaml（案 c1、名前 c06v4_c1_<条件>）
#   overrides に足せるのは sim が const を置換できる名前だけ（build.apply_overrides）。
#   config.h の #define を変える案は、config.h を書き換えてから走らせる。
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
CFG = REPO / "sim" / "config"
SRC = CFG / "strategy_06_canrel_t10.yaml"
HEAD_NOTE = (
    "# 2026-12-17 缶基準/v4: エンジン v4（firmware/strategy_06_canrel）を、前回と同じ 36 条件で走らせる。\n"
    "#   条件は sim/config/strategy_06_canrel_t10.yaml と同一（名前だけ %s に変えた）。\n"
    "#   作ったのは make_yamls_v4.py。走行は sim/runs/%s*/。\n"
)


def make(tag, title, extra_ov):
    txt = SRC.read_text(encoding="utf-8")
    head, sc = txt.split("scenarios:", 1)
    prefix = "c06v4_%s_" % tag if tag else "c06v4_"
    ov_old = "overrides: {MODE: MODE_RUN}"
    ov_new = "overrides: {MODE: MODE_RUN%s}" % (", " + extra_ov if extra_ov else "")
    out = [HEAD_NOTE % (prefix, prefix)]
    for ln in head.splitlines():
        if ln.strip().startswith("title:"):
            ln = "  title: " + title
        out.append(ln)
    out.append("scenarios:")
    n = 0
    for ln in sc.strip("\n").splitlines():
        ln = ln.replace("name: c06t_t10_", "name: " + prefix)
        if extra_ov:
            if ov_old not in ln:
                raise SystemExit("overrides の形が違う: " + ln)
            ln = ln.replace(ov_old, ov_new)
        out.append(ln)
        n += 1
    name = "strategy_06_canrel_v4%s.yaml" % tag
    (CFG / name).write_text("\n".join(out) + "\n", encoding="utf-8", newline="\n")
    print("wrote", name, "scenarios:", n)


if __name__ == "__main__":
    if len(sys.argv) == 1:
        make("", "2026-12-17_缶基準/v4_本番", "")
    else:
        tag = sys.argv[1]
        extra = sys.argv[2] if len(sys.argv) > 2 else ""
        make(tag, "2026-12-17_缶基準/v4_%s" % tag, extra)
