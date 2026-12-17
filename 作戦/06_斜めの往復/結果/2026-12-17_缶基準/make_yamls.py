# 比較用の yaml を作る。既存の strategy_06_canrel.yaml（缶基準）と
# strategy_06_canrel_map.yaml（地図基準）の条件をそのまま写し、名前・firmware・title だけ変える。
#   既存のファイルは読むだけで、書き換えない（出すのは strategy_06_canrel_t*.yaml だけ）。
#   python make_yamls.py
import re
from pathlib import Path

CFG = Path(__file__).resolve().parents[4] / "sim" / "config"
REL = CFG / "strategy_06_canrel.yaml"
MAP = CFG / "strategy_06_canrel_map.yaml"
FW_REL = "firmware/strategy_06_canrel/strategy_06_canrel.ino"
FW_MAP = "firmware/strategy_06_diagonal/strategy_06_diagonal.ino"
TAGS = ["t0", "t1", "t2", "t3", "t4", "t5", "t6", "t7", "t8", "t9", "t10"]

def split(p):
    txt = p.read_text(encoding="utf-8")
    head, sc = txt.split("scenarios:", 1)
    return head, sc.strip("\n").splitlines()

def make(src, tag, fw, note):
    head, lines = split(src)
    body = []
    for ln in lines:
        body.append(re.sub(r"name: c06t_%s_" % tag, "name: c06t_%s_" % tag,
                  re.sub(r"name: cr2_(rel|map)_", "name: c06t_%s_" % tag, ln)))
    out_lines = []
    for ln in head.splitlines():
        if ln.startswith("firmware:"):
            ln = "firmware: " + fw
        elif ln.strip().startswith("title:"):
            ln = "  title: 缶基準/Tune06Canrel/" + tag
        out_lines.append(ln)
    # 先頭の説明は元のファイルのまま（どの条件かはそちらを見る）。ここでは用途だけ足す
    out_lines.insert(1, "#   %s（2026-12-17 缶基準の調整用。条件は元のファイルと同じ、名前と title だけ違う）" % note)
    out_lines.append("")
    out_lines.append("scenarios:")
    out_lines.extend(body)
    out = CFG / ("strategy_06_canrel_%s.yaml" % tag)
    out.write_text("\n".join(out_lines) + "\n", encoding="utf-8", newline="\n")
    print("wrote", out.name, "scenarios:", len(body))

if __name__ == "__main__":
    for t in TAGS:
        make(REL, t, FW_REL, "缶基準 " + t)
    make(MAP, "t_map", FW_MAP, "地図基準")
