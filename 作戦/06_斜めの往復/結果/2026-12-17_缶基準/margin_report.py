# margin_rows.json から、レポート用の表（余裕 − 推定位置のずれ）を作る
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
rows = json.loads((HERE / "margin_rows.json").read_text(encoding="utf-8"))
ERR = 2.08   # 推定位置のずれの見込み（作戦06 の README「最大 2.08cm」）

def tape_min(r):
    return min(r["turn_pose"], r["align"], r["leg"], r["stop"])

print("| 手順 | 缶 | 前後 | 旋回（姿勢） | 旋回（寄り） | 道 | 停止姿勢 | 缶（停止） | 缶（旋回中） | テープ最小 | テープ最小−2.08 | 場所 |")
print("| ---: | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |")
for r in rows:
    t = tape_min(r)
    print("| %d | %d | %s | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %+.2f | %s |" % (
        r["i"], r["can"], "前" if r["lead"] > 0 else "後ろ", r["turn_pose"], r["align"],
        r["leg"], r["stop"], r["stop_can"], r["cant"], t, t - ERR, r["turn_at"]))
lap = [r for r in rows if r["i"] < 12]
rt = [r for r in rows if r["i"] >= 12]
for name, rs in (("1周目", lap), ("往復", rt)):
    neg = sum(1 for r in rs if tape_min(r) - ERR < 0)
    print("%s: %d 手順のうち、テープ最小−2.08 が負 %d 個、最小 %.2f（手順 %d）、缶すき間の最小 %.2f" % (
        name, len(rs), neg, min(tape_min(r) for r in rs),
        min(rs, key=tape_min)["i"], min(min(r["stop_can"], r["cant"]) for r in rs)))
# 0.5cm 未満の所（エンジンの判定では必ず飛ぶ）
print("0.5cm 未満:", [r["i"] for r in rows if r["allmin"] < 0.5])
print("1.0cm 未満:", [r["i"] for r in rows if r["allmin"] < 1.0])
print("2.0cm 未満:", [r["i"] for r in rows if r["allmin"] < 2.0])
print("2.5cm 未満:", [r["i"] for r in rows if r["allmin"] < 2.5])
