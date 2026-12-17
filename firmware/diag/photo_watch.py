"""フォトセンサ4個の白黒をその場で見る（Windows のコマンドプロンプト用）。

ロボットに MODE_SENSOR のスケッチ（robot_main など）を入れておき、
    python photo_watch.py COM12
で開く。0.2秒ごとに1行、黒は ■、白は □ で出す。白黒が変わった行には「←」と、
そのセンサが変わった回数を付ける。Ctrl+C で終わる。IDE のシリアルモニタは閉じておく。
"""
import os
import re
import sys
import time

import serial

os.system("")  # コマンドプロンプトで色の指定を使えるようにする
BLACK = "\033[30;47m"
RESET = "\033[0m"
NAMES = ["PF1 前左", "PF2 前右", "PB1 後左", "PB2 後右"]
LINE = re.compile(r"PF1:(\d) PF2:(\d) PB1:(\d) PB2:(\d) dF:(\S+) dB:(\S+)")

port = sys.argv[1] if len(sys.argv) > 1 else "COM12"
ser = serial.Serial(port, 115200, timeout=0.5)
print(f"{port} を読んでいます（Ctrl+C で終わり）")
print("時刻          " + "  ".join(NAMES) + "   前の距離  後ろの距離")
last = None
flips = [0, 0, 0, 0]
try:
    while True:
        m = LINE.match(ser.readline().decode("utf-8", "replace").strip())
        if not m:
            continue
        st = [v == "1" for v in m.groups()[:4]]
        cells = []
        for i, black in enumerate(st):
            changed = last is not None and black != last[i]
            if changed:
                flips[i] += 1
            mark = f"{BLACK} ■黒 {RESET}" if black else " □白 "
            cells.append(f"{mark}{'←' + str(flips[i]) if changed else '':<4}")
        t = time.strftime("%H:%M:%S") + f".{int(time.time() * 10) % 10}"
        print(f"{t}    " + "    ".join(cells) + f"   {m.group(5):>6}  {m.group(6):>6}")
        last = st
except KeyboardInterrupt:
    print("変わった回数: " + "、".join(f"{n} {c}回" for n, c in zip(NAMES, flips)))
