"""走らせている間のシリアル出力を全部ファイルに残す（Windows のコマンドプロンプト用）。

作戦04（strategy_04_pocket Rev.0.2 以降、MODE_RUN、LOG_VERBOSE=true）のログを取るためのもの。
    python run_log.py COM12
で開き、受け取った行を「PC の時刻<TAB>行」の形で
    作戦/04_ポケット往復/ログ/YYYY-MM-DD_HHMMSS.log
に書く（フォルダが無ければ作る）。画面にも同じ行を出す。Ctrl+C で終わる。

- 速さは 500000bps（スケッチの SERIAL_BAUD）。MODE_SENSOR や LOG_VERBOSE=false のスケッチは
  115200bps なので、そのときは  python run_log.py COM12 115200
- IDE のシリアルモニタは閉じておく（同じポートは1つのプログラムしか開けない）。
- ポートを開くと UNO はリセットされる（DTR）。ロボットの millis はここで 0 から始まる。
  「H,strategy_04_pocket,...」の行が出てから走らせる。
- USB ケーブルはつないだまま走らせる。ケーブルが車体を引っぱらないように持つ。
- 1行ごとに flush するので、途中でケーブルが抜けてもそこまでは残る。
- 読み方は log_decode.py（行の種類ごとの CSV に分ける）。
"""
import datetime
import pathlib
import sys

import serial

port = sys.argv[1] if len(sys.argv) > 1 else "COM12"
baud = int(sys.argv[2]) if len(sys.argv) > 2 else 500000
out_dir = pathlib.Path(__file__).resolve().parents[2] / "作戦" / "04_ポケット往復" / "ログ"
out_dir.mkdir(parents=True, exist_ok=True)
out_path = out_dir / (datetime.datetime.now().strftime("%Y-%m-%d_%H%M%S") + ".log")

ser = serial.Serial(port, baud, timeout=0.5)
print(f"{port}（{baud}bps）を読んでいます。保存先: {out_path}（Ctrl+C で終わり）")
n = 0
with open(out_path, "w", encoding="utf-8", newline="\n") as f:
    try:
        while True:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", "replace").rstrip("\r\n")
            stamp = datetime.datetime.now().isoformat(timespec="milliseconds")
            f.write(f"{stamp}\t{line}\n")
            f.flush()
            n += 1
            print(line)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
print(f"{n} 行を保存しました: {out_path}")
