# sim/ シミュレーター（方式A）

`firmware/robot_main/robot_main.ino` を**書き換えずに**、PC 上で動かすシミュレーター。
ファームウェアをコピーして定数だけ置換し、Arduino API（`millis`、`digitalWrite`、
`pulseIn`、`Serial`、`Servo` など）を仮想時計で差し替えて、物理・センサ・審判の模型につなぐ。

## 動かし方（1 コマンド）

```bat
cd sim
python run.py basic
```

これで 4 シナリオ（後ろで取る ×2、速さの表 ×2）をビルド・実行し、
`../作戦/<作戦名>/結果/<日付>_<内容>/` にレポート・PNG・再生.html を書く（作戦名と内容は
`config/default.yaml` の `output`）。ビルドをやり直すときは `python run.py basic --force`。

- 必要なもの: Python 3.10（`pip install -r requirements.txt`）、MinGW g++ 13.2
  （`C:\Program Files (x86)\mingw64\bin\g++.exe`。無ければ PATH の `g++`）。
- リポジトリのパスに日本語が入っているため、g++ は **cwd=`sim/` からの相対パスだけ**で呼ぶ
  （絶対パスだとリンクで失敗する）。引数は応答ファイル `build/<variant>/compile.rsp` に書く。

### 02（前の距離センサ2個）の車体で走らせる

作戦 02 の車体（`作戦/02_前の距離センサ2個/車体/車体.md`）は、設定ファイルを替えて
ファームウェアも `robot_two_front` にすれば、同じ 1 コマンドで走る。

```bat
cd sim
python run.py basic --config config/two_front.yaml
```

結果は `../作戦/02_前の距離センサ2個/結果/<日付>_理論値の基本走行/`。
`--config` を省くと今までどおり `config/default.yaml`（01 の `robot_main`）。
距離センサの並び（位置・向き・ピン・サーボ）と、前のセンサの当たり判定の箱は
`config/two_front.yaml` に書いてある（値の出どころは車体.md）。

### シナリオごとに値を変える（ビーム幅・`no_echo_hold_ms`・定数）

`scenarios` の 1 項目に `config:` と `overrides:` を書くと、そのシナリオだけ設定と
ファームウェアの定数を変えられる。設定ファイル全体を変えるなら
`extends: two_front.yaml` の yaml を作って `--config` で選ぶ。

```yaml
scenarios:
  - name: rear_on_fwtable_beam10
    speed_table: firmware
    rear_grab: true
    config: {sonar: {beam_half_deg: 10}}      # 設定側（ビーム幅・no_echo_hold_ms など）
    overrides: {KP_STEER: 4}                  # ファームウェアの定数（ビルド時に置換）
```

`output.title` を変えると結果のフォルダ名が変わるので、基本走行を上書きしない。
例: `config/two_front_sweep.yaml`（02 のビーム幅・38ms・KP_STEER）と
`config/default_sweep.yaml`（01 のビーム幅）。

### 走行を動画のように見る

```bat
python run.py view
```

`runs/viewer.html` を作り、ブラウザーで開く（`basic` のあとにも自動で作り直す）。
シナリオを選んで再生すると、車体（真の位置と、ファームウェアが思っている推定位置）、
超音波のビームの向き、フォトセンサが黒を踏んだか、状態、得点、シリアル出力が時刻どおりに動く。
上の色帯は状態の時間帯で、クリックかドラッグでその時刻へ飛ぶ。
キー: Space 再生・停止、← → 1 秒、`[` `]` 速さ。HTML 1 個なので、そのまま班員に渡せる。

## 出力

| 場所 | 中身 |
| --- | --- |
| `../作戦/<作戦名>/結果/<日付>_<内容>/レポート.md` | レポート（結論、前提値、順番の比較、失敗の一覧） |
| 同じフォルダの `<シナリオ>_traj.png` | 軌跡（真: 実線、推定: 点線、成立の順番、衝突・境界・場外の印） |
| 同じフォルダの `<シナリオ>_states.png` | 状態の時間帯（縦線は成立） |
| 同じフォルダの `再生.html` | その回の走行の再生（アニメーション）。班員にそのまま渡せる |
| `runs/<シナリオ>/params.txt` | C++ に渡した平坦な `key=value`（yaml を展開したもの） |
| `runs/<シナリオ>/traj.csv` | 20ms ごとの真の姿勢・推定姿勢・状態・センサ値 |
| `runs/<シナリオ>/events.jsonl` | 状態遷移、成立、ノーカウント、衝突、場外、境界、watchdog、stall |
| `runs/<シナリオ>/serial.log` | `時刻[ms]\tファームウェアの Serial 出力` |
| `runs/<シナリオ>/summary.json` | 点数、成立の列、最小のすき間、推定誤差など |
| `runs/viewer.html` | 走行の再生（アニメーション）。全シナリオを 1 ファイルに埋め込み、ネットなしで開ける |

`build/` と `runs/` は生成物（`.gitignore` 済み）。残すのは `作戦/` の下の結果だけ。

## 構成

```
sim/
  config/default.yaml   前提値（値ごとに出どころのコメント）
  harness/              C++17
    Arduino.h Servo.h avr/io.h   Arduino API の宣言
    sim_api.cpp         仮想時計・ピン・Serial・Servo
    world.cpp           物理・センサ・審判
    main.cpp            firmware を #include して setup/loop を回す
    selftest.cpp        物理・センサ・審判の単体テスト用 exe
  simlib/               config / build / run / analyze / viewer（再生の HTML）
  build.py run.py       CLI
  tests/                python -m unittest discover -s tests
```

## 前提値を変える

`config/default.yaml` の値を書き換える。実測値が来たら
`config/measured_YYYYMMDD.yaml` を作り、`extends: default.yaml` と上書きしたい値だけを書く
（`run.py` の読み込み先は `paths.CONFIG`）。缶の座標・速さの表・ビーム幅などは全部ここにある。

## テスト

```bat
cd sim
python -m unittest discover -s tests
```

物理のテストは `harness/selftest.cpp` の exe（`build/selftest/selftest.exe`）を Python から呼ぶ。

## 仕様（local://sim_spec.md）から変えた点

- **`-DFIRMWARE_SRC="..."` の代わりに `-include build/<variant>/fw_path.h`** を使う。
  MinGW の応答ファイル（`@file`）では `-D` の値の引用符が落ちて `#include` が通らないため。
  `fw_path.h` の中身は `#define FIRMWARE_SRC "build/<variant>/firmware.cpp"` で、
  `main.cpp` は仕様どおり `#include FIRMWARE_SRC` する。
- `traj.csv` の `pf1/pf2/pb1/pb2` は**真の**フォトセンサの値（世界の状態）を書く。
  ファームウェアの内部の連続回数（`pfCount` など）ではない。
- サーボの同時動作は、シミュレーションでは実害が無いので**記録だけ**する（止めない）。
