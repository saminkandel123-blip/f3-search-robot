# F3班 探索ロボット（電気電子情報通信実験A・B「コンテスト」2026）

Arduino UNO で動く探索ロボットのプログラムと、競技ルール・車体の仕様・作戦をまとめたリポジトリ。
シミュレーションを別のエージェントに頼めるように、必要な前提を `docs/` に全部書いてある。

## 最初に読む順番

| 順 | ファイル | 中身 |
| --- | --- | --- |
| 0 | [docs/handoff/2026-12-15.md](docs/handoff/2026-12-15.md) | 最新の作業状況（12/15 の部品チェックの結果、距離センサの不具合と次の手順） |
| 1 | [AGENTS.md](AGENTS.md) | エージェントと班員の作業ルール（必読） |
| 0 | [docs/COMMON.md](docs/COMMON.md) | 全作戦に共通の前提と注意（12/16 のフォトセンサのピン入れ替え、実測値、車体とフィールドの制約、完了の条件） |
| 2 | [docs/RULES.md](docs/RULES.md) | 競技ルール。公式（実施要項 rev1.2）と、班の想定・未確認の点を分けて書いた |
| 3 | [docs/FIELD.md](docs/FIELD.md) | フィールドの座標系、缶12個と経由点の座標 |
| 4 | [docs/ROBOT.md](docs/ROBOT.md) | 車体の寸法、センサの位置、ピン割り当て、速さ（実測前の仮の値を含む） |
| 5 | [docs/STRATEGY.md](docs/STRATEGY.md) | 作戦5（外周右回り + 真後ろが近いときだけ後ろで取る）と完了の判定 |
| 6 | [docs/SIMULATION.md](docs/SIMULATION.md) | シミュレーションの依頼内容（何を作り、何を調べ、何を出すか） |
| 7 | [docs/SENSORS.md](docs/SENSORS.md) | センサ（HC-SR04・RPR-220＋74HC14・SG-90）と缶・フィールド素材の性質。ネットで調べた値（出どころ付き）と実機で測ること |
| 8 | [docs/ARDUINO.md](docs/ARDUINO.md) | Arduino UNO とライブラリの振る舞い（pulseIn・millis・PWM・Servo・Serial・計算時間・SRAM）、arduino-cli の入れ方、シミュレーターの `timing` との照合 |
| 参考 | [docs/team_shared_doc.md](docs/team_shared_doc.md) | 班共有資料（最新版の写し）。上の各ファイルの元になった資料 |
| 参考 | [docs/power/](docs/power/) | 電源基板の製作ガイドと、電源基板から各部品への配線ガイド（HTML。ブラウザで開く） |

## フォルダ構成

```
AGENTS.md                 作業ルール（CLAUDE.md からも読み込む）
docs/                     ルール・仕様・作戦・シミュレーションの依頼
docs/handoff/             作業の引き継ぎメモ（日付ごと）
docs/power/               電源基板の製作ガイド・電源配線ガイド
firmware/robot_main/      本番スケッチ（Arduino UNO）
firmware/diag/            不具合を調べるための診断用スケッチ（本番ではない）
sim/                      シミュレーター（動かし方は sim/README.md）
作戦/                     作戦ごとのフォルダ。作戦の中身とシミュレーションの結果・再生.html
```

## 今の状態（2026-12-15）

- `firmware/robot_main/robot_main.ino` は Rev.0.6（12/16 サーボの正面・向き・振れる範囲を実測値に）。UNO 向けのコンパイルは通る。実機への書き込みと走らせての確認はまだ。定数の多くは【仮】で、実機の実測値に置き換える予定。
- 12/15 の変更: TB6612 の JP1 が短絡してあるので STBY はソフトで操作しない（D3 は空き）。サーボは基板にぶつかるので 30〜150度（正面±60°）に制限した。
- 12/16 の変更: 部品チェックで前後の距離センサ・フォトセンサ4個が動くことを確かめた。モータの左右のピンを入れ替え（右 D5/A0/A1、左 D6/A2/A3）、INVERT_L・INVERT_R を true にした。サーボの正面（前 100・後ろ 82）と振れる範囲（前 20〜180、後ろ 22〜142）を実測値にし、前の広い首振りを ±80° にした。走る速さの実測は docs/ROBOT.md。
- 12/15 の部品チェック: アラーム・フォトセンサ4個・モータ・サーボ2個は動いた。**距離センサは前後とも反応しない（未解決）**。詳しくは [docs/handoff/2026-12-15.md](docs/handoff/2026-12-15.md)。
- 12/10 に配線を変更した: 後ろのサーボを D9、後ろの距離センサの Trig を A5（D19）に入れ替えた。
- シミュレーターを `sim/` に作り直した（12/10、ファームウェアをそのまま PC で動かす方式）。結果は `作戦/` に作戦ごとに置く。
- 機体についてネットで調べた結果を `docs/SENSORS.md`（距離センサ・フォトセンサ・サーボ）と `docs/ARDUINO.md`（Arduino UNO とライブラリの振る舞い）にまとめた（12/11）。シミュレーターの値と合わない点は各ファイルの「シミュレーター」の章にある（直すのは別の作業）。
- 先頭の `MODE` は `MODE_SENSOR`（センサ表示だけ、モータは回らない）になっている。

## コンパイル

この PC には `arduino-cli` が PATH に入っていない。入れ方（`%LOCALAPPDATA%\ArduinoCLI` に置いた手順）と、本番の `MODE_RUN` でサイズを測る方法は [docs/ARDUINO.md](docs/ARDUINO.md) 第8節にある。

```sh
arduino-cli lib install Servo          # 初回だけ
arduino-cli compile -b arduino:avr:uno firmware/robot_main
# 書き込みはコンパイルと同時に行う（別ボード用のキャッシュを書かないため）
arduino-cli compile -u -b arduino:avr:uno -p <ポート> firmware/robot_main
```

## 入れていないもの

学校の配布資料（実施要項、実験・製作の手引き、部品リストなどの PDF）は、配布範囲が受講者に限られるため入れていない。
必要な内容は出典のページ番号付きで `docs/` に書き写してある。
部品チェック用のスケッチ（配布サンプル sketch1〜6 のピンを班の割り当てに変えただけのもの）も、同じ理由で入れていない。
