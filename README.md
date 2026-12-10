# F3班 探索ロボット（電気電子情報通信実験A・B「コンテスト」2026）

Arduino UNO で動く探索ロボットのプログラムと、競技ルール・車体の仕様・作戦をまとめたリポジトリ。
シミュレーションを別のエージェントに頼めるように、必要な前提を `docs/` に全部書いてある。

## 最初に読む順番

| 順 | ファイル | 中身 |
| --- | --- | --- |
| 1 | [AGENTS.md](AGENTS.md) | エージェントと班員の作業ルール（必読） |
| 2 | [docs/RULES.md](docs/RULES.md) | 競技ルール。公式（実施要項 rev1.2）と、班の想定・未確認の点を分けて書いた |
| 3 | [docs/FIELD.md](docs/FIELD.md) | フィールドの座標系、缶12個と経由点の座標 |
| 4 | [docs/ROBOT.md](docs/ROBOT.md) | 車体の寸法、センサの位置、ピン割り当て、速さ（実測前の仮の値を含む） |
| 5 | [docs/STRATEGY.md](docs/STRATEGY.md) | 作戦5（外周右回り + 真後ろが近いときだけ後ろで取る）と完了の判定 |
| 6 | [docs/SIMULATION.md](docs/SIMULATION.md) | シミュレーションの依頼内容（何を作り、何を調べ、何を出すか） |
| 参考 | [docs/team_shared_doc.md](docs/team_shared_doc.md) | 班共有資料の写し（2026-12-10時点）。上の各ファイルの元になった資料 |

## フォルダ構成

```
AGENTS.md                 作業ルール（CLAUDE.md からも読み込む）
docs/                     ルール・仕様・作戦・シミュレーションの依頼
firmware/robot_main/      本番スケッチ（Arduino UNO）
sim/                      シミュレーター（これから作る）
sim/results/              シミュレーションの結果とレポート
```

## 今の状態（2026-12-10）

- `firmware/robot_main/robot_main.ino` は Rev.0.2。UNO 向けのコンパイルは通るが、**実機では未確認**。定数の多くは【仮】で、実機の実測値に置き換える予定。
- 12/10 に配線を変更した: 後ろのサーボを D9、後ろの距離センサの Trig を A5（D19）に入れ替えた。
- 以前のシミュレーター（12/9 に PC 上で作ったもの）は残っていない。`sim/` に作り直す。
- 先頭の `MODE` は `MODE_SENSOR`（センサ表示だけ、モータは回らない）になっている。

## コンパイル

```sh
arduino-cli lib install Servo          # 初回だけ
arduino-cli compile -b arduino:avr:uno firmware/robot_main
# 書き込みはコンパイルと同時に行う（別ボード用のキャッシュを書かないため）
arduino-cli compile -u -b arduino:avr:uno -p <ポート> firmware/robot_main
```

## 入れていないもの

学校の配布資料（実施要項、実験・製作の手引き、部品リストなどの PDF）は、配布範囲が受講者に限られるため入れていない。
必要な内容は出典のページ番号付きで `docs/` に書き写してある。
