# 診断用スケッチ（班の本番コードではない）

本番の作業ルール（AGENTS.md の3章）は `firmware/robot_main/` 用で、ここのスケッチは対象外（`delay()` も使っている）。

2026-12-15 に距離センサが反応しない原因を調べるために使ったもの。書き込みは
`arduino-cli compile -u -p /dev/cu.usbmodem1401 -b arduino:avr:uno firmware/diag/<フォルダ>`、
出力は `python3 -I read_serial.py <秒数> [ポート]` で読む（IDE のシリアルモニタは閉じておく）。

| スケッチ | 何を見るか |
| --- | --- |
| sonar_diag2 | Trig を D12 と A5(D19) から交互に出し、D13・D11 がいつ High/Low になるか |
| sonar_diag3 | Trig を出さずに 1 秒間、D11・D13 の High パルスを数える（線が浮いてノイズを拾っていないか） |
| sonar_back2 | 後ろの Trig を A5 と D9 から交互に出し、D11 の反応を見る |
| sonar_d3b | 前の Trig D12 を出したあと 300ms、D3 の変化を数える（Echo を D3 に移したとき用） |
| pin_check | D12 が High を出せるか、D12・D13 にプルアップをかけて何かに Low へ引かれていないか |
| pin_loop | D12 と D13 をジャンパ線で直結したとき、D12 の High/Low が D13 で読めるか |

2026-12-16 にサーボの首を車体に付けたまま、どこまで振れるか（基板に当たらないか）を確かめるために使ったもの。シリアルモニタは 115200bps・New Line。

| スケッチ | 何を見るか |
| --- | --- |
| servo_swing_front | 前のサーボ（D10）を正面 100 から 40〜160 へ1回振る（`s`）。150 より先はゆっくり |
| servo_swing_rear | 後ろのサーボ（D9）を正面 82 から 142〜22 へ1回振る（`s`）。30 より手前はゆっくり |
| servo_probe_front | 前のサーボを、入れた角度（0〜180）まで 2° ずつ動かす。40〜160 の外はゆっくり。`c` で正面 |
