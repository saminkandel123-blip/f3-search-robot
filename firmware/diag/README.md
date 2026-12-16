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

2026-12-16 夕方、試走で首振りが全部「反射なし」になった原因を調べるために使ったもの。出力は 115200bps。結果のログは `docs/logs/2026-12-16/diag_*.log`。

| スケッチ | 何を見るか |
| --- | --- |
| sonar_watch・sonar_watch_rear | 配布 sketch1 をもとに、前・後ろの距離の表示が途中で止まらないか |
| robot_main_sensor | robot_main Rev.0.8 の MODE だけを MODE_SENSOR にした写し（robot_main の測り方で、首を振らずに距離が出るか） |
| sonar_timing | Echo が上がるまでの遅れ（rise）と幅（width）を µs で測る。サーボを止めたままと、robot_main と同じ速さで振ったときを比べる |
| sonar_both | サーボに信号を出さずに前後を交互に測る |
| sonar_servo | サーボの付け外し（なし・両方・後ろだけ・前だけ）ごとに前の応答を数える。首を動かして外してから測る場合も |
| sonar_recover | 前の首を 20〜40° 動かしたあと、前のセンサが答えるまでの時間と、同じときの後ろの応答 |
| sonar_settle | 首を動かしてから測るまでの待ち時間（40・100・200・300ms）ごとに、前のセンサが固まる回数と時間 |

走行ログは `python3 -I log_serial.py <秒数> [保存先] [ポート]`（robot_main Rev.0.8 以降、`START_BY_SERIAL = true` のとき）。`AUTO_START=<秒>` を付けると、その秒数のあとで `s` を送る。
