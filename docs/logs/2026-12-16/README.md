# 2026-12-16 の走行ログと診断ログ

| ファイル | 内容 |
| --- | --- |
| latest_console.txt・run_1216_1634.log | Rev.0.7・0.8 の試走（フォトセンサの前後が逆のまま） |
| run_1216_1659.log | Rev.0.8（フォトセンサの前後を直したあと）。首振り22回がすべて反射なしで、缶を全部飛ばした（動画 IMG_5549） |
| run_1216_1725.log | Rev.0.9。缶に5回到達、guard の完了3回は 2cm 未満の雑音。88秒で Arduino がリセット（動画 IMG_5551） |
| run_1216_1736.log | Rev.0.10。前の距離センサが長く固まり、首振り1回に6〜9秒。20秒の完了は台に入った手と角のテープ（動画 IMG_5552） |
| diag_sonar_settle_newbattery.log | 電池を充電したものに替えて sonar_settle を測り直した結果。首を約170回動かして、前のセンサは一度も固まらなかった |
| diag_*.log | firmware/diag の距離センサの診断（sonar_timing・sonar_both・sonar_servo・sonar_recover・sonar_settle）の出力 |

各行の先頭はログを取り始めてからの秒数、その次の数字は Arduino の millis()。動画は班のスマホにあり、リポジトリには入れていない。
