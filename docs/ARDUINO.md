# Arduino UNO とライブラリの振る舞い（時間・割り込み・計測）

このファイルは、Arduino UNO（ATmega328P、16MHz）で Arduino の関数とライブラリがどれだけ時間を使い、どう振る舞うかを、出どころ付きでまとめたものである。目的は、シミュレーターの `sim/config/default.yaml` の `timing`（多くが【仮】）が正しいかを確かめられる材料をそろえることと、ファームウェアの不具合の原因になりそうな点を洗い出すことである。
値はすべて【調査】（ネット・ソースコード・データシート）である。実機での実測はまだない。

## 0. 前提と読み方

- 対象ボード: Arduino UNO Rev3（ATmega328P、16MHz、フラッシュ 32KB、SRAM 2KB、EEPROM 1KB）。仕様は [Arduino メモリガイド](https://docs.arduino.cc/learn/programming/memory-guide/)。
- 調査したソースコード: ArduinoCore-avr 1.8.8（`arduino-cli core install arduino:avr` で入るもの）と Servo 1.3.0。手元のファイルは `%LOCALAPPDATA%\Arduino15\packages\arduino\hardware\avr\1.8.8\cores\arduino\` と `%USERPROFILE%\Documents\Arduino\libraries\Servo\src\` にある。GitHub の URL は第10章にまとめた。
- 「確かさ」の見方:
  - ◎ … 公式資料またはソースコードで確認できる
  - ○ … 第三者の測定記事・フォーラムで測った値がある
  - △ … ソースコードとクロック数から計算した値（実測ではない）
  - 未確認 … 調べきれなかった
- 割り込みの用語: Timer0 のオーバーフロー割り込みは `millis()`/`micros()` の元、Timer1 の比較割り込みは Servo ライブラリが使う。

## 1. 時間（millis・micros・各関数の時間）

### 1.1 millis() と micros()

| 項目 | 値 | 出どころ | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| `millis()` の分解能 | 1ms（実際は 1.024ms ごとに進み、41〜42回に1回は2進む） | https://docs.arduino.cc/language-reference/en/functions/time/millis/ | 公式資料 | ◎ |
| `millis()` の一周 | 約50日 | 同上 | 公式資料 | ◎ |
| `millis()` 1回の時間 | 0.69〜1.3µs | https://arduino.stackexchange.com/questions/45834/the-exact-time-for-functions-or-cpu-cycles-for-any-function | 測定記事 | ○ |
| `micros()` の分解能 | 4µs（16MHz では Timer0 が 64 分周なので 4µs 刻み。戻り値は必ず4の倍数） | https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/wiring.c | ソースコード | ◎ |
| `micros()` の一周 | 約70分（71.6分） | https://docs.arduino.cc/language-reference/en/functions/time/micros/ | 公式資料 | ◎ |
| `micros()` 1回の時間 | 2.8〜2.9µs | https://arduino.stackexchange.com/questions/45834/the-exact-time-for-functions-or-cpu-cycles-for-any-function | 測定記事 | ○ |
| Timer0 のオーバーフロー間隔 | 64×256÷16MHz = 1.024ms | https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/wiring.c | ソースコード | ◎ |
| Timer0 の割り込み処理時間 | 6µs（Nano/ATmega328P の実測） | https://avdweb.nl/arduino/timing/timer0-interrupt | 測定記事 | ○ |
| `noInterrupts()` 中の `millis()` | 止まる（割り込みで数えているため、値が進まない） | https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/wiring.c | ソースコード | ◎ |
| `noInterrupts()` 中の `micros()` | 最初は TCNT0 を直接読むので進むが、1.024ms を超えるとオーバーフローを取りこぼして値が戻る（約500µs以上止めると危ない） | https://arduino.stackexchange.com/questions/22212/using-millis-and-micros-inside-an-interrupt-routine | フォーラム | ○ |

ファームウェアの `timeUp()`（`(long)(now - t) >= 0`）は、符号なしの引き算の差が 2^31ms 未満なら正しく動く。3分の競技では問題ない。

### 1.2 デジタル入出力・アナログ出力

Arduino 1.8.12 の UNO で、1万回実行して `micros()` で測った値（ループの時間を含む）。ピンによって変わるのは、PWM 可能ピンでは `digitalWrite()` が `turnOffPWM()` を呼ぶためである。

| 関数 | ピン | 値 | 出どころ | 種類 | 確かさ |
| --- | --- | --- | --- | --- | --- |
| `digitalWrite()` | D0,1,2,4,7,8,12,13, A0〜A5 | 3.14µs | https://garretlab.web.fc2.com/arduino/lab/performance_io/ | 測定記事 | ○ |
| `digitalWrite()` | D3 | 4.53µs | 同上 | 測定記事 | ○ |
| `digitalWrite()` | D5 | 4.34µs | 同上 | 測定記事 | ○ |
| `digitalWrite()` | D6 | 4.09µs | 同上 | 測定記事 | ○ |
| `digitalWrite()` | D9 | 4.02µs | 同上 | 測定記事 | ○ |
| `digitalWrite()` | D10 | 4.59µs | 同上 | 測定記事 | ○ |
| `digitalWrite()` | D11 | 4.28µs | 同上 | 測定記事 | ○ |
| `digitalRead()` | D2, D4, D7, D8 | 3.52µs | 同上 | 測定記事 | ○ |
| `digitalRead()` | D3 | 4.90µs | 同上 | 測定記事 | ○ |
| `digitalRead()` | D5 | 4.72µs | 同上 | 測定記事 | ○ |
| `digitalRead()` | D11 | 4.65µs | 同上 | 測定記事 | ○ |
| `digitalWrite()` 単体（別測定） | D13 | 5.1µs（約80クロック） | https://circuitcellar.com/research-design-hub/design-solutions/arduino-program-timing-2/ | 測定記事 | ○ |
| `analogWrite()` | D6 | 4.72µs | http://codius.ru/articles/Arduino_%D1%83%D1%81%D0%BA%D0%BE%D1%80%D1%8F%D0%B5%D0%BC_%D1%80%D0%B0%D0%B1%D0%BE%D1%82%D1%83_%D0%BF%D0%BB%D0%B0%D1%82%D1%8B_%D0%A7%D0%B0%D1%81%D1%82%D1%8C_3_analogWrite | 測定記事 | ○ |
| `analogWrite()` | D5 | 4.81µs | 同上 | 測定記事 | ○ |
| `analogWrite()` の中身 | 毎回 `pinMode(pin, OUTPUT)` を呼び、`switch` でタイマーを選んで OCR に書く | https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/wiring_analog.c | ソースコード | ◎ |
| `pinMode()` 単体の時間 | 未確認（`analogWrite()` 4.7µs に含まれるので、これより短い） | ― | ― | 未確認 |

補足: `digitalRead()`/`digitalWrite()` はピン番号からポート・ビットを引くテーブル引きと、割り込み禁止（SREG の退避）を毎回行う。だから 3〜5µs かかる。ポートレジスタを直接書けば 0.1µs 程度ですむが、本ファームウェアはピンがポートをまたぐので `digitalWrite()` のままでよい。

## 2. pulseIn と割り込み

### 2.1 仕組み（AVR 版のソース）

`pulseIn()` の本体は `wiring_pulse.c` で、実際の計数は `wiring_pulse.S` のアセンブラ `countPulseASM()` が行う。C で書かれた原型は次のとおり（`wiring_pulse.S` のコメントに載っている）。

```c
unsigned long width = 0;
while ((*port & bit) == stateMask)      // 前のパルスが続いている間、終わるのを待つ
    if (--maxloops == 0) return 0;      // タイムアウト
while ((*port & bit) != stateMask)      // パルスが始まるのを待つ
    if (--maxloops == 0) return 0;      // タイムアウト
while ((*port & bit) == stateMask) {    // パルスが終わるまで数える
    if (++width == maxloops) return 0;  // 数え切れない（長すぎる）
}
return width;
```

- `maxloops = microsecondsToClockCycles(timeout) / 16`。1回のループが 16 クロック（16MHz で 1µs）なので、**タイムアウトはそのまま「ループ回数」の予算**になる。
- **タイムアウトは「パルスの始まりを待つ時間」だけでなく、「前のパルスが終わるのを待つ時間」も含む。** さらに、数え上げの上限も残りの `maxloops` なので、`pulseIn()` 全体の所要時間はほぼ `timeout` を超えない。公式の説明も「timeout はパルスが始まるまで待つマイクロ秒数」である（https://docs.arduino.cc/language-reference/en/functions/advanced-io/pulseIn/ ）。
- **前のパルスが続いているとき**は、それが終わるまで待つ。終わらないままタイムアウトすると 0 を返す。HC-SR04 が反射なしのとき Echo を約 38ms HIGH にしたままにすると、この待ちで 6500µs を使い切って 0 を返す（ファームウェアの `no_echo_hold_ms: 38` と同じ状況）。
- 戻り値は `clockCyclesToMicroseconds(width * 16 + 16)`。つまり **+16 クロック（+1µs）の補正**が入る。

| 項目 | 値 | 出どころ | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 1ループの長さ | 16クロック = 1µs（16MHz） | https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/wiring_pulse.c | ソースコード | ◎ |
| 分解能 | 1µs | 同上 | ソースコード | ◎ |
| 測れる最小の幅 | ソースのコメントは「2〜3µs」、現在の公式資料は「10µs」 | 同上 / https://docs.arduino.cc/language-reference/en/functions/advanced-io/pulseIn/ | 公式資料 | ◎ |
| 測れる最大の幅 | 3分（公式）。ただし timeout で切られる | 同上 | 公式資料 | ◎ |
| 戻り値の補正 | +16クロック（+1µs） | https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/wiring_pulse.S | ソースコード | ◎ |
| `pulseIn()` 自体の関数呼び出しの時間 | 未確認（数 µs 程度とみられるが測っていない） | ― | ― | 未確認 |

### 2.2 割り込みが入ると幅は短く出る

`pulseIn()` は割り込みを止めない（`pulseInLong()` と違って `micros()` も使わない）。したがって計数のループの途中で Timer0（millis 用）や Servo（Timer1）の割り込みが入る。

- 数え上げは「ループを回った回数」なので、割り込みで止まった時間は数えられない。**その分だけ測った幅は短くなる**（距離が近く出る）。
- Timer0 は 1.024ms ごとに 6µs 止める。100cm のエコー（5850µs）の間には 5〜6 回入るので、**約 30〜36µs 短く出る → 距離で約 0.5〜0.6cm 近く出る**。20cm（1170µs）なら 1〜2 回で 6〜12µs → 約 0.1〜0.2cm。
- Servo は 20ms ごとに 2 パルス（2個使うので）分の割り込みが入る。エコー計測中に当たる確率は 100cm で 6 割ほど、1回あたり 8〜9µs（後述）。期待値で約 5µs → 0.1cm ほど。
- 合計すると、**100cm 付近で 0.6〜0.7cm 短く（近く）出る**計算になる。1cm 未満なので運用上は無視できるが、シミュレーターはこの短縮を入れていない。

| 項目 | 値 | 出どころ | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| Timer0 割り込みの長さ | 6µs / 1.024ms | https://avdweb.nl/arduino/timing/timer0-interrupt | 測定記事 | ○ |
| 幅の誤差の向き | 短くなる（ループ回数が減るため） | 第2.1節のソースの構造から | 計算 | △ |
| 100cm での誤差 | 約 −0.5〜−0.6cm | 上記から計算 | 計算 | △ |
| 20cm での誤差 | 約 −0.1〜−0.2cm | 上記から計算 | 計算 | △ |

ファームウェアへの影響: `SONAR_TIMEOUT_US = 6500` は 100cm（5850µs）に余裕を足した値で、考え方は正しい。ただし **1回の `pulseIn()` が最悪 6.5ms ブロックする**。反射なしのときは毎回 6.5ms 止まるので、その間モータ指令（10ms 周期）と位置の積算が止まる。`LOOP_WATCHDOG_MS = 50` には収まるが、制御の周期は乱れる。直すなら、`ping()` を「Trig を出してすぐ戻る」形にして、次のループで `pulseIn()` の結果を拾う（ノンブロッキング化）のが本筋である。今は直さない（この調査では変更しない）。

もう1つ、センサ側の制約: HC-SR04 のデータシートは「トリガから次のトリガまで 60ms 以上あけること」を勧めている（前の送信の残響が次の測定に混ざるのを防ぐため）。出どころ: https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf 。ファームウェアの `SONAR_APPROACH_MS = 15`（接近中 15ms ごと）はこれより短い。ビーム内に缶が1個だけなら実害は出にくいが、**近くに別の反射物があると前の送信の残響を拾う可能性がある（未確認）**。60ms にすると接近中の測り直しが 4 回/秒 になり、それはそれで遅いので、実測して決める。

## 3. PWM とタイマー

Arduino UNO の PWM は 3 つのタイマーで作る。`wiring.c` の `init()` が Timer0 を Fast PWM・64分周、Timer1 と Timer2 を Phase Correct PWM・64分周に設定する。

| タイマー | 出力 | Arduino ピン | 周波数 | 出どころ | 種類 | 確かさ |
| --- | --- | --- | --- | --- | --- | --- |
| Timer0 (OC0A/OC0B) | D6 / D5 | 5, 6 | 16MHz÷64÷256 = 976.56Hz（約980Hz） | https://docs.arduino.cc/tutorials/generic/secrets-of-arduino-pwm/ | 公式資料 | ◎ |
| Timer1 (OC1A/OC1B) | D9 / D10 | 9, 10 | 16MHz÷64÷255÷2 = 490.2Hz（約490Hz） | 同上 | 公式資料 | ◎ |
| Timer2 (OC2A/OC2B) | D11 / D3 | 3, 11 | 490.2Hz | 同上 | 公式資料 | ◎ |

- D5・D6 が約 980Hz なのは、この 2 ピンだけ Fast PWM（0〜255 を片道で数える）だからである。ほかの 4 ピンは Phase Correct PWM（0〜255 を往復する）なので半分の周波数になる。
- 公式の注意: 「ピン 5 と 6 の PWM は `millis()`/`delay()` とタイマーを共有するため、デューティ比が想定より高く出ることがある。とくに 0〜10 の低い値で、0 にしても完全に消えないことがある」（https://docs.arduino.cc/language-reference/en/functions/analog-io/analogWrite/ ）。モータの最低 PWM 100 はこの影響を受けない範囲だが、`analogWrite(pin, 0)` で止める場面では注意する。実際、`wiring_analog.c` は Timer0 のときだけ `val==0` を特別扱いして `digitalWrite(pin, LOW)` している。

### 3.1 Servo を付けると D9・D10 の PWM が使えなくなる理由

- Servo ライブラリは `attach()` のときに Timer1 を横取りする。`Servo.cpp` の `initISR()` は `TCCR1A = 0; TCCR1B = _BV(CS11);`（通常モード・8分周）に設定し、`OCR1A` の比較割り込みでパルスを出す。
- `analogWrite(9, v)` は `OCR1A` に、`analogWrite(10, v)` は `OCR1B` にデューティを書く。Servo は `OCR1A` を「次の割り込み時刻」として使うので、`analogWrite()` で上書きするとサーボのタイミングが壊れる。だから「使えない」のである。
- 公式の言い方: 「すべての Servo を `detach()` すれば、ピン 9 と 10 は `analogWrite()` で PWM 出力に使える」（https://github.com/arduino-libraries/Servo/blob/master/docs/api.md ）。
- `digitalWrite(9/10, ...)` は Servo 使用中でも普通に効く（パルスの合間にポートを操作するだけ）。本ファームウェアが D9 を後ろのサーボに使っているのは問題ない。モータの PWM は D5・D6（Timer0）なので、Servo の Timer1 とは衝突しない。

## 4. Servo

| 項目 | 値 | 出どころ | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 使うタイマー（UNO） | Timer1（16ビット） | https://github.com/arduino-libraries/Servo/blob/master/src/avr/Servo.cpp | ソースコード | ◎ |
| 分周 | 8（1ティック = 0.5µs） | 同上 | ソースコード | ◎ |
| パルス幅の範囲 | 544〜2400µs（既定）。`attach(pin,min,max)` で変更可 | https://github.com/arduino-libraries/Servo/blob/master/src/Servo.h | ソースコード | ◎ |
| 周期（更新間隔） | 20000µs（20ms、50Hz） | 同上（`REFRESH_INTERVAL`） | ソースコード | ◎ |
| 1タイマーで動かせる数 | 12個 | 同上（`SERVOS_PER_TIMER`） | ソースコード | ◎ |
| `write()` から信号が変わるまで | 次の周期まで待つので最大 20ms（平均 10ms）。そのあとサーボ本体が動く | 同上（値は ISR が次のフレームで使う） | ソースコード | ◎ |
| 割り込み1回の長さ | 約 8〜9µs（`digitalWrite()` を2回呼ぶ。D9=4.02µs、D10=4.59µs）＋前後の退避・復帰 | https://github.com/arduino-libraries/Servo/blob/master/src/avr/Servo.cpp ＋ garretlab の測定 | 計算 | △ |
| 20ms あたりの割り込み回数 | サーボ1個につき1回＋フレーム終わりの1回。2個なら3回 | 同上 | ソースコード | ◎ |
| SG90 の速さ | 0.1s/60°（= 600°/s、1.67ms/度） | メーカー仕様（一般的な SG90 の公称値） | データシート | ○ |

補足:
- ファームウェアの `attach(pin, 800, 2200)` は、`min=800` を `(544-800)/4 = -64` として保存し、`SERVO_MIN() = 544 - (-64×4) = 800` に戻す仕組みである。角度0〜180°が 800〜2200µs に割り当てられる。
- `SERVO_MS_PER_DEG = 2`（= 500°/s）は SG90 の公称 600°/s より少し遅い見積もりで、余裕を見た値として妥当である。
- サーボのパルスは `OCR1A` の比較で立ち上がり、次の比較で立下りを作る。そのため **Servo の割り込みは `pulseIn()` の計数中に入ると幅を短くする**（第2.2節）。サーボを動かしているときだけ超音波の読みが 0.1cm 程度近くなる計算になる。

## 5. Serial（115200bps）

| 項目 | 値 | 出どころ | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 送信バッファ | 64バイト（SRAM が 1023 バイト以上あるボード。UNO はこちら） | https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/HardwareSerial.h | ソースコード | ◎ |
| 受信バッファ | 64バイト | 同上 | ソースコード | ◎ |
| 1文字の送信時間（8N1） | 10ビット ÷ 115200bps = 86.8µs | 同上（10ビット/文字）＋ ボーレートの定義 | 計算 | ◎ |
| 1秒あたりの文字数 | 約 11520 文字/s | 同上 | 計算 | ◎ |
| バッファが満杯のとき | `write()` が空くまで待つ（ブロックする） | https://docs.arduino.cc/language-reference/en/functions/communication/serial/write/ | 公式資料 | ◎ |
| 64バイトが詰まったときの待ち | 64 × 86.8µs = 5.56ms | 上記から計算 | 計算 | △ |
| `print(float, 1)` の書式化の時間 | 未確認（`Print::printFloat` が入る。数十µs 程度とみられるが測っていない） | https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/Print.cpp | ソースコード | 未確認 |

ファームウェアの見積もり:
- `loop()` は 200ms ごと（`PRINT_MS`）に状態の1行を出す。1行はおよそ 40〜50 文字。電線を流れる時間は 40 文字 × 86.8µs ≈ **3.5ms**、50 文字で 4.3ms。
- バッファは 64 バイト（5.56ms 分）なので、1行が 64 文字以下なら **`print()` 自体は待たずに戻る**（送信は裏で進む）。200ms に 1 回なので、平均の負荷は 3.5ms÷200ms ≈ **1.7%**。
- `setState()` は状態遷移のたびに 40 文字前後を出す。遷移は数秒に1回なので問題ない。
- したがって「シリアル表示で 1 ループが延びる」のは、表示の瞬間に数十µs（書式化とバッファへのコピー）だけで、ブロックは起きない見込みである。ただし 1 行が 64 文字を超えると、あふれた分だけその場で待つ（最大 5.6ms）。今の行の長さなら超えない。
- 注意: シミュレーターの `serial_model` は行単位（`println` でまとめて）でバッファを計算する。実機は 1 文字ずつ書くので、64 文字を超える行では挙動が変わる。今の行長では差は出ない。

## 6. 計算の時間と型

### 6.1 float の計算時間

avr-libc 公式のベンチマーク（Avr4 = ハードウェア乗算あり = ATmega328P、16MHz で 1クロック 62.5ns）。値は「その関数の実行クロック数」で、引数の準備・呼び出しの前後は含まない。

| 演算 | クロック | 時間（16MHz） | 出どころ | 種類 | 確かさ |
| --- | --- | --- | --- | --- | --- |
| float 加算 `__addsf3` | 108 | 6.8µs | https://www.nongnu.org/avr-libc/user-manual/benchmarks.html | 公式資料 | ◎ |
| float 乗算 `__mulsf3` | 138 | 8.6µs | 同上 | 公式資料 | ◎ |
| float 除算 `__divsf3` | 465 | 29.1µs | 同上 | 公式資料 | ◎ |
| `sqrt()` | 492 | 30.8µs | 同上 | 公式資料 | ◎ |
| `sin()` | 1653 | 103.3µs | 同上 | 公式資料 | ◎ |
| `cos()` | 1671 | 104.4µs | 同上 | 公式資料 | ◎ |
| `atan2()` | 2857 | 178.6µs | 同上 | 公式資料 | ◎ |
| `atan()` | 2271 | 141.9µs | 同上 | 公式資料 | ◎ |
| `pow()` | 5047 | 315.4µs | 同上 | 公式資料 | ◎ |

別の実測（Mega2560、16MHz、ループ込み・ループ分を引いた値）: float 加算 10.9µs、乗算 10.4µs、除算 32µs、sqrt 47µs（https://forum.arduino.cc/t/math-execution-times-for-arduino/191501 ）。桁は avr-libc の表と一致する。

注意: 「sin は 6.7µs」という測定記事がある（https://circuitcellar.com/research-design-hub/design-solutions/arduino-program-timing-2/ ）。これは avr-libc の 1653 クロック（103µs）と 15 倍以上食い違う。記事のコードは `for` の回数が定数なので、コンパイラが `sin(定数)` をコンパイル時に計算して消した可能性が高い。**sin/cos は 100µs 前後と考えるのが正しい**（公式ベンチマークを優先する）。

ファームウェアの1ループの計算量（`integrateOdometry()` を逆アセンブルして数えた呼び出し回数）:

| 呼び出し | 回数/ループ | 時間の見積もり |
| --- | --- | --- |
| `sin()` | 1 | 103µs |
| `cos()` | 1 | 104µs |
| `__divsf3`（float 除算） | 2 | 58µs |
| `__mulsf3` | 11 | 95µs |
| `__addsf3`/`__subsf3` | 10 | 68µs |
| `speedOf()` | 2 | 約70µs（中の除算・乗算を含む） |
| 合計 | ― | **約500µs** |

これに、接近中は `bearingTo()`（`atan2` 179µs ＋ 乗算）と `distTo()`（`sqrt` 31µs ＋ 乗算）が加わるので、**接近中の1ループは 750〜850µs** になる計算である（△）。`millis()` や `digitalRead()`（3.5µs×4、3msごと）はこれに比べて小さい。

**シミュレーターの `loop_overhead_us: 400` は、待機中のループでも足りない可能性が高い**（第9章）。

### 6.2 型（int と double）

| 項目 | 値 | 出どころ | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| `int` | 16ビット、−32768〜32767 | https://docs.arduino.cc/language-reference/en/variables/data-types/int/ | 公式資料 | ◎ |
| `double` | 4バイトで `float` と同一（精度は上がらない） | https://docs.arduino.cc/language-reference/en/variables/data-types/double/ | 公式資料 | ◎ |
| `float` | 32ビット、有効数字 6〜7桁 | https://docs.arduino.cc/language-reference/en/variables/data-types/float/ | 公式資料 | ◎ |
| `long` | 32ビット、−2147483648〜2147483647 | （C の仕様） | 公式資料 | ◎ |

ファームウェアの式の確認:

1. `analogWrite(pwmPin, constrain((long)abs(val) * trim / 100, 0, 255));`
   - `(long)` があるので、`abs(val)`（最大255）× `trim`（%で最大100程度）は 32ビットで計算される。**このキャストは必要**である。もし `int` のままだと、`trim` が 129 以上のときに 255×129 = 32895 となって 16ビットをあふれる（32767 超）。今の `trim` は 100 固定なので実際にはあふれないが、実測して 100 を超える補正値を入れる可能性があるなら、キャストを消してはいけない。
2. `float d = t / 58.5;`（`t` は `unsigned long`）: 58.5 が float なので float の除算になる。`t` は最大 6500 程度なので精度は十分。
3. `float dt = (now - lastOdoMs) / 1000.0;`: `now - lastOdoMs` は符号なし long の引き算で、3分なら 180000 程度。問題ない。
4. `int a = abs(pwm);`、`int a = abs(cur)`: PWM は ±255 なので問題ない。
5. `constrain(a, 0, 180)`（サーボ角）: `int` で問題ない。
6. `scD[9]` の添字 `scIdx`: 0〜8 に収まる（`WIDE_SCAN_DEG=80`、`WIDE_STEP_DEG=20` で 9 点）。境界の確認は `updateScanner()` にある。
7. `distTo()` の `sqrt((x-px)*(x-px) + (y-py)*(y-py))`: 座標は 0〜180 の float なので、2乗和は最大 64800 程度。float の範囲内で問題ない（int で計算していたら 32767 を超えてあふれる。ここは float なので安全）。
8. `float` の有効数字は 6〜7 桁。3分間の位置の積算（`px`, `py`）で 0.1cm 程度の丸めが積もる可能性はあるが、実測で確認するしかない。

結論: **今のファームウェアに、はっきりした 16ビットあふれは見当たらない**。危ないのは `trim` を 128 以上にするときの `(long)` キャスト忘れだけで、今は入っている。

## 7. メモリ（SRAM 2KB）

### 7.1 実測（この PC で arduino-cli でコンパイルした結果）

| ビルド | フラッシュ | SRAM（グローバル） | 残り | 出どころ |
| --- | --- | --- | --- | --- |
| リポジトリのまま（`MODE = MODE_SENSOR`） | 9326バイト（28%） | 355バイト（17%） | 1693バイト | この PC で `arduino-cli compile -b arduino:avr:uno firmware/robot_main`（2026-12-11） |
| `MODE = MODE_RUN` に置換したコピー | 18884バイト（58%） | 799バイト（39%） | 1249バイト | 同上（`%TEMP%` にコピーして置換） |

**重要**: リポジトリのまま（`MODE_SENSOR`）でコンパイルすると、コンパイラが `MODE` を定数とみなし、`MODE_RUN` 用の関数（`updateMission`、`bearingTo`、`scanCenter`、`atan2`、`sqrt` など）を**全部消す**。だから 9326バイト／355バイトという数字は「センサ表示だけのプログラム」の値であり、**本番のプログラムの値ではない**。本番相当は 18884バイト／799バイトである。`sim/build.py` は `firmware_overrides` で `MODE_RUN` に置換してからビルドしているので、シミュレーターの方が本番に近い。

### 7.2 SRAM の中身（MODE_RUN ビルドの内訳）

| 項目 | 大きさ | 出どころ |
| --- | --- | --- |
| Serial の送受信バッファ | 64 + 64 = 128バイト | `HardwareSerial.h`（`SERIAL_TX_BUFFER_SIZE` など） |
| 缶・経由点の座標 `CAN_X`/`CAN_Y`/`WP_X`/`WP_Y` | 12×4バイト×4本 = 192バイト | ファームウェア（float 配列） |
| サーボの管理領域 `servos[12]` | 36バイト（12個分の配列。2個しか使わなくても配列は12個分） | コンパイル結果のシンボル `_ZL6servos` |
| 首振りの距離 `scD[9]` | 36バイト | ファームウェア |
| 状態名のポインタ `STATE_NAME[14]` | 28バイト（文字列本体は別） | ファームウェア |
| その他の変数・定数 | 残り | ― |
| 合計（グローバル） | 799バイト | コンパイル結果 |

- スタックとヒープに残るのは **1249バイト**。`Serial.print(float)` は書式化で数十バイトのスタックを使う。`pulseIn()` のアセンブラは 6バイト、float の関数は数バイト〜十数バイト。**足りなくなる心配は今のところない**が、余裕は 6 割程度である。
- 文字列はすべて `F()` で囲んであるので、フラッシュ側に置かれている（`Serial.print(F("# "))` など）。`STATE_NAME[]` の文字列だけは RAM に置かれる（`Serial.print(STATE_NAME[s])` で `F()` を付けていないため）。数十バイトなので実害はない。
- **SRAM が足りなくなると**、グローバル変数の領域とスタックがぶつかり、変数が壊れる。Arduino のメモリガイドは「最大容量に近づけないこと」「突然止まることがある」と書いている（https://docs.arduino.cc/learn/programming/memory-guide/ ）。症状は「ランダムに再起動する」「シリアルの文字化け」「サーボが暴れる」などで、原因が分かりにくい。コンパイル時の「Global variables use ...」が 70% を超えたら疑う。

## 8. arduino-cli の入れ方（この PC で実行した手順）

この PC には `arduino-cli` が入っていなかった（`where arduino-cli` が失敗）。次の手順で `%LOCALAPPDATA%` の下だけに入れ、システムの PATH は変えていない。

### 8.1 インストール

```powershell
# 1) 公式 zip を取って展開する（管理者権限は不要）
$dir = "$env:LOCALAPPDATA\ArduinoCLI"
New-Item -ItemType Directory -Force $dir | Out-Null
Invoke-WebRequest -Uri https://downloads.arduino.cc/arduino-cli/arduino-cli_latest_Windows_64bit.zip -OutFile "$dir\arduino-cli.zip"
Expand-Archive -Path "$dir\arduino-cli.zip" -DestinationPath $dir -Force
& "$dir\arduino-cli.exe" version
```

- 実際に入ったもの: `arduino-cli  Version: 1.6.0 Commit: 50a0e80da Date: 2026-11-10T15:30:44Z`
- 置き場所: `C:\Users\kazuk\AppData\Local\ArduinoCLI\arduino-cli.exe`

`winget` でも入るはずだが、この PC では zip を選んだ（PATH を変えずに済み、アンインストールもフォルダ削除だけで済むため）。公式の入れ方は https://arduino.github.io/arduino-cli/1.6/installation/ 。

### 8.2 ボード定義とライブラリ

```powershell
$cli = "$env:LOCALAPPDATA\ArduinoCLI\arduino-cli.exe"
& $cli core update-index
& $cli core install arduino:avr
& $cli lib install Servo
& $cli core list
& $cli lib list
```

- 入ったもの: `arduino:avr@1.8.8`、`arduino:avr-gcc@7.3.0-atmel3.6.1-arduino7`、`arduino:avrdude@8.0.0-arduino1`、`arduino:arduinoOTA@1.3.0`、`Servo@1.3.0`
- データの置き場所: `C:\Users\kazuk\AppData\Local\Arduino15`（既定）。ここにコアとライブラリが入る。

### 8.3 コンパイル

```powershell
cd "C:\Users\kazuk\univercity\大学３年後期作成\探索ロボット\共有\f3-search-robot"
& $cli compile -b arduino:avr:uno firmware/robot_main
```

結果（2026-12-11）:

```
Sketch uses 9326 bytes (28%) of program storage space. Maximum is 32256 bytes.
Global variables use 355 bytes (17%) of dynamic memory, leaving 1693 bytes for local variables. Maximum is 2048 bytes.
```

**日本語を含むパスで問題は出なかった。** このリポジトリのパスは `大学３年後期作成\探索ロボット\共有\f3-search-robot` で、全角文字・長音・空白なしの日本語を含むが、`arduino-cli 1.6.0` はそのままコンパイルできた。書き込み（`-u`）はしていないので、**アップロード（avrdude）が日本語パスで通るかは未確認**。もし書き込みで失敗するようなら、次を試す。

- スケッチを `C:\work\robot_main` のような半角パスにコピーしてコンパイル・書き込みする
- `set ARDUINO_DIRECTORIES_DATA=C:\arduino15` のようにデータフォルダも半角にする
- PowerShell ではなく cmd から実行する（文字コードの影響を減らす）

### 8.4 本番（MODE_RUN）のサイズを測る

`MODE` はコンパイル時の定数なので、`MODE_RUN` のサイズを見るにはコピーを作って置換する（ファームウェア本体は変更しない）。

```powershell
$dst = "$env:TEMP\fwrun\robot_main"
New-Item -ItemType Directory -Force $dst | Out-Null
Copy-Item firmware\robot_main\robot_main.ino "$dst\robot_main.ino"
(Get-Content "$dst\robot_main.ino") -replace '^const uint8_t MODE = MODE_SENSOR;', 'const uint8_t MODE = MODE_RUN;' | Set-Content "$dst\robot_main.ino"
& $cli compile -b arduino:avr:uno "$dst"
```

結果: `Sketch uses 18884 bytes (58%)` / `Global variables use 799 bytes (39%) of dynamic memory, leaving 1249 bytes`。

注意: スケッチのフォルダ名と `.ino` のファイル名は一致させる必要がある（`robot_main` フォルダに `robot_main.ino`）。一致しないと `Can't open sketch: main file missing` で止まる。

## 9. シミュレーターの `timing` との照合

`sim/config/default.yaml` の `timing` と、第1〜6章で調べた値を並べる。判定は「合う／少し違う／合わない／未確認」。

| 設定 | シミュレーターの値 | 調べた値 | 判定 | 出どころ |
| --- | --- | --- | --- | --- |
| `api_io_us` | 5 | `digitalWrite` 3.14〜4.59µs、`digitalRead` 3.52〜4.97µs（ピンによる。本ファームのフォトセンサ D2/D4/D7/D8 は 3.52µs） | 少し高い（フォトセンサは 3.5µs なので 1.4µs 高い） | garretlab |
| `analog_write_us` | 10 | 4.72µs（D6）、4.81µs（D5） | 約2倍高い | codius |
| `millis_us` | 1 | `millis()` 0.69〜1.3µs、`micros()` 2.8〜2.9µs | 合う（`micros()` は 2.9µs で、少し低い） | StackExchange 45834 |
| `loop_overhead_us` | 400 | `integrateOdometry()` だけで約500µs。接近中は 750〜850µs | 低い（待機中でも足りない見込み） | avr-libc ＋ 逆アセンブル（第6.1節） |
| `serial_baud` | 115200 | 115200 | 合う | ファームウェア |
| `serial_buf` | 64 | 64バイト | 合う | HardwareSerial.h |
| 1文字の時間（コード内 86.8µs） | 86.8µs | 10ビット ÷ 115200 = 86.8µs | 合う | 計算 |
| `sonar.echo_delay_us` | 450 | HC-SR04 は 40kHz を 8回（約200µs）送ってから Echo を返す。Trig から Echo までの遅れの実測値は未確認 | 未確認（桁は合いそう） | HC-SR04 データシート（一般仕様） |
| `servo.deg_per_s` | 600 | SG90 0.1s/60° = 600°/s | 合う | SG90 仕様 |
| `log_dt_ms` | 20 | 記録周期。実機と関係なし | ― | ― |

### 9.1 合わない点のまとめ（直すのは別の作業）

1. **`loop_overhead_us: 400` は小さい。** ファームウェアは毎ループ `integrateOdometry()` を呼び、その中で `sin()` と `cos()` を1回ずつ呼ぶ。これだけで 207µs、float の除算2回で 58µs、乗算11回で 95µs、加減算10回で 68µs。合計 **約500µs**。さらに接近中は `bearingTo()`（`atan2` 179µs）と `distTo()`（`sqrt` 31µs）が加わる。**600〜800µs に上げるのが妥当**（実測で詰める）。
2. **`analog_write_us: 10` は 2倍高い。** 4.7µs が実測。モータは 10ms に1回しか書かないので影響は小さいが、値としては直す。
3. **`api_io_us: 5` はフォトセンサには高すぎる。** D2/D4/D7/D8 は 3.52µs。モータの IN ピン（A0〜A3、D3）は 3.14〜4.53µs、PWM ピンは 4.1〜4.6µs。ピン別に持つのが理想だが、1つで済ませるなら 3.5µs が実態に近い（安全側に見るなら 5 のままでもよい）。
4. **`millis_us: 1` は妥当。** ただし `micros()` は 2.9µs なので、`micros()` を別に持つなら 3 にする。
5. **`pulseIn()` のモデルが実機と違う。**
   - 実機は割り込み（Timer0 6µs/1.024ms、Servo 8〜9µs/20ms）で計数が止まり、**幅が短く（距離が近く）出る**。シミュレーターはこれを入れていない。100cm で 0.5〜0.6cm の差。
   - 実機は戻り値に +1µs の補正が入る。シミュレーターは入れていない（0.017cm の差なので無視できる）。
   - 実機は「前のパルスが終わるのを待つ時間」もタイムアウトに含む。シミュレーターは「エコーが来なければ timeout だけ進める」なので、反射なしの 38ms HIGH の状況を再現していない。
6. **シリアルのモデルは行単位。** 実機は 1 文字ずつバッファに書く。1行が 64 文字以下の今は差が出ないが、長い行を出すと差が出る。
7. **`Sonar` の `echo_delay_us` の根拠が未確認。** HC-SR04 のデータシートには「8サイクルの 40kHz を送る」とあるが、Trig から Echo 立ち上がりまでの時間の公称値は見つからなかった。実測して置き換えるべき値である。

### 9.2 ファームウェア側で気づいた点（直すのは別の作業）

1. **`MODE_SENSOR` のままコンパイルしたサイズを「本番のサイズ」と誤解しないこと。** 9326バイト／355バイトはセンサモードの値で、本番（`MODE_RUN`）は 18884バイト／799バイト。README のコンパイル例はそのままでは `MODE_SENSOR` をビルドする。
2. **`pulseIn()` が最大 6.5ms ブロックする。** 反射なしのときは毎回 6.5ms。その間モータ指令（10ms 周期）と位置の積算が止まる。`LOOP_WATCHDOG_MS = 50` には収まるが、制御周期が乱れる。ノンブロッキング化（Trig を出して次ループで結果を読む）が本筋。
3. **`ping()` は「反射なし」と「100cm 超」をどちらも 0 で返す。** どちらも「缶なし」として扱うので、今の使い方では問題ない。
4. **サーボの割り込みで超音波の読みが 0.1cm 程度近く出る。** 無視できる大きさだが、`CLOSE_CM = 10` 付近の判定では頭に入れておく。
5. **`SERVO_STEP_MS = 40` と `SERVO_MS_PER_DEG = 2` は SG90 の公称（1.67ms/度）に余裕を足した値で妥当。** ただし `write()` 自体は最大 20ms 待つので、`SETTLE_MS = 80` と合わせて 1 ステップ 120ms 程度かかる計算になる。
6. **`attach(pin, 800, 2200)` は 0〜180°を 800〜2200µs に割り当てる。** サーボの機種によっては 800µs が端に当たって唸ることがある（サーボの公称は 544〜2400µs）。実機で確認する。

## 10. 出どころの一覧

公式資料:
- pulseIn: https://docs.arduino.cc/language-reference/en/functions/advanced-io/pulseIn/
- millis: https://docs.arduino.cc/language-reference/en/functions/time/millis/
- micros: https://docs.arduino.cc/language-reference/en/functions/time/micros/
- analogWrite: https://docs.arduino.cc/language-reference/en/functions/analog-io/analogWrite/
- Serial.write（バッファが満杯なら待つ）: https://docs.arduino.cc/language-reference/en/functions/communication/serial/write/
- PWM の周波数とタイマー（Secrets of Arduino PWM）: https://docs.arduino.cc/tutorials/generic/secrets-of-arduino-pwm/
- メモリ（32KB/2KB/1KB、F()、足りなくなると止まる）: https://docs.arduino.cc/learn/programming/memory-guide/
- int: https://docs.arduino.cc/language-reference/en/variables/data-types/int/
- double（AVR では float と同じ）: https://docs.arduino.cc/language-reference/en/variables/data-types/double/
- float: https://docs.arduino.cc/language-reference/en/variables/data-types/float/
- avr-libc ベンチマーク（クロック数）: https://www.nongnu.org/avr-libc/user-manual/benchmarks.html
- arduino-cli の入れ方: https://arduino.github.io/arduino-cli/1.6/installation/
- Servo ライブラリの API（detach で PWM が戻る）: https://github.com/arduino-libraries/Servo/blob/master/docs/api.md
- Servo ライブラリの README: https://github.com/arduino-libraries/Servo/blob/master/README.adoc

ソースコード:
- `wiring_pulse.c`（pulseIn の C 部分）: https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/wiring_pulse.c
- `wiring_pulse.S`（計数のアセンブラ、16クロック/ループ）: https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/wiring_pulse.S
- `wiring.c`（Timer0 の分周、millis/micros の実装）: https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/wiring.c
- `wiring_digital.c`: https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/wiring_digital.c
- `wiring_analog.c`（analogWrite が pinMode を呼ぶ、Timer0 の 0 の特別扱い）: https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/wiring_analog.c
- `HardwareSerial.h`（送受信バッファ 64）: https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/HardwareSerial.h
- `Print.cpp`（printFloat）: https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/Print.cpp
- Servo `Servo.cpp`（Timer1 を 8分周で使う）: https://github.com/arduino-libraries/Servo/blob/master/src/avr/Servo.cpp
- Servo `Servo.h`（544〜2400µs、20ms 周期、12個/タイマー）: https://github.com/arduino-libraries/Servo/blob/master/src/Servo.h

測定記事・フォーラム:
- garretlab 性能測定実験(I/O)（ピン別の digitalRead/Write）: https://garretlab.web.fc2.com/arduino/lab/performance_io/
- Timo Denk（digitalWrite 5µs / 80クロック）: https://timodenk.com/blog/port-manipulation-and-arduino-digitalwrite-performance/
- Circuit Cellar（digitalWrite 5.1µs、sin の測定は要注意）: https://circuitcellar.com/research-design-hub/design-solutions/arduino-program-timing-2/
- codius（analogWrite 4.72〜4.81µs）: http://codius.ru/articles/Arduino_%D1%83%D1%81%D0%BA%D0%BE%D1%80%D1%8F%D0%B5%D0%BC_%D1%80%D0%B0%D0%B1%D0%BE%D1%82%D1%83_%D0%BF%D0%BB%D0%B0%D1%82%D1%8B_%D0%A7%D0%B0%D1%81%D1%82%D1%8C_3_analogWrite
- avdweb（Timer0 割り込み 6µs）: https://avdweb.nl/arduino/timing/timer0-interrupt
- Arduino Forum「Math execution times for Arduino」（float 加算・乗算・除算・sqrt の実測）: https://forum.arduino.cc/t/math-execution-times-for-arduino/191501
- Arduino Forum「Microcontroller I/O & ADC Benchmarks」: https://forum.arduino.cc/t/microcontroller-i-o-adc-benchmarks/315304
- Arduino StackExchange「The exact time for functions or CPU cycles for any function」（millis/micros のオーバーヘッド）: https://arduino.stackexchange.com/questions/45834/the-exact-time-for-functions-or-cpu-cycles-for-any-function
- Arduino StackExchange「Using millis() and micros() inside an interrupt routine」（micros の 4µs 刻みと割り込み停止中の挙動）: https://arduino.stackexchange.com/questions/22212/using-millis-and-micros-inside-an-interrupt-routine
- GitHub Gist（Pro Micro での float/double の実測。double が float と同じことの確認）: https://gist.github.com/cellularmitosis/506c878631f806cfe6f8c76d43b21c11

データシート:
- ATmega328P の仕様（フラッシュ 32KB、SRAM 2KB、EEPROM 1KB）: https://docs.arduino.cc/learn/programming/memory-guide/ （Arduino のまとめ表）
- HC-SR04 の 8サイクル 40kHz 送信: 一般的な HC-SR04 のデータシート（SparkFun 版）: https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf
- SG90 の 0.1s/60°: 一般的な SG90 の仕様書（メーカーにより表記が異なる）
