# センサの性質（HC-SR04・RPR-220・SG-90）

この文書は、ネットで調べたセンサの性質を出どころ付きでまとめたものである。実機での測定はしていない（班員が行う。測り方の案は第6節）。
**本文の値はすべて【調査】（ネットで調べた値）である。** 実測値が来たら、この文書ではなく [ROBOT.md](ROBOT.md) に日付付きで書き、ここには資料の値を残して食い違いが分かるようにする。

確かさの目安:

- 高: データシートに明記されている。
- 中: 測定記事が1件以上ある、またはメーカーの応用資料にある。
- 低: フォーラムの報告だけ、または条件が合わない測定。
- 未確認: 調べても決まらなかった。実機で測る。

食い違う資料は削らずに全部並べる。判断は読む側（作戦・シミュレーション）で行う。

---

## 1. 超音波距離センサ HC-SR04

### 1.1 何を返すか

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 返す値 | Echo が HIGH の時間を1つだけ返す。方向、物の数、材質は分からない | https://www.edn.com/wp-content/uploads/2013/07/HC-SR04-datasheet-version-2.pdf | データシート | 高 |
| 受信の判定 | 受信信号を増幅し、40kHz のフィルタを通し、復調した直流レベルがコンパレータのしきい値を超えた時点で「受信」とみなす。しきい値を超えた最初のこだまで Echo が下がる | https://kevinboone.me/pi-hcsr04.html | 測定記事 | 中 |
| 強い反射・弱い反射 | 反射が強いと実際より数cm近く出ることがある。弱いとしきい値を超えず、こだま無し（0）になる | https://kevinboone.me/pi-hcsr04.html | 測定記事 | 中 |
| 遠い物が先に返るか | 音の往復時間の順に届くので、遠い物のこだまが近い物より先に届くことはない。近い物がしきい値以下・盲点・ビーム外なら、その物は返らず、遠い物の値が返る | https://forum.arduino.cc/t/hc-sr04-bad-reading-at-close-range/646988（最初のこだまに反応する、という回答） | フォーラム | 中 |
| 送信 | 40kHz を8波（200µs）。音の列の長さは約6.9cm に相当する | https://www.edn.com/wp-content/uploads/2013/07/HC-SR04-datasheet-version-2.pdf、https://kevinboone.me/pi-hcsr04.html | データシート | 高 |
| 複数のこだま | 安価な HC-SR04 は最初のこだまだけを返し、後ろの物は分からない | https://community.robotshop.com/forum/t/reading-multiple-echoes-with-hc-sr04-ultrasonic-sensors/13153 | フォーラム | 中 |

「近い小さな物より遠い大きな物を先に拾う」ことは、時間の順序としては起きない。起きるのは、近い物の反射が弱くてしきい値を超えず、遠い物の反射だけが返る場合である。近距離では送信の余響（リンギング）で近い物が見えないこともある（1.5節）。

### 1.2 データシートの値（版による違い）

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 測れる距離 | 2〜400cm | https://www.elecfreaks.com/download/HC-SR04.pdf | データシート | 高 |
| 測れる距離（別版） | 2〜500cm | https://www.edn.com/wp-content/uploads/2013/07/HC-SR04-datasheet-version-2.pdf | データシート | 高（版で違う） |
| 測れる距離（販売店） | 2cm〜4m | https://www.sparkfun.com/ultrasonic-distance-sensor-hc-sr04.html | メーカー資料 | 中 |
| 分解能 | 0.3cm | https://www.edn.com/wp-content/uploads/2013/07/HC-SR04-datasheet-version-2.pdf、https://www.elecfreaks.com/download/HC-SR04.pdf | データシート | 高 |
| 精度 | ±3mm（到達精度） | https://www.elecfreaks.com/download/HC-SR04.pdf | データシート | 高 |
| 精度（実測） | 相対誤差 −0.5〜−1.5%、絶対誤差 −0.5〜−1.5cm、標準偏差 0.1〜0.5cm（5〜200cm） | https://forum.arduino.cc/t/hc-sr04-tests-on-accuracy-precision-and-resolution-of-ultrasonic-measurement/236505 | 測定記事 | 中 |
| 測れる角度 | 「15°」とだけ書く（全体か片側かは書いていない） | https://www.elecfreaks.com/download/HC-SR04.pdf | データシート | 高（意味は未確認） |
| 測れる角度（別版） | 「effectual angle <15°」 | https://www.edn.com/wp-content/uploads/2013/07/HC-SR04-datasheet-version-2.pdf | データシート | 高 |
| 測れる角度（別版） | 「Effectual Angle <15°、Measuring Angle 30°」 | https://embedded.fel.cvut.cz/sites/default/files/kurzy/lpe/ultrasonic_hc-sr04/HCSR04_DS_Cytron.pdf | データシート | 中（今回の取得はタイムアウト。前回の調査で確認） |
| 周波数 | 40kHz | https://www.elecfreaks.com/download/HC-SR04.pdf | データシート | 高 |
| 周波数（表の誤記） | 表に「40Hz」と書いた版がある（本文は40kHz） | https://www.elecfreaks.com/download/HC-SR04.pdf | データシート | 高（誤記） |
| 送信の回数 | 8波（8サイクル） | https://www.edn.com/wp-content/uploads/2013/07/HC-SR04-datasheet-version-2.pdf | データシート | 高 |
| 計測の間隔 | 50ms 以上を推奨 | https://www.edn.com/wp-content/uploads/2013/07/HC-SR04-datasheet-version-2.pdf | データシート | 高 |
| 計測の間隔（別版） | 60ms 以上を推奨 | https://www.elecfreaks.com/download/HC-SR04.pdf | データシート | 高（版で違う） |
| 物がないとき | Echo が 38ms 間 HIGH のまま | https://www.edn.com/wp-content/uploads/2013/07/HC-SR04-datasheet-version-2.pdf | データシート | 高 |
| 消費電流 | 15mA | https://www.elecfreaks.com/download/HC-SR04.pdf | データシート | 高 |
| 静止電流 | 2mA 未満 | https://www.edn.com/wp-content/uploads/2013/07/HC-SR04-datasheet-version-2.pdf | データシート | 高 |
| 寸法 | 45×20×15mm | https://www.elecfreaks.com/download/HC-SR04.pdf | データシート | 高 |
| Trig のパルス | 10µs 以上 | https://www.edn.com/wp-content/uploads/2013/07/HC-SR04-datasheet-version-2.pdf | データシート | 高 |

「15°」が全体か片側かは、どの版にも書かれていない。1.3節の測定記事を読む限り、全体の半角（片側）が10°前後、全体で20°前後と考えるのが実測に近い。データシートの15°をそのまま「片側15°」と読むと、実測より広くなる。

### 1.3 ビームの広がり（測った人の結果）

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 片側の平均 | 約20°。1m 以内なら最大45°まで拾うという引用もある | https://github.com/GaryDyr/HC-SR04-beam-tests | 測定記事 | 中 |
| 視野（全体） | 横 約20°、縦 約13°（5〜200cm で測定） | https://forum.arduino.cc/t/hc-sr04-tests-on-accuracy-precision-and-resolution-of-ultrasonic-measurement/236505 | 測定記事 | 中 |
| 視野（別の測定） | 横 約20°、縦 約13°（GaryDyr が引用した別の測定） | https://github.com/GaryDyr/HC-SR04-beam-tests | 測定記事 | 中 |
| 16cm 先で横 6cm | 見えなくなった（片側 約20°に相当） | https://www.arxterra.com/field-of-view-testing-for-ultrasonic-hc-s04（数値表は画像で、今回の取得では読めなかった。前回の調査の記録） | 測定記事 | 低 |
| 円柱（直径 3.5インチ＝8.9cm）を横にずらす | 片側 約25°（61cm まで）→ 約20°（一定）→ 166cm から急に落ち、229cm で検出なし | https://github.com/GaryDyr/HC-SR04-beam-tests（Parallax PING の資料の引用。原本 https://www.parallax.com/package/ping-ultrasonic-distance-sensor-product-guide） | メーカー資料（引用） | 中 |
| 取り付けの向き | 横（送受信の円筒を左右に並べる）のほうが視野が広い。90°回すと横が縦の13°になる | https://forum.arduino.cc/t/hc-sr04-tests-on-accuracy-precision-and-resolution-of-ultrasonic-measurement/236505 | 測定記事 | 中 |
| 角度の決まり方 | 目標を「狙う」ように動かすか、目標をセンサに正対させたまま横にずらすかで、検出角が変わる。平らな板で測った値は円柱にそのまま当てはまらない | https://github.com/GaryDyr/HC-SR04-beam-tests | 測定記事 | 中 |

**食い違い**: データシートは15°（全体か片側か不明）、測定記事は「全体で横20°・縦13°」と「片側の平均20°」の両方がある。食い違う理由は、目標の大きさ・向き・「狙った」か「正対」かの違いである（GaryDyr）。**この車体の缶（直径6.5cmの円柱）で測った例は見つからなかった（未確認）。**

### 1.4 円柱（缶）を測った例

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 直径 8.9cm の円柱 | 正面なら 229cm まで検出。ただし検出角は片側20〜25°で、正面から外れると急に消える | https://github.com/GaryDyr/HC-SR04-beam-tests（Parallax PING の資料の引用） | メーカー資料（引用） | 中 |
| 円柱と立方体の比較 | 円柱は音を四方に散らすので、同じ正面幅なら立方体より弱い。1個のセンサでの誤差は円柱 68.78%、立方体 47.06% | https://www.ijsr.net/archive/v6i6/ART20174419.pdf | 論文 | 中 |
| 円柱の大きさの目安 | 直径40cm の円柱は、直径10cm・20cm より強いが、それでも 11cm 角の立方体程度の反射しかしない、という記述がある | https://www.ijsr.net/archive/v6i6/ART20174419.pdf | 論文 | 中 |
| 円柱の限界 | 直径40cm の円柱は 400cm では検出できなかった。400cm で 16cm 角の立方体に相当させるには、直径120cm の円柱が要るという計算 | https://www.ijsr.net/archive/v6i6/ART20174419.pdf | 論文 | 中 |
| アルミ板・アルミ片 | 平らなアルミ板と小さなアルミ片は検出できた（平らな面） | https://github.com/GaryDyr/HC-SR04-beam-tests | 測定記事 | 中 |
| 缶の横と縦 | 円柱を横にずらした測定はあるが、缶を縦にずらした測定は見つからなかった。センサを90°回したときの違いは未確認 | － | － | 未確認 |

円柱は「曲面で音が散る」ため、平らな板より検出角が狭く、距離も短くなる。直径6.5cm の缶は、上の 10cm の円柱よりさらに小さい。**6.5cm の缶で測った例は見つからなかった（未確認）。** 第6節の「缶を拾う角度」が最重要になる理由である。

### 1.5 近い側の限界

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| データシートの最短 | 2cm | https://www.elecfreaks.com/download/HC-SR04.pdf | データシート | 高 |
| 実際に見えない距離 | 約3cm より近い物は、反射が受信側に戻らず見えないことが多い | https://kevinboone.me/pi-hcsr04.html | 測定記事 | 中 |
| 5cm の物 | 7cm と読んだ（近いほど大きくずれる） | https://forum.arduino.cc/t/hc-sr04-bad-reading-at-close-range/646988 | フォーラム | 低 |
| 2cm の物 | 17cm〜380cm の間ででたらめに振れた | https://forum.arduino.cc/t/hc-sr04-bad-reading-at-close-range/646988 | フォーラム | 低 |
| 近距離で不安定な理由 | 送信の8波（約200µs、音の列で約6.9cm）の余響と、受信回路が立ち上がるまでの数サイクル分で、数cm の不確かさが出る | https://forum.arduino.cc/t/hc-sr04-bad-reading-at-close-range/646988 | フォーラム | 中 |
| 近すぎるときの戻り値 | 0（こだま無し）か、でたらめな値か、版によって違う。どれになるかは未確認 | https://forum.arduino.cc/t/hc-sr04-bad-reading-at-close-range/646988 | フォーラム | 未確認 |

ファームウェアは `CLOSE_CM = 10.0`【仮】で「10cm より近いと不安定」とみなしている。データシートの2cm、実測の約3cm よりかなり安全側である。近距離を捨てる判断自体は妥当だが、10cm より内側で缶を見失うと、`DONE_CM = 8.0` の判定まで距離が取れない。

### 1.6 物がないとき（Echo が HIGH のまま）

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| HIGH の時間 | 38ms | https://www.edn.com/wp-content/uploads/2013/07/HC-SR04-datasheet-version-2.pdf | データシート | 高 |
| 38ms の意味 | 片道に換算すると約6.5m（38ms × 343m/s ÷ 2）。測定範囲の外 | 計算（音速は https://forum.arduino.cc/t/hc-sr04-tests-on-accuracy-precision-and-resolution-of-ultrasonic-measurement/236505 の式） | 計算 | 中 |
| 別の報告 | 「そのうち Echo は下がる。タイムアウトは約12m に相当する」 | https://kevinboone.me/pi-hcsr04.html | 測定記事 | 中（38ms と食い違う） |
| その間に Trig を入れると | データシートは「こだまが消えてから次のパルスを送る」「周期は50ms 以上」とだけ書く。無視されるか、前の計測に混ざるかは書いていない | https://www.edn.com/wp-content/uploads/2013/07/HC-SR04-datasheet-version-2.pdf | データシート | 未確認 |
| 前の計測のこだまを拾う | 反射物が多いと、前の計測のこだまを次の計測が拾うことがある | https://kevinboone.me/pi-hcsr04.html | 測定記事 | 中 |

38ms と「12m 相当」は食い違う。38ms はデータシートの値、12m は個体の実測である。**どちらもあり得るので、実機で Echo の HIGH 幅を測る（第6節）。**

### 1.7 計測の間隔

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 推奨（版1） | 50ms 以上 | https://www.edn.com/wp-content/uploads/2013/07/HC-SR04-datasheet-version-2.pdf | データシート | 高 |
| 推奨（版2） | 60ms 以上 | https://www.elecfreaks.com/download/HC-SR04.pdf | データシート | 高 |
| 短くすると | 前の回のこだま・余響を拾い、実際より近い値やでたらめな値になる | https://kevinboone.me/pi-hcsr04.html、https://forum.arduino.cc/t/hc-sr04-bad-reading-at-close-range/646988 | 測定記事・フォーラム | 中 |
| ファームウェアの間隔 | 連続測定の間は `SONAR_GAP_MS = 10`。首振りの1方向は `SERVO_STEP_MS = 40`。接近中は `SONAR_APPROACH_MS = 15` | `firmware/robot_main/robot_main.ino` | 実装 | 高（実装の事実） |
| 実装の評価 | 10ms・15ms・40ms は、データシートの50〜60ms より短い。前の回のこだまを拾うおそれがある | 上のデータシートとの比較 | 計算 | 中 |

接近中は15msごとに測っている。100cm の物の往復は約5.8ms なので時間的には入るが、余響が収まる保証はなく、データシートの推奨の1/4 である。**実機で「15ms と60ms で読みがどう変わるか」を測る（第6節）。**

### 1.8 2個以上を使うとき

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 混信の起き方 | 同時に鳴らすと、片方の送信を受けた側が自分のこだまと誤認し、でたらめな値や計測不能になる | https://forum.arduino.cc/t/multiple-ultrasonic-sensors-close-together/410358 | フォーラム | 中 |
| 避け方 | 1個ずつ順番に鳴らし、前のこだまが消えるまで待つ | https://forum.arduino.cc/t/multiple-ultrasonic-sensors-close-together/410358 | フォーラム | 中 |
| NewPing の例 | 15個のセンサを33ms 間隔で1個ずつ鳴らす（1個あたり495ms に1回） | https://playground.arduino.cc/Code/NewPing/ | メーカー資料（ライブラリ作者） | 高 |
| 2個を33ms で交互に使うと | 1個あたり66ms になり、60ms の推奨を満たす | 計算（NewPing の33ms から） | 計算 | 中 |
| この車体（02案） | FL → FR を33ms ごと、1個あたり66ms | [作戦/02_前の距離センサ2個/車体/車体.md](../作戦/02_前の距離センサ2個/車体/車体.md) | 班の設計 | 高（設計の事実） |
| シミュレーター | 2個のセンサは互いに独立に計算され、混信は起きない | `sim/harness/world.cpp` | 実装 | 高（実装の事実） |

33ms は「別のセンサを鳴らす間隔」であり、同じセンサを33ms で鳴らす意味ではない。同じセンサは60ms 以上あける。この車体の02案はこれを満たすが、01（今の車体）は首振りで40ms ごとに同じセンサを鳴らしており、満たしていない。

### 1.9 Trig と Echo を1本のピンで使う（NewPing の one-pin mode）

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| NewPing の対応 | コンストラクタに同じピンを2回渡すと1本で使える。SRF06 以外のセンサで使える、と書いてある（HC-SR04 を含む） | https://playground.arduino.cc/Code/NewPing/ | メーカー資料（ライブラリ作者） | 高 |
| 実際に動いた例 | Trig と Echo を直結し、NewPing に同じピンを渡して動いた、という報告 | https://hackaday.com/2015/09/22/hc-sr04-isnt-the-same-as-parallax-ping-but-it-can-pretend-to-be/（コメント） | フォーラム | 低 |
| 抵抗を入れる例 | 1kΩ を直列に入れれば、モジュールを改造せずに1本で使える、という報告 | https://hackaday.com/2015/09/22/hc-sr04-isnt-the-same-as-parallax-ping-but-it-can-pretend-to-be/（コメント） | フォーラム | 低 |
| モジュール改造の例 | 基板のプルアップ抵抗を外し、コネクタ側に抵抗を足して1本にした例 | https://hackaday.com/2015/09/22/hc-sr04-isnt-the-same-as-parallax-ping-but-it-can-pretend-to-be/ | フォーラム | 低 |
| 条件 | Echo はモジュールが HIGH/LOW を駆動する出力である。Trig を出力にしている10µs の間や、前の計測の38ms の HIGH が残っている間に、Echo とマイコンの出力がぶつかるおそれがある（未確認） | https://www.edn.com/wp-content/uploads/2013/07/HC-SR04-datasheet-version-2.pdf、https://kevinboone.me/pi-hcsr04.html | データシート | 未確認 |
| 版による違い | 3ピン（GND・5V・Signal）の版や、UART/I2C を足した2020版もある。4ピンの HC-SR04 で1本が使えるかは個体で違うおそれ | https://akizukidenshi.com/goodsaffix/hc-sr04_v20.pdf | データシート | 中 |
| シミュレーター | `pinMode()` が何もしないので、1本でも必ず成功する。電気的な衝突は再現しない | `sim/harness/sim_api.cpp` | 実装 | 高（実装の事実） |

02案は FR を D10 の1本で使う計画である（[車体.md](../作戦/02_前の距離センサ2個/車体/車体.md) 第2節）。**この回路で動くかは実機で確かめるしかない（第6節）。** シミュレーターの「動く」は電気的な裏付けにならない。

### 1.10 音速と温度

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 音速の式 | v = 331.3 + 0.606 × T [m/s]（T は ℃） | https://forum.arduino.cc/t/hc-sr04-tests-on-accuracy-precision-and-resolution-of-ultrasonic-measurement/236505 | 測定記事 | 高（広く使われる式） |
| ÷58.5 が仮定する音速 | 2 ÷ 58.5 cm/µs = 341.9m/s | 計算 | 計算 | 高 |
| ÷58.5 が仮定する温度 | (341.9 − 331.3) ÷ 0.606 ≈ 17.5℃ | 計算 | 計算 | 高 |
| 10℃ のときの誤差 | 音速 337.4m/s。読みは実際より約 +1.3%（1m で約1.3cm 遠くに出る） | 計算 | 計算 | 高 |
| 15℃ のときの誤差 | 音速 340.4m/s。約 +0.4% | 計算 | 計算 | 高 |
| 20℃ のときの誤差 | 音速 343.4m/s。約 −0.4% | 計算 | 計算 | 高 |
| 25℃ のときの誤差 | 音速 346.5m/s。約 −1.3% | 計算 | 計算 | 高 |
| 冬の教室（10〜20℃） | 誤差は約 +1.3%〜−0.4% の範囲。1m で最大1.3cm 程度 | 計算 | 計算 | 高 |
| 湿度・気圧 | 式に入っていない。影響は温度より小さい | https://forum.arduino.cc/t/hc-sr04-tests-on-accuracy-precision-and-resolution-of-ultrasonic-measurement/236505 | 測定記事 | 中 |

÷58.5 は約17.5℃ を仮定した換算である。10〜20℃ の教室なら誤差は1.5% 以内で、缶の直径6.5cm に対して1mm 程度。温度補正を入れなくても、方向の判断には足りる。ただし「1m で1.3cm」は完了の距離（8cm）の判定には効くので、実測で確かめる。

### 1.11 反射しにくい物

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 斜めの面 | 鏡面反射で音が受信側に戻らず、読みが出ないことがある。角度がつくほど弱い | https://github.com/GaryDyr/HC-SR04-beam-tests | 測定記事 | 中 |
| 細い物 | 中心線上のペン（約1cm）は30cm で検出できた、という報告がある。細いほど検出距離が短い | https://github.com/GaryDyr/HC-SR04-beam-tests（引用） | 測定記事 | 低 |
| 柔らかい物 | 布（織りの粗いもの）、泡、皮膚はほとんど返らないことがある。1m 以内なら素材の影響は小さい、という報告もある | https://github.com/GaryDyr/HC-SR04-beam-tests | 測定記事 | 中（食い違う） |
| アルミ缶 | アルミは音をよく反射するが、円筒の側面は曲面なので四方に散る。正面なら検出でき、角度がつくと急に消える | https://www.ijsr.net/archive/v6i6/ART20174419.pdf、https://github.com/GaryDyr/HC-SR04-beam-tests | 論文・測定記事 | 中 |
| 凹凸の多い面 | 散らばって弱くなる。エッジ（缶の飲み口、拉げた所）も散らす | https://www.ijsr.net/archive/v6i6/ART20174419.pdf | 論文 | 中 |
| 水・透明物 | 超音波ではガラスや水面は反射するが、薄いフィルムなどは透過する。今回のフィールドには無い | － | － | 対象外 |

### 1.12 同じ名前の互換品の違い

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 2020版 | 寸法は旧版と互換だが、UART と I2C を追加した版がある | https://akizukidenshi.com/goodsaffix/hc-sr04_v20.pdf | データシート | 高 |
| 距離の表記 | 2〜400cm の版と 2〜500cm の版がある | https://www.elecfreaks.com/download/HC-SR04.pdf、https://www.edn.com/wp-content/uploads/2013/07/HC-SR04-datasheet-version-2.pdf | データシート | 高 |
| 角度の表記 | 15° の版と、Effectual <15°・Measuring 30° の版がある | https://www.elecfreaks.com/download/HC-SR04.pdf、https://embedded.fel.cvut.cz/sites/default/files/kurzy/lpe/ultrasonic_hc-sr04/HCSR04_DS_Cytron.pdf | データシート | 中 |
| タイムアウト | 38ms と書く版と、実測で約12m 相当（約70ms）という報告がある | https://www.edn.com/wp-content/uploads/2013/07/HC-SR04-datasheet-version-2.pdf、https://kevinboone.me/pi-hcsr04.html | データシート・測定記事 | 中（食い違う） |
| RCWL-9610 系 | 同じ外形で制御 IC が違う版がある、という情報は見つかったが、角度・最短距離・タイムアウトの具体的な違いを示す資料は見つからなかった | － | － | 未確認 |
| 見分け方 | 基板の IC の型番を読む。基板の裏表・ピンの並び・半田の形では区別しにくい | － | － | 未確認 |

### 1.13 外乱（モータ・サーボのノイズ、5V の電圧降下）

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| モータを回すと読みが落ちる例 | 11.2cm の物が、モータ PWM 197〜198 のとき 3.5〜5.3cm に落ちた。正しい値と半分ずつ出た | https://community.sparkfun.com/t/hc-sr04-problems-with-geared-motor-running/41277 | フォーラム | 中 |
| 原因の切り分け | センサを別の Arduino に移して電気的に切り離すと安定した。モータの電気ノイズが原因 | https://community.sparkfun.com/t/hc-sr04-problems-with-geared-motor-running/41277 | フォーラム | 中 |
| コンデンサの効果 | 10µF は効果なし。100µF で一部の落ち込みが0 になった | https://community.sparkfun.com/t/hc-sr04-problems-with-geared-motor-running/41277 | フォーラム | 低 |
| 配線 | モータの線からセンサの線を離す、センサの電源ピンの近くにコンデンサを入れる、という助言 | https://community.sparkfun.com/t/hc-sr04-problems-with-geared-motor-running/41277 | フォーラム | 中 |
| サーボの電流 | 1個でピーク約800mA、ストールで800mA 超。2個同時なら1.6A を超え得る | https://lang-ship.com/blog/work/servo-1/ | 測定記事 | 中 |
| 5V の容量 | TA4805S は1A。2個同時は容量を超える（班の想定の裏付け） | [ROBOT.md](ROBOT.md) 第5節、https://lang-ship.com/blog/work/servo-1/ | 班資料＋測定記事 | 中 |
| 電圧降下の影響 | サーボの電流スパイクでマイコンの電源が落ちる例がある。サーボの電源はマイコンと別系統にするか、コンデンサを入れる | https://lang-ship.com/blog/work/servo-1/ | 測定記事 | 中 |

この車体はモータ（TB6612、VM 3.3V）とサーボ（5V）とセンサ（5V）が同じ電池系に載っている。モータのノイズで距離が実際より近く出ると、**「缶が近い」と誤認して寄る**。フェイルセーフ（同じ値を2回確認する、急に近くなったら疑う）が要る。

---

## 2. フォトセンサ RPR-220 と 74HC14

### 2.1 RPR-220 のデータシート

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 発光のピーク波長 | 940nm（赤外） | https://fscdn.rohm.com/en/products/databook/datasheet/opto/optical_sensor/photosensor/rpr-220.pdf | データシート | 高 |
| 受光のピーク波長 | 800nm | https://fscdn.rohm.com/en/products/databook/datasheet/opto/optical_sensor/photosensor/rpr-220.pdf | データシート | 高 |
| 順電圧 VF | 1.34V（typ、IF=50mA） | https://fscdn.rohm.com/en/products/databook/datasheet/opto/optical_sensor/photosensor/rpr-220.pdf | データシート | 中（表の崩れで条件は要確認） |
| 絶対最大の順電流 | 50mA | https://fscdn.rohm.com/en/products/databook/datasheet/opto/optical_sensor/photosensor/rpr-220.pdf | データシート | 高 |
| コレクタ電流 | 0.08〜0.8mA（typ 0.3mA、VCE=2V、IF=10mA、白紙90%の反射） | https://fscdn.rohm.com/en/products/databook/datasheet/opto/optical_sensor/photosensor/rpr-220.pdf | データシート | 高 |
| 暗電流 | 0.5（データシートの表で単位が mA と崩れている。µA と読むのが自然だが未確認） | https://fscdn.rohm.com/en/products/databook/datasheet/opto/optical_sensor/photosensor/rpr-220.pdf | データシート | 低 |
| 応答時間 | 10µs（tr, tf） | https://fscdn.rohm.com/en/products/databook/datasheet/opto/optical_sensor/photosensor/rpr-220.pdf、https://wiki.seeedstudio.com/Grove-Infrared_Reflective_Sensor/ | データシート | 高 |
| 感度が最も高い距離 | 約6mm | http://nanoappli.com/blog/archives/5051（データシート Fig.1 を読んだ値） | 測定記事 | 中 |
| 使える距離の範囲 | 5〜10mm なら、6mm のときの90%以上の感度 | http://nanoappli.com/blog/archives/5051 | 測定記事 | 中 |
| 増幅回路を付けたモジュールの範囲 | 4〜16mm（Grove モジュール。RPR-220＋LMV358） | https://wiki.seeedstudio.com/Grove-Infrared_Reflective_Sensor/ | メーカー資料 | 中 |
| スポットの大きさ | データシートに記載なし | https://fscdn.rohm.com/en/products/databook/datasheet/opto/optical_sensor/photosensor/rpr-220.pdf | データシート | 未確認 |
| 推奨の抵抗値 | データシートに「推奨」の記載なし。測定条件は IF=20mA。5V で 220Ω なら約16mA という設計例がある | http://nanoappli.com/blog/archives/5051 | 測定記事 | 中 |
| 可視光カット | 可視光遮断フィルタ内蔵 | https://fscdn.rohm.com/en/products/databook/datasheet/opto/optical_sensor/photosensor/rpr-220.pdf | データシート | 高 |

**注意**: 6mm が感度のピークで、5〜10mm が使える範囲である。この車体のフォトセンサが床から何mm にあるかは、まだ測っていない。10mm を超えると急に感度が落ちるので、**取り付け高さは最重要の実測項目**である（第6節）。

### 2.2 周りの光の影響

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 可視光 | 可視光遮断フィルタで、蛍光灯や日光の可視成分はかなり遮る | https://fscdn.rohm.com/en/products/databook/datasheet/opto/optical_sensor/photosensor/rpr-220.pdf | データシート | 高 |
| 赤外の外乱 | 完全には遮れない。明るい光が受光部に当たると検出を邪魔する | https://wiki.seeedstudio.com/Grove-Infrared_Reflective_Sensor/ | メーカー資料 | 中 |
| 蛍光灯 | 100Hz（関東は50Hz の2倍）で明るさが脈打つ。センサは直流増幅なので、脈打ちがしきい値をまたぐと出力がばたつくおそれ | －（実測例は見つからず） | － | 未確認 |
| 日光 | 赤外を多く含む。直射で受光部が飽和すると、黒でも白と読むおそれ | －（実測例は見つからず） | － | 未確認 |
| 対策 | センサの周りに遮光のフードを付ける、競技中は直射を避ける、白と黒のしきい値を実機で決める | https://wiki.seeedstudio.com/Grove-Infrared_Reflective_Sensor/ | メーカー資料 | 中 |

### 2.3 光沢のある黒（円形シートの光沢）

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| つや消しの黒 | 「平らなつや消し黒塗装」と「つや消しの黒テープ」は、反射物が無いのとほぼ同じで、コントラストが最も良い | https://www.ttelectronics.com/TTElectronics/media/ProductFiles/Application-Note/App-Note-247-Reflective-Assemblies.pdf | メーカー資料 | 高 |
| 光沢のある面 | 焦点型の反射センサは「研磨した光沢面」の検出が最も得意。鏡のように光を返す | https://www.ttelectronics.com/TTElectronics/media/ProductFiles/Application-Note/App-Note-247-Reflective-Assemblies.pdf | メーカー資料 | 高 |
| 見た目と赤外の違い | 「反射型センサは人間の目と同じように赤外を見る、と思ってはいけない。色が違っても反射特性が同じことがある」 | https://www.ttelectronics.com/TTElectronics/media/ProductFiles/Application-Note/App-Note-247-Reflective-Assemblies.pdf | メーカー資料 | 高 |
| 黒でも赤外を返す例 | 肉眼で真っ黒でも、近赤外は反射する素材がある | https://the-black-market.com/collections/for-nir | メーカー資料 | 中 |
| 黒フェルトテープ | 250〜700nm では非常に低い反射だが、700nm を超えると反射が急に上がる | https://instrumentation.tamu.edu/media/files/SPIE2020/2020-SPIE-11451-129-Characterization_of_the_Reflectivity_of_Various_Black_and_White_Materials_paper.pdf | 論文 | 中 |
| カーボンブラック入りの黒プラ | カーボンブラックは近赤外をほぼ全部吸収するので、近赤外では黒い | https://www.mdpi.com/2073-4360/9/9/435 | 論文 | 中 |
| 角度の影響 | 白い布でも、入射角0°で87%、80°で17% まで落ちる（945nm）。斜めから見ると反射は弱い | https://pmc.ncbi.nlm.nih.gov/articles/PMC10034426/ | 論文 | 中 |
| 円形シートの光沢 | 実施要項 p4 に「円形シートの光沢」の把握が求められている。光沢のある黒は、ある角度でLED の像を受光部に返し、白と読むおそれがある | [RULES.md](RULES.md) 1.3、上のTT Electronics 資料 | 班資料＋メーカー資料 | 未確認（実物のシートで未測定） |

**結論**: 光沢のある黒い円形シートは、センサとの距離・角度が合うと、鏡のように赤外を返して「白」と読む可能性がある。つや消しの黒紙・黒テープはほぼ反射しない。**実物の円形シートで確かめるしかない（第6節）。**

### 2.4 白いベニヤ板の赤外の反射

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 白と黒の一般則 | 白（明るい色）は黒（暗い色）より赤外の反射が多い | https://wiki.seeedstudio.com/Grove-Infrared_Reflective_Sensor/ | メーカー資料 | 高 |
| 白い塗装 | 可視〜近赤外で高い反射を持つ。白い布で0° 87%（945nm） | https://pmc.ncbi.nlm.nih.gov/articles/PMC10034426/ | 論文 | 中 |
| ベニヤ素地 | 木は中程度。表面の塗装・印刷で変わる | https://pmc.ncbi.nlm.nih.gov/articles/PMC10034426/（材料の分類に木材がある） | 論文 | 未確認（数値なし） |
| フィールドの白ベニヤ | 白色ベニヤ板（90×180cm）。表面が塗装か印刷かは未確認 | [RULES.md](RULES.md) 1.1 | 班資料 | 未確認 |
| 汚れ・傾斜 | 汚れや傾斜で反射が変わる。実施要項も「フィールドの現状を把握」と書く | [RULES.md](RULES.md) 1.3 | 公式ルール | 高 |

### 2.5 74HC14（シュミットトリガ）のしきい値

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| VT+（4.5V） | 最小1.7V、typ 2.38V、最大3.15V | https://caeis.etech.fh-augsburg.de/beckmanf/eboard.git/plain/datasheets/nexperia-74hc14d-C5605.pdf | データシート | 高 |
| VT−（4.5V） | 最小0.9V、typ 1.4V、最大2.0V | 同上 | データシート | 高 |
| ヒステリシス（4.5V） | 最小0.4V、typ 0.98V、最大1.4V | 同上 | データシート | 高 |
| VT+（6.0V） | 最小2.1V、typ 3.14V、最大4.2V | 同上 | データシート | 高 |
| VT−（6.0V） | 最小1.2V、typ 1.89V、最大2.6V | 同上 | データシート | 高 |
| ヒステリシス（6.0V） | 最小0.6V、typ 1.25V、最大1.6V | 同上 | データシート | 高 |
| 5V の値 | 4.5V と6.0V の間。typ は VT+ 約2.6V、VT− 約1.6V、ヒステリシス約1.1V 程度（補間） | 上の値から補間 | 計算 | 中 |
| 伝搬遅延 | 15ns（typ、4.5V） | 同上 | データシート | 高 |
| 入力電流 | ±0.1µA（typ） | 同上 | データシート | 高 |

**回路の説明（配布資料の回路は未確認）**: RPR-220 のフォトトランジスタは、光が当たるとコレクタ〜エミッタ間に電流が流れる。一般的には、コレクタを5V、エミッタを抵抗でGND に落とし、エミッタの電圧を74HC14 に入れる（エミッタフォロワ）。この形では、白（よく反射）でエミッタ電圧が上がり、74HC14 の出力はLOW になる。黒では出力がHIGH になる。ファームウェアの `PHOTO_BLACK = HIGH`（黒でHIGH）と一致する。
コレクタ側に抵抗を入れてコレクタ電圧を取る形では、白でコレクタが下がり、74HC14 の出力はHIGH になる。この形だと黒でLOW になり、ファームウェアの極性と逆になる。**どちらの形かは、実機でテスタかLED で確かめる**（第6節）。

74HC14 のヒステリシス（typ 約1V）は、しきい値付近のばたつきを防ぐ。ただし、しきい値をまたぐ位置そのものは、受光量（距離・色・光沢）で決まる。ヒステリシスがあるので、白→黒と黒→白で切り替わる位置が違う（同じ方向に動かしても、往復で位置がずれる）。

### 2.6 黒と白の境目をまたぐとき、出力が切り替わる位置

考え方:

1. 受光量は、センサの真下の「スポット」に入る白と黒の面積比で決まる。
2. 74HC14 のしきい値（typ で受光量の約半分）を横切ったときに出力が変わる。スポットの直径を D とすると、切り替わりはスポットの中心が境目の±D/2 以内に入ったあたりで起きる。
3. ヒステリシスのぶん、白→黒と黒→白で位置がずれる。ずれの量は、スポットの直径と、受光量の変化の急さで決まる。
4. この車体では、フォトセンサは回転の中心から前後とも13.3cm（`PHOTO_OFFSET_CM`【実測 12-16】）・横は -4.10〜+4.10cm（シミュレーターの `photo.sensors`【実測 12-16】。4個で左右が違う）にある。車体が斜めを向いていると、境目をまたぐ位置はセンサの真下からずれる。

**スポットの直径 D はデータシートにない（未確認）。** 実測するまでは、切り替わり位置を「センサの真下の±数mm」としか言えない。第6節の「細い黒線を走査する」で D を測る。

---

## 3. サーボ SG-90

### 3.1 データシートの値

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 速さ | 0.1s/60°（4.8V、無負荷） | https://jamtronic.com/wp-content/uploads/2022/09/SG90-datasheet.pdf | データシート | 高 |
| 速さ（別の版） | 0.12s/60°（4.8V） | https://jamtronic.com/wp-content/uploads/2022/09/SG90-datasheet.pdf（同じPDF に別仕様が併記） | データシート | 中（食い違う） |
| トルク | 1.8kg·cm（4.8V、ストール） | https://jamtronic.com/wp-content/uploads/2022/09/SG90-datasheet.pdf | データシート | 高 |
| トルク（別の版） | 1.2kg·cm（4.8V） | https://jamtronic.com/wp-content/uploads/2022/09/SG90-datasheet.pdf（同じPDF に別仕様が併記） | データシート | 中（食い違う） |
| 電圧 | 4.8〜6.0V（4.0〜7.2V と書く版もある） | https://jamtronic.com/wp-content/uploads/2022/09/SG90-datasheet.pdf | データシート | 中 |
| パルス幅 | 500〜2400µs | https://jamtronic.com/wp-content/uploads/2022/09/SG90-datasheet.pdf | データシート | 高 |
| 周期 | 約20ms（50Hz） | https://jamtronic.com/wp-content/uploads/2022/09/SG90-datasheet.pdf | データシート | 高 |
| パルスと角度 | 「0°は1.5ms、90°は約2ms、−90°は約1ms」（本文）と「500〜2400µs で180°」（別頁）が併記されている | https://jamtronic.com/wp-content/uploads/2022/09/SG90-datasheet.pdf | データシート | 中（食い違う） |
| 中心 | 1450µs（実測。1500µs の個体も多い） | https://lang-ship.com/blog/work/servo-1/ | 測定記事 | 中 |
| 不感帯 | 10µs | https://jamtronic.com/wp-content/uploads/2022/09/SG90-datasheet.pdf | データシート | 高 |
| 不感帯（別のサーボ） | 5µs（TG9e）、7µs（別の9g） | https://jamtronic.com/wp-content/uploads/2022/09/SG90-datasheet.pdf（同じPDF に別製品の仕様が併記） | データシート | 低（SG-90 の値ではない） |
| 回転範囲 | 約180°（固体差があり、160°程度で止まる物もある） | https://jamtronic.com/wp-content/uploads/2022/09/SG90-datasheet.pdf、https://lang-ship.com/blog/work/servo-1/ | データシート・測定記事 | 中 |
| 重さ | 9g | https://jamtronic.com/wp-content/uploads/2022/09/SG90-datasheet.pdf | データシート | 高 |

0.1s/60° は4.8V のときの値である。5V では少し速くなるが、どのくらい速くなるかの資料は見つからなかった（未確認）。ファームウェアの `SERVO_MS_PER_DEG = 2`（500°/s）は、0.1s/60°（600°/s）に余裕を見た値で、妥当である。

### 3.2 実際の速さ・行き過ぎ・戻り精度（測った例）

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 指示した角度との誤差 | 最大1.6°（無名のSG90、レーザーと分度器、1回の測定） | https://forum.arduino.cc/t/sg90-accuracy-tested/683299 | 測定記事 | 低 |
| ガタ（静的） | 約0.3°（手で左右に押した差） | https://forum.arduino.cc/t/sg90-accuracy-tested/683299 | 測定記事 | 低 |
| 行き過ぎ・戻りの差（動的） | 約1.2°（80°→90° と100°→90° で位置が違う） | https://forum.arduino.cc/t/sg90-accuracy-tested/683299 | 測定記事 | 低 |
| 端での行き過ぎ | 0°・180° で約5°行き過ぎてから戻る。中間では起きない | https://leap.tardate.com/kinetics/servomotors/servotest/ | 測定記事 | 中 |
| 中間の角度のずれ | 既定のパルス幅（544〜2400µs）では、45°の指示が実際は約30°（15°ずれ）。`attach(600,2320)` にすると大きく改善 | https://leap.tardate.com/kinetics/servomotors/servotest/ | 測定記事 | 中 |
| 電源が弱いとき | 動きが震える | https://leap.tardate.com/kinetics/servomotors/servotest/ | 測定記事 | 中 |
| 同じ角度への戻り | 専用の測定例は見つからなかった。上のガタ0.3°と動的差1.2°が目安になる | https://forum.arduino.cc/t/sg90-accuracy-tested/683299 | 測定記事 | 未確認 |
| 実際の速さ（測定例） | データシートの0.1s/60°（4.8V）以外の測定例は見つからなかった | － | － | 未確認 |

**首振りの方向の誤差**: 角度の誤差を±1.5°とすると、30cm 先で±0.8cm、50cm 先で±1.3cm に相当する。缶の半径3.25cm に対して無視できない。サーボの角度を「指令値＝実際の角度」として地図に使うと、そのぶん缶の位置推定がずれる。

### 3.3 電流

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 待機 | 約10mA | https://protosupplies.com/product/servo-motor-micro-sg90 | 測定記事 | 中 |
| 待機（別測定） | 約20mA | https://lang-ship.com/blog/work/servo-1/ | 測定記事 | 中 |
| 動いているとき | 100〜250mA | https://protosupplies.com/product/servo-motor-micro-sg90 | 測定記事 | 中 |
| 動いているとき（別測定） | 100mA 強（滑らかに動くとき） | https://lang-ship.com/blog/work/servo-1/ | 測定記事 | 中 |
| ストール | 最大360mA | https://protosupplies.com/product/servo-motor-micro-sg90 | 測定記事 | 中 |
| ストール（別測定） | 800mA 超（台形の波形） | https://lang-ship.com/blog/work/servo-1/ | 測定記事 | 中 |
| 急な移動のピーク | 約800mA | https://lang-ship.com/blog/work/servo-1/ | 測定記事 | 中 |
| ギアの引っかかり | 400mA 以上のスパイクがランダムに出る | https://lang-ship.com/blog/work/servo-1/ | 測定記事 | 中 |
| 2個同時 | ピークで1.6A 程度。TA4805S の1A を超える | 計算（上の800mA×2） | 計算 | 中 |

360mA と800mA は食い違う。測定条件（電源の電圧、負荷、測定器の帯域）が違うためである。**どちらも「1個で数百mA、2個同時なら1A を超え得る」ことを示す。** 班の「2個同時は5V が下がる」という想定は、この範囲で裏付けられる。

### 3.4 ファームウェアの `attach(pin, 800, 2200)` の意味

Arduino の Servo ライブラリは、`attach(pin, min, max)` の min/max を「0°と180°のパルス幅」として使う。`attach(pin, 800, 2200)` では、`write(a)` は次になる。

```
パルス幅[µs] = 800 + a × (2200 − 800) ÷ 180
```

- `write(90)` → 1500µs
- `write(70)` → 1344µs
- `write(110)` → 1656µs

SG-90 のパルス幅と角度の対応は、データシートの中で「1.0〜2.0ms で±90°」と「0.5〜2.4ms で180°」の2通りが併記されている。どちらかで計算すると、指令した±20°に対する実際の角度は次のようになる。

| サーボの対応（仮定） | 1500µs の角度 | 1344µs の角度 | 1656µs の角度 | 指令±20°に対する実際 |
| --- | --- | --- | --- | --- |
| 1.0ms=0°、2.0ms=180° | 90° | 62° | 118° | ±28°（指令より広い） |
| 0.5ms=0°、2.4ms=180° | 94.7° | 79.9° | 109.5° | ±14.8°（指令より狭い） |

同じ `write` でも、実際の首振りは±15°にも±28°にもなり得る。**ファームウェアは「指令した角度＝実際の角度」として缶の方向を計算しているので、この差はそのまま方向の誤差になる。** さらに、1.0〜2.0ms の対応の個体では、`write(10)` が878µs（0°より外）、`write(170)` が2122µs（180°より外）になり、広い首振り（`WIDE_SCAN_DEG = 80`）で機械的な端に当たり、電流が増えるおそれがある。実機で `write(70/90/110)` の実際の角度を測り、`SERVO_CENTER_F/B` と必要なら `attach` の範囲を直す（第6節）。これはコードを変える話なので、ここでは問題の指摘だけにする。

また、`SERVO_CENTER_F = 90`【仮】で `write(90)` が1500µs になる。SG-90 の中心が1450µs の個体なら、正面が約5°ずれる。これも実測で直す項目である。

---

## 4. 缶とフィールドの素材

### 4.1 アルミ缶（直径6.5cm、高さ13.5cm）の超音波の反射

| 項目 | 値 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 材質 | アルミ（金属）。空気との音響インピーダンスの差が大きく、平らな面ならよく反射する | https://github.com/GaryDyr/HC-SR04-beam-tests（アルミ板・アルミ片を検出） | 測定記事 | 中 |
| 形 | 円筒。側面は曲面なので、正面付近の狭い帯しか音を返さない | https://www.ijsr.net/archive/v6i6/ART20174419.pdf | 論文 | 中 |
| 直径の影響 | 直径40cm の円柱でも 11cm 角の立方体程度。直径6.5cm はさらに小さい | https://www.ijsr.net/archive/v6i6/ART20174419.pdf | 論文 | 中（6.5cm は未測定） |
| 検出距離の例 | 直径8.9cm の円柱は正面で229cm まで検出 | https://github.com/GaryDyr/HC-SR04-beam-tests（Parallax の資料の引用） | メーカー資料（引用） | 中 |
| 角度 | 正面から外れると急に消える（片側20〜25°） | https://github.com/GaryDyr/HC-SR04-beam-tests | 測定記事 | 中 |
| 缶の飲み口・拉げ | エッジは音を散らす。凹み・水滴・ラベルで変わる | https://www.ijsr.net/archive/v6i6/ART20174419.pdf | 論文 | 中 |
| 中身 | 空でも中身でも、外側の反射はほぼ同じ（音は金属で反射する） | 機構から | － | 未確認 |
| 6.5cm の缶の実測 | 見つからなかった | － | － | 未確認 |

### 4.2 円形シートと境界のテープに使われそうな素材の赤外の反射

| 素材 | 赤外（940nm 付近）の反射 | 出どころ（URL） | 種類 | 確かさ |
| --- | --- | --- | --- | --- |
| 白いベニヤ（白塗装・白い表面） | 高い。白は黒より反射が多い | https://wiki.seeedstudio.com/Grove-Infrared_Reflective_Sensor/、https://pmc.ncbi.nlm.nih.gov/articles/PMC10034426/ | メーカー資料・論文 | 中 |
| ベニヤ素地（塗装なし） | 中程度。木目・色で変わる | https://pmc.ncbi.nlm.nih.gov/articles/PMC10034426/ | 論文 | 未確認（数値なし） |
| つや消しの黒い紙（ラシャ紙など） | 低い。つや消し黒は「反射物なし」に近い | https://www.ttelectronics.com/TTElectronics/media/ProductFiles/Application-Note/App-Note-247-Reflective-Assemblies.pdf | メーカー資料 | 高 |
| 黒いビニールテープ（つやあり） | つや消しより高い。角度によっては鏡面反射する | https://www.ttelectronics.com/TTElectronics/media/ProductFiles/Application-Note/App-Note-247-Reflective-Assemblies.pdf、https://instrumentation.tamu.edu/media/files/SPIE2020/2020-SPIE-11451-129-Characterization_of_the_Reflectivity_of_Various_Black_and_White_Materials_paper.pdf | メーカー資料・論文 | 中 |
| 黒いフェルトテープ | 可視では低いが、700nm 以上で反射が上がる | https://instrumentation.tamu.edu/media/files/SPIE2020/2020-SPIE-11451-129-Characterization_of_the_Reflectivity_of_Various_Black_and_White_Materials_paper.pdf | 論文 | 中 |
| カーボンブラック入りの黒プラスチック | 近赤外をほぼ吸収する（黒い） | https://www.mdpi.com/2073-4360/9/9/435 | 論文 | 中 |
| 黒い光沢シート（円形シートの候補） | 角度次第で高く反射する。白と誤認し得る | https://www.ttelectronics.com/TTElectronics/media/ProductFiles/Application-Note/App-Note-247-Reflective-Assemblies.pdf、https://the-black-market.com/collections/for-nir | メーカー資料 | 未確認（実物で未測定） |
| アルミ（缶の側面） | 赤外もよく反射する。金属光沢は焦点型センサが最も得意とする | https://www.ttelectronics.com/TTElectronics/media/ProductFiles/Application-Note/App-Note-247-Reflective-Assemblies.pdf | メーカー資料 | 高 |
| ラシャ紙の色（赤・青など） | 染料で変わる。赤は赤外を反射しやすい | https://pmc.ncbi.nlm.nih.gov/articles/PMC10034426/ | 論文 | 中 |

円形シートと境界テープの実物の素材は未確認である（[RULES.md](RULES.md) 第2節）。**「黒だから反射しない」とは限らない。** つや消しか、光沢があるかで結果が変わる。第6節で、実際の円形シートとテープをそのまま測る。

---

## 5. シミュレーターでの扱い

読んだコード: `sim/harness/world.cpp`（距離・フォトセンサ・当たり判定）、`sim/harness/sim_api.cpp`（`pulseIn`・`digitalRead`・サーボ・時間）、`sim/config/default.yaml`（前提値）。

### 5.1 距離センサ（`world.cpp` の `sonar_echo_us`）

シミュレーターの距離モデルは次のとおりである。

1. Echo ピンからセンサを選ぶ。設定に無いピンなら0。
2. `no_echo_hold_ms` の間なら、Trig を無視して0 を返す（`hold_until_us`）。
3. センサの位置（前後 `forward_cm`、左右 `right_cm`）と向き（車体の向き＋`dir_deg`＋サーボ角）から、ビームの中心方向を出す。
4. 生きている缶それぞれについて、距離 r と角度差 α を出す。缶の角度幅は `asin(缶の半径 / r)`。`|α| − 角度幅 > beam_half_deg` なら見えない。
5. 見えた缶のうち、いちばん近い `r − 缶の半径` を選ぶ。ノイズ（`range_noise_sd_cm`、既定0）を足す。`min_range_cm`（2cm）〜`max_range_cm`（100cm）の外は捨てる。
6. 見えなければ、`no_echo_hold_ms`（既定0、資料は38）を立てて0 を返す。
7. 距離を `× 58.5` して µs にし、`echo_delay_us`（450µs）を足してタイムアウトと比べる。超えたら0。

`sim_api.cpp` の `pulseIn` は、0 なら `timeout` ぶん時間を進めて0 を返す。値があれば `echo_delay_us + 幅` だけ時間を進めて幅を返す。`pinMode` は何もしない。

### 5.2 フォトセンサ（`world.cpp` の `photo_black`、`sim_api.cpp` の `digitalRead`）

- 4個の点（設定 `photo.sensors` の前後 `forward_cm`・左右 `right_cm`。並びは PF1, PF2, PB1, PB2）について、その点がフィールドの外なら黒、どれかの缶の中心から `circle_r_cm`（7cm）以内なら黒、それ以外は白。
- 位置は【実測 12-16】（前後 ±13.3cm、左右 -4.10〜+4.10cm）。どのピン（PF1/PF2）が左右どちらかは【要確認】で、いまは PF1・PB1 を左としている。
- 円形シートは、缶を取り除いても残る（`alive` を見ていない）。
- スポットの大きさ、しきい値、素材、光沢、高さ、外光は無い。点が円の内側に入った瞬間に黒になる。
- 境界テープの幅は無い。フィールドの外は黒（テープの内側の縁を x=0, 180、y=0, 90 とみなす）。

### 5.3 サーボ（`sim_api.cpp`）

- `attach` で角度90、`write` で目標角を設定。`sim_servo_step` が `servo.deg_per_s`（600°/s）で実際の角度を目標に近づける。
- 不感帯、行き過ぎ、ガタ、個体差、電圧降下は無い。
- 2個が同時に動いているかを検出してイベントを出すが、電流・5V の降下は計算しない。

### 5.4 調べた性質ごとの「再現している / していない」

| 性質 | シミュレーター | 再現に必要な値・作業 |
| --- | --- | --- |
| ビームの広がり | 再現している（円すい）。ただし既定は `beam_half_deg = 20`（片側20°＝全体40°） | 実測の片側角。データシート15°（全体）なら片側7.5°、測定記事の全体20°なら片側10°。既定の20°は広すぎる |
| 缶を円柱として見る | 一部。角度幅 `asin(R/r)` と距離 `r−R` だけ | 円柱の角度ごとの反射強度（実測）。今は「角度幅に入れば必ず返る」 |
| 最初のこだまだけを返す | 再現している（いちばん近い缶を選ぶ） | 壁・テープ・他の物体を入れるなら、それらの形状 |
| 2cm より近いと測れない | 再現している（`min_range_cm = 2`） | 実測の下限（約3cm、でたらめな値の範囲） |
| 物がないと38ms HIGH | パラメータだけある（`no_echo_hold_ms = 0`、資料は38） | 38 を入れて試す。トリガを無視する挙動もこの値で再現する |
| 計測間隔（50〜60ms） | していない（時間の制約が無い） | 前の回のこだまを拾う模型。`SONAR_APPROACH_MS = 15` の影響を試せるようにする |
| 2個以上の混信 | していない（各センサが独立） | 送信時刻とビームの重なりから、混信を入れる模型 |
| Trig と Echo の1本化 | していない（`pinMode` が何もしない） | 電気的な衝突はシミュレーターでは試せない。実機のみ |
| 距離の誤差 | ガウス雑音だけ（既定0） | 実測の標準偏差（0.1〜0.5cm）と、ときどき出る数cm の短い外れ値 |
| 温度による音速の変化 | していない（58.5 固定） | 温度を入れて `v(T)` で換算する |
| 反射しにくい物（斜め・柔らかい・細い） | していない（角度幅に入れば返る） | 素材・角度ごとの反射率 |
| 材質・光沢（フォトセンサ） | していない（点の内外だけ） | スポット径、しきい値、素材ごとの反射率、光沢の鏡面成分 |
| フォトセンサの高さ | していない（2次元） | 床からの高さと、距離−出力の曲線（6mm ピーク） |
| 外光 | していない | 蛍光灯・日光の強さと、しきい値への影響 |
| サーボの速さ | 再現している（600°/s） | 実測の速さ（0.1s/60° は4.8V） |
| サーボの不感帯・行き過ぎ・ガタ | していない | 実測（10µs、1.2°、0.3° など） |
| サーボ2個の電流・5V 降下 | していない（同時動作のイベントだけ） | 1個・2個の電流波形と TA4805S の特性 |
| 車体の高さ・缶の高さ | していない（2次元） | センサの高さ、缶の高さ、ビームの縦の広がり |
| モータのノイズ | していない | 実測（PWM ごとの誤読の出方） |

### 5.5 シミュレーターの値と、調べた値が合わない点

1. **ビームの半角**: `default.yaml` は `beam_half_deg: 20`。これは片側20°（全体40°）である。データシートは15°（全体と読むのが自然）、測定記事は全体で横20°・縦13°。**既定は実測の2〜2.7倍広い。** 02の `two_front.yaml` もこの値を継承している。12/9 のシミュレーションで「±15°」と置いたのも、片側か全体かが曖昧なままである。
2. **円柱の反射**: シミュレーターは、缶の角度幅に入れば必ずこだまが返る。実際の円柱は角度で反射が急に落ち、IJSR の論文では円柱の誤差が立方体より大きい。**角度を外したときの検出を、シミュレーターは過大に見積もる。**
3. **近距離**: シミュレーターは2cm まで正しく測れる。実際は約3cm より内側で見えなくなり、2cm では17〜380cm のでたらめな値になる報告がある。ファームウェアは10cm で捨てるので実害は小さいが、シミュレーターの「2cm まで見える」は実態と違う。
4. **38ms の扱い**: 既定は `no_echo_hold_ms: 0`。実機は物が無いと38ms HIGH のままなので、この間のトリガは無視される（可能性が高い）。**既定のままだと、物が無いときに15ms ごとにトリガを入れるファームウェアの挙動を再現しない。**
5. **計測間隔**: シミュレーターは、同じセンサを15ms で鳴らしても前のこだまを拾わない。実際は50〜60ms の推奨を下回る。
6. **混信**: 2個のセンサは独立。実際は同時・近接で混信する。
7. **フォトセンサ**: 点が円に入れば黒。実際はスポット径・しきい値・光沢・高さで変わり、光沢のある黒は白と読むことがある。**円形シートの光沢は、シミュレーターでは完全に無視されている。**
8. **サーボの角度**: シミュレーターは指令値どおりに動く。実際は指令±20°が±15°にも±28°にもなり得る（3.4節）。**首振りで測った方向が、シミュレーターと実機でずれる。**
9. **モータのノイズ**: シミュレーターには無い。実際はモータ PWM 197〜198 で11.2cm が3.5〜5.3cm に化けた例がある。**「近い」と誤認して寄る危険は、シミュレーターでは出ない。**

---

## 6. 実機で測ること

調べても決まらず、実機で測るしかない項目である。測った値は [ROBOT.md](ROBOT.md) に日付付きで書く。以下は案であり、道具は班にある物でよい。

### 6.1 優先度の高い測定

| # | 項目 | なぜ実機か | 道具 | 手順 | 記録する値 |
| --- | --- | --- | --- | --- | --- |
| 1 | 缶を拾う角度（30cm・50cm） | 6.5cm の缶の測定例が無い。作戦の成否を決める | 巻尺、分度器（または床に角度の線）、缶、2個のセンサ | センサを床から6.75cm に固定し、缶を30cm 先の正面に置く。センサ（または缶）を1°ずつ横に回し、読みが出る限界を左右で探す。50cm でも同じ。缶を縦にずらす測定は、センサを90°回して行う | 左右の限界角、そのときの距離の読み、読みが0 になった角。水平と垂直の両方 |
| 2 | 近距離の下限と戻り値 | 2cm の仕様と、実際の3cm・でたらめ値の違い | 定規、板、シリアル表示 | 板を20cm から1cm まで5mm ずつ近づけ、各位置で10回読む | 各位置の中央値・ばらつき・0 の回数・最大/最小 |
| 3 | 物がないときの Echo 幅と再トリガ | 38ms か12m 相当か、トリガが無視されるか | オシロスコープ（またはロジックアナライザ）、空の方向 | Echo の HIGH 幅を測る。Trig を10・20・30・40ms 間隔で入れ、Echo がどうなるかを見る | HIGH 幅[ms]、再トリガ時の Echo の形、読みの値 |
| 4 | 計測間隔の影響 | 15ms・40ms が前のこだまを拾うか | 固定した的、シリアル表示 | 同じ距離で、間隔を10・20・33・40・60ms に変えて100回ずつ読む。近い物を途中に置き、前の回のこだまを拾うかを見る | 間隔ごとの平均・標準偏差・外れ値の数 |
| 5 | 2個の混信 | 33ms 交互で本当に干渉しないか | 2個の HC-SR04、8cm 間隔の治具 | 片方だけの読みと、33ms・66ms 交互の読みを比べる。片方の前に物を置き、もう片方の読みが変わるかを見る | 単独と2個の差、混信が出る間隔 |
| 6 | 1本ピン（D10） | 02案の要確認。シミュレーターでは試せない | 1kΩ、ジャンパ、D10 | Trig と Echo を1kΩ でつなぎ、NewPing の1本モードで1000回測る。38ms の HIGH 中にトリガを入れて、発熱・誤読を見る | 成功率、誤読の値、モジュールの発熱 |
| 7 | 温度 | ÷58.5 の誤差が実際にどのくらいか | 温度計、巻尺、1m の的 | 10℃前後と20℃前後で、1m の板を10回ずつ測る | 室温、読み、巻尺との差 |
| 8 | 反射材 | 斜め・柔らかい・細い・アルミ缶の実際 | 板、布、ペン、缶、アルミ板 | 各対象を0°・15°・30°・45°・60°に傾け、30cm と50cm で読む | 読めた角度の限界、距離の誤差 |
| 9 | モータ・サーボのノイズ | 読みが実際より近く出るか | PWM を変えられるスケッチ、5V のオシロ | モータ PWM 100〜230 とサーボ動作の各条件で、固定した的の読みを100回ずつ取る。5V の波形も見る | 誤読の出方、5V の最低電圧、コンデンサの有無の差 |
| 10 | フォトセンサの高さと出力 | 6mm ピーク。取り付け高さが未測定 | スペーサ、白紙、黒紙、テスタ | センサを床から0〜20mm まで1mm ずつ上げ、白と黒で出力を読む | 出力が反転する高さ、白と黒の差が最大の高さ |
| 11 | フォトセンサの素材別 | 円形シートの光沢が最大の懸念 | 実物の円形シート、黒テープ、黒ラシャ、白ベニヤ | 同じ高さで、各素材をセンサの下に置き、出力を読む。光沢シートは角度も変える | 白と黒の出力、光沢シートが白と出る角度・位置 |
| 12 | 境目の切り替わり位置 | 2.6節の考え方を確かめる | 黒白の境目の板、1mm 目盛り | 境目をセンサの下で1mm ずつ動かし、出力が変わる位置を往復で記録する | 白→黒と黒→白の位置の差（ヒステリシス） |
| 13 | スポット径 | データシートに無い | 細い黒線（1mm）、1mm 目盛り | 黒線をセンサの下で動かし、出力が黒になる幅を測る | 黒と読む幅（スポット径の目安） |
| 14 | 外光 | 蛍光灯・日光の影響 | 蛍光灯、窓際 | 白と黒の出力を、蛍光灯のON/OFF、日光の直射/日陰で読む | 出力の変化、誤反転の有無 |
| 15 | サーボの実角度 | 指令±20°が実際何度か | レーザー、壁2m、分度器 | `write(70/90/110)` でレーザーの spot を壁に付け、角度を測る。10往復して戻りも見る | 実角度、行き過ぎ、戻りの差、中心のずれ |

### 6.2 「缶を拾う角度」の詳しい手順（最重要）

1. センサを床から缶の中心高さ（6.75cm）に固定する。首振りは使わず、角度は台の上で分度器か床の線で決める。
2. 缶を30cm 先の正面（0°）に置く。10回測り、中央値を記録する。
3. 缶を横に1cm ずつずらす（角度で約1.9°ずつ）。読みが0 になる、または距離が急に変わる位置を探す。左右それぞれ行う。
4. 50cm でも同じ。ずらす量は1cm（約1.1°）とする。
5. センサを90°回して、同じことを縦方向で行う。取り付けの向きで視野が変わるかを見る。
6. 比較のため、同じ大きさの平らな板（6.5cm 幅）でも測る。円柱と板の違いを数字で残す。
7. 記録: 距離、角度、読み、0 になった角度。**「片側何度で消えたか」を、水平・垂直・30cm・50cm の4通りで表にする。**
8. この角度を、シミュレーターの `beam_half_deg` に入れる値の根拠にする（全体角の半分か、片側角かをはっきり書く）。

### 6.3 「フォトセンサが黒に反応する位置と、円形シートの光沢」の詳しい手順

1. フォトセンサを実際の取り付け高さにする（まず高さを測る。床から何mm か）。
2. 白いベニヤの上に、実物の円形シートを置く。センサを円の中心の真上から、外側へ1mm ずつ動かす（または車体を動かす）。出力が黒に変わる位置を、x 方向と y 方向で記録する。
3. 同じことを、黒いビニールテープの境界で行う。円形シートとテープで切り替わり位置が違うかを見る。
4. 円形シートの光沢の影響: シートを回転させ（0°・45°・90°）、同じ位置で出力を読む。光沢で白と読む角度があれば記録する。シートの上に薄い紙を置いた場合とも比べる。
5. 照明を変えて（蛍光灯の真下、日陰、直射）、同じ測定を繰り返す。
6. 記録: 高さ[mm]、素材、角度、出力（白/黒）、切り替わり位置[mm]、往復の差[mm]。
7. **黒と読むべき所で白と読んだら、その条件（素材・角度・高さ・照明）をそのまま書く。** ファームウェアの `PHOTO_BLACK` の極性も、この測定の前にテスタで確かめる。

### 6.4 測る前に決めておくこと

- フォトセンサの取り付け高さ（床から）。6mm ピークなので、10mm を超えないようにする。
- サーボの `attach` の範囲を、実測の角度に合わせて変えるかどうか（コードを変える作業は別）。
- 距離の読みを「そのまま信じる」か「2回一致を条件にする」か。モータのノイズで数cm の誤読が出るので、接近中は2回一致を推奨する。

### 6.5 未確認で残った項目

- 6.5cm の缶（アルミ）を拾う角度と距離。水平と垂直の違い。
- 円形シートの実物の素材・光沢。光沢で白と誤認するか。
- 境界テープの実物の素材（つや消しか）と幅。
- 白ベニヤの表面（塗装か印刷か）と赤外の反射率。
- フォトセンサの床からの高さ、スポット径、しきい値。
- HC-SR04 の個体のタイムアウト（38ms か12m 相当か）、近距離の戻り値。
- 1本ピン（D10）で動くか。
- SG-90 の実角度（指令±20°に対する実際）、中心のずれ、行き過ぎ、戻り。
- モータ・サーボのノイズで、この車体の読みが実際にどれだけ乱れるか。
- 互換品（RCWL-9610 系）の角度・最短距離・タイムアウトの違い。

---

## 7. 出どころの一覧

1. HC-SR04 データシート（EDN、2010年版）: https://www.edn.com/wp-content/uploads/2013/07/HC-SR04-datasheet-version-2.pdf — 2〜500cm、8波、38ms、50ms、15°、分解能0.3cm。
2. HC-SR04 データシート（ElecFreaks）: https://www.elecfreaks.com/download/HC-SR04.pdf — 2〜400cm、60ms、15°、15mA、±3mm、58 の換算。
3. HC-SR04 データシート（Cytron）: https://embedded.fel.cvut.cz/sites/default/files/kurzy/lpe/ultrasonic_hc-sr04/HCSR04_DS_Cytron.pdf — Effectual <15°、Measuring 30°（今回の取得はタイムアウト。前回の調査で確認）。
4. HC-SR04 2020版マニュアル（秋月）: https://akizukidenshi.com/goodsaffix/hc-sr04_v20.pdf — UART/I2C を追加した版。
5. SparkFun 製品ページ: https://www.sparkfun.com/ultrasonic-distance-sensor-hc-sr04.html — 2cm〜4m、3mm。
6. GaryDyr のビーム試験: https://github.com/GaryDyr/HC-SR04-beam-tests — 片側平均約20°、45°、横20°・縦13°、アルミ板、布、Parallax の円柱試験の引用。
7. RiGonz の精度・視野試験（Arduino Forum）: https://forum.arduino.cc/t/hc-sr04-tests-on-accuracy-precision-and-resolution-of-ultrasonic-measurement/236505 — 全体で横20°・縦13°、誤差、標準偏差、音速の式。
8. Arxterra の視野試験: https://www.arxterra.com/field-of-view-testing-for-ultrasonic-hc-s04 — 棒と紙を横にずらした試験（数値表は画像）。
9. Parallax PING 製品ガイド（GaryDyr が引用）: https://www.parallax.com/package/ping-ultrasonic-distance-sensor-product-guide — 直径8.9cm の円柱で25°→20°、229cm で消失。
10. NewPing ライブラリ: https://playground.arduino.cc/Code/NewPing/ — 1本ピン、15個を33ms 間隔。
11. Hackaday の1本ピン記事: https://hackaday.com/2015/09/22/hc-sr04-isnt-the-same-as-parallax-ping-but-it-can-pretend-to-be/ — 直結・1kΩ・モジュール改造の例。
12. Kevin Boone の HC-SR04 解説: https://kevinboone.me/pi-hcsr04.html — コンパレータのしきい値、強い/弱い反射、3cm の盲点、タイムアウト約12m、前のこだま。
13. 近距離の異常（Arduino Forum）: https://forum.arduino.cc/t/hc-sr04-bad-reading-at-close-range/646988 — 5cm→7cm、2cm→17〜380cm。
14. 複数センサの干渉（Arduino Forum）: https://forum.arduino.cc/t/multiple-ultrasonic-sensors-close-together/410358 — 同時に鳴らすと混信する。
15. 複数のこだま（RobotShop Forum）: https://community.robotshop.com/forum/t/reading-multiple-echoes-with-hc-sr04-ultrasonic-sensors/13153 — 最初のこだまだけを返す。
16. IJSR の円柱・立方体の試験: https://www.ijsr.net/archive/v6i6/ART20174419.pdf — 円柱は散乱、誤差、40cm 円柱≈11cm 立方体、400cm の限界。
17. モータノイズの実例（SparkFun Community）: https://community.sparkfun.com/t/hc-sr04-problems-with-geared-motor-running/41277 — 11.2cm→3.5〜5.3cm、100µF の効果。
18. RPR-220 データシート（ROHM）: https://fscdn.rohm.com/en/products/databook/datasheet/opto/optical_sensor/photosensor/rpr-220.pdf — 940nm/800nm、10µs、0.3mA、暗電流、6mm の特性図。
19. RPR-220 の実験記事（nanoappli）: http://nanoappli.com/blog/archives/5051 — 6mm ピーク、5〜10mm で90%、220Ω の設計例、74HC14 の使い方。
20. Grove 赤外反射センサ（Seeed）: https://wiki.seeedstudio.com/Grove-Infrared_Reflective_Sensor/ — 4〜16mm、白は黒より反射、明るい光で乱れる、10µs。
21. TT Electronics の反射センサ応用資料: https://www.ttelectronics.com/TTElectronics/media/ProductFiles/Application-Note/App-Note-247-Reflective-Assemblies.pdf — 焦点型/非焦点型、つや消し黒は反射しない、光沢面はよく反射、色と赤外は一致しない。
22. 黒白材料の反射率（Texas A&M、SPIE 2020）: https://instrumentation.tamu.edu/media/files/SPIE2020/2020-SPIE-11451-129-Characterization_of_the_Reflectivity_of_Various_Black_and_White_Materials_paper.pdf — 黒フェルトテープは700nm 以上で反射が上がる。
23. 945nm の角度依存反射率（Data in Brief）: https://pmc.ncbi.nlm.nih.gov/articles/PMC10034426/ — 白い布で0° 87%、80° 17%。
24. 黒でも近赤外を反射する素材（Musou Black）: https://the-black-market.com/collections/for-nir — 肉眼で黒でも近赤外は反射する。
25. 黒プラスチックと近赤外（Polymers）: https://www.mdpi.com/2073-4360/9/9/435 — カーボンブラックは近赤外を吸収する。
26. 74HC14 データシート（Nexperia）: https://caeis.etech.fh-augsburg.de/beckmanf/eboard.git/plain/datasheets/nexperia-74hc14d-C5605.pdf — VT+、VT−、ヒステリシス、伝搬遅延。
27. SG90 データシート: https://jamtronic.com/wp-content/uploads/2022/09/SG90-datasheet.pdf — 0.1s/60°、1.8kg·cm、500〜2400µs、10µs、20ms。
28. SG90 の電流測定（Lang-ship）: https://lang-ship.com/blog/work/servo-1/ — 待機20mA、滑らか100mA、ピーク800mA、ストール800mA 超、スパイク400mA、中心1450µs。
29. SG90 の電流（ProtoSupplies）: https://protosupplies.com/product/servo-motor-micro-sg90 — 10mA、100〜250mA、360mA。
30. SG90 の精度試験（Arduino Forum）: https://forum.arduino.cc/t/sg90-accuracy-tested/683299 — 誤差1.6°、ガタ0.3°、動的1.2°。
31. SG90 の位置決め試験（LEAP）: https://leap.tardate.com/kinetics/servomotors/servotest/ — 端で5°の行き過ぎ、中間で15°のずれ、attach(600,2320) で改善。

---

## 付録: この文書から言えること（作戦・シミュレーション向け）

1. **缶の角度は、シミュレーターの既定（片側20°）より狭い可能性が高い。** データシート15°（全体）なら片側7.5°、測定記事の全体20°なら片側10°。02案の「間隔8cm・内向き5°」は、片側10°でも成り立つ計算になっている（[車体.md](../作戦/02_前の距離センサ2個/車体/車体.md) 第1.1節）が、片側7.5°まで狭いと 40cm 先の許容が狭くなる。
2. **円柱の反射は角度で急に落ちる。** シミュレーターの「角度幅に入れば返る」は楽観的である。実測の角度を `beam_half_deg` に入れ、できれば角度ごとの反射の重みも入れる。
3. **モータのノイズで数cm の誤読が出る。** 接近中は「同じ値が2回続くまで信じない」などのフェイルセーフが要る。
4. **サーボの指令角度と実際の角度は一致しない。** ±20°の指令が±15°にも±28°にもなり得る。実測してから、方向の計算に使う。
5. **フォトセンサは高さ6mm がピーク。** 取り付け高さを10mm 以下にし、光沢のある円形シートは実物で確かめる。
