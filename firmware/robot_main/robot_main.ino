#include "Arduino.h"
#include "avr/io.h"
#include "Servo.h"
//==================================================================
//  探索ロボット F3班 本番用プログラム
//  作戦5: 外周を右回り + 真後ろが近いときだけ後ろで取る
//  Arduino UNO
//  2026.12.04  Rev.0.1（実機では未確認。定数はほぼ全部「仮」）
//  2026.12.09  Rev.0.2  PC上のシミュレーションで見つかった問題を直した（下の【Rev.0.2】の箇所）
//   ・境界で戻ったあと同じ道を走り続ける無限ループを止める（ESCAPE の回数を数える）
//   ・黒を踏んだとき、すぐ前に缶が見えれば円とみなす（推定位置だけで判断しない）
//   ・完了時の位置の直し方を、向きを半分だけ寄せる形にし、どの缶か測った位置で選び直す
//   ・首振りで同じ距離が並んだときは、その範囲の真ん中を缶の方向にする
//   ・35cmより遠い缶は25cmまで寄ってから測り直す
//   ・停止時間にブレーキ分の余裕を足す、スタート位置を定数にする
//  2026.12.10  配線の変更に合わせ、後ろのサーボと後ろの距離センサ Trig のピンを入れ替えた（D9⇔A5）
//  2026.12.15  Rev.0.3  モータドライバの JP1 が短絡してある（STBY は Vcc 直結で常に High）ので、
//               STBY を D3 で操作する3行を止めた（下の【Rev.0.3】の箇所）。D3 は空きピン。
//               起動直後は、ドライバ内部の 200kΩ プルダウンと setup() のブレーキでモータは止まっている
//  2026.12.15  Rev.0.4  サーボを 0〜180度まで回すと基板にぶつかるので、30〜150度（正面±60°）に制限した
//               （SERVO_MIN / SERVO_MAX）。広い首振りも ±80° → ±60° にした（下の【Rev.0.4】の箇所）
//  2026.12.15  Rev.0.5  見直しで見つかった点を直した（下の【Rev.0.5】の箇所）。ピン・モータの論理・定数は変えていない
//   ・遠い缶を狙っているとき、手前 25cm 以内に別の物があると「測り直し→同じ缶を選ぶ」を
//     くり返して動かなくなるので、測り直しは缶ごとに1回までにした
//   ・前の測定の Echo がまだ High のときは測らない（センサが Trig を受け付けないため）。見失いには数えない
//   ・MODE_SENSOR の表示で、反射なしを「--」、Echo が High のままを「busy」と出す（0.0 と区別するため）
//   ・起動時に版と MODE を表示する（いまどのプログラムが入っているか確かめるため）
//  2026.12.16  Rev.0.6  サーボの正面と向きを実機で測った値にした（下の【Rev.0.6】の箇所）。
//               前 SERVO_CENTER_F 90→100、後ろ SERVO_CENTER_B 90→82。向きは前後とも +1 のまま（時計回り）
//               角度の範囲を前後別にした。前は正面±80°（20〜180）、後ろは正面±60°（22〜142）。12/16 に車体で
//               振って、基板に当たらないことを確かめた（sketches/_diag/servo_swing_front・rear・servo_probe_front）。
//               広い首振り（前だけが使う）を ±60° → ±80° にした（20°刻みで7方向→9方向、scD[9] にちょうど入る）
//               左右のモータのピンを入れ替えた（右 D5/A0/A1、左 D6/A2/A3）。実機で左右が逆に回ったため（12/16 check5a・5b）
//               INVERT_L / INVERT_R を true にした。前進の指令で左右とも後ろに回ったため（12/16 test_pulse）
//  2026.12.16  Rev.0.7  速さの表 SPEED_CMS を実測値にした（12/16 test_pulse 8b、差分法）。PWM100→18.3、150→28.3、
//               200→36.7 cm/s。230 は測っていないので 150〜200 の傾きで延ばした【仮】41.7。MODE を MODE_RUN にした
//  2026.12.16  Rev.0.8  12/16 の試走（動画）で、角の近くでその場で回るうちに車体の端がテープを越えて缶を押し出した。
//               フォトセンサは高さを直して動くようになった。次を直した（下の【Rev.0.8】の箇所）
//   ・その場で回っている間も境界を見る。回り始めは白だった側が黒を踏んだら、止めて反対へ下がる
//   ・境界から戻る距離 ESCAPE_CM を 8→15cm。戻る途中で進む側が黒を踏んだら、そこで止める（角で反対の辺を越えない）
//   ・境界を踏んだら、推定位置をその辺に合わせて直す（推定がずれたまま同じ所を踏み続けないように）
//   ・位置の積算に、モータの動き出しの遅れ（約0.12秒、12/16 8b の 1000ms と 2500ms の差から）を入れた
//   ・TRACK_CM 12→11.0（12/16 8c の r1000・l1000 から）
//   ・USB をつないだまま走らせてログを取れるようにした。START_BY_SERIAL=true のときは、シリアルで 's' を
//     受け取るまで走り出さない（USB をつないだまま SW を ON にしても勝手に動かない）。本番は false にする
//   ・ログを増やした（0.1秒ごとの状態、首振りの結果、境界を踏んだときのセンサと位置）
//  2026.12.16  Rev.0.9  17時台の試走で、首振り22回がすべて「反射なし(0)」になり、缶を全部飛ばした。診断スケッチ
//               （sketches/_diag/sonar_timing ほか）で次がわかったので直した（下の【Rev.0.9】の箇所）
//   ・前の首を動かした直後、前の距離センサが Trig に反応しなくなる（Echo が上がらない）ことがある。
//     多くは約0.77秒で戻るが、3秒以上戻らないこともあった。後ろのセンサは同じときも正常。
//     これまでは「反応しない」を「反射なし(0)」と区別できず、缶がないとみなしていた
//     → ping() が -2（応答なし）を返すようにし、首振りでは同じ向きで応答するまで測り直す（SCAN_NORESP_MS まで）。
//       接近中に応答なしが続いたら、その場で止まって待つ
//   ・Echo は Trig から約2.24ms 遅れて上がる（今のセンサの実測）。pulseIn の打ち切り 6.5ms にはこの遅れも
//     含まれるので、約73cm より遠い缶が 0 になっていた → SONAR_TIMEOUT_US 6500→9000
//   ・反射なしのとき Echo は約47ms High のまま（実測）。打ち切り後に Echo が High なら「反射なし(0)」、
//     Low のままなら「応答なし(-2)」と見分ける
//  2026.12.16  Rev.0.10  17:25 の試走（logs/run_1216_1725.log、動画 IMG_5551）で、缶から離れた所で完了の音が鳴った。
//               接近中の距離が 61→19.7→12.2→18.5→29.1→0.4 と飛び、0.4cm を本物とみて guard（3cm 以内）で止まっていた。
//               guard の3回は 0.4・1.7・0.1cm で、どれもセンサが測れない近さ（HC-SR04 は 2cm から）
//   ・SONAR_MIN_CM（2cm）未満は雑音として捨てる（ping は -2 を返し、応答なしと同じに扱う）
//   ・guard は GUARD_CM 以内が GUARD_CONFIRM 回続いたときだけにする
//   ・首を1回動かすごとに 15〜40% の確率で前のセンサが 0.5〜0.8秒 固まる（待ち時間 40〜300ms で差がない、
//     sketches/_diag/sonar_settle）。コードでは避けられないので、ハードを直すまで首振りは遅いまま
//     → 18時台に電池を充電したものに替えたら固まらなくなった（原因は電池の減り）
//  2026.12.16  Rev.0.11  18:35 の試走（logs/run_1216_1835.log、動画 IMG_5555）で、5回完了したのに点数が 20 のままだった。
//               缶の円（y=81 の列）を縁（y=90）と取り違え、推定位置を台の外（y=96〜99）へずらしていた。
//               そのため完了のときの缶の選び直しで、毎回同じ缶になっていた。境界の位置合わせ（fixPoseAtBoundary）を次のときだけにした
//   ・踏んだ側のフォトセンサが、その縁へ向かって進んでいる（向きの成分が FIX_DIR_MIN 以上）
//   ・直したあとのロボットの中心が台の中（0〜180、0〜90）にある
//   ・踏んだ所が地図の缶の円の近く（photoNearCircle）ではない
//   ・完了のログに、選び直したあとの缶の番号（matched）を出す
//  2026.12.16  Rev.0.12  首を一気に回すと、着いたあと前の距離センサが 0.4〜1.5秒固まった（diag/sonar_side）。
//               配布 sketch6 Rev.4 と同じく、首を 1°ずつ、1°あたり SERVO_GLIDE_MS かけて回すようにした（updateServo）。
//               首振りは、首が着いてから SERVO_SETTLE_MS 待って測る。前後の首は同時に動かさない（片方が着くまでもう片方は待つ）
//  2026.12.16  Rev.0.13  19:20 の試走（logs/run_1216_1920.log）で、缶3 を取ったあと缶4 へ向かう途中に缶3 がまっすぐ間にあり、
//               缶3 の円を踏む → 缶3 を見つけて寄る → 缶3 で完了、を4回くり返した（点数は 20 のまま）。次の2つを直した
//   ・完了して下がったら、まず今取った缶の経由点へ戻ってから次の経由点へ行く（viaPrev）。下の列・上の列では列と平行に動くので、取った缶の円を横切らない
//   ・前の首振りで、測った位置が直前に取った缶から LAST_CAN_EXCLUDE_CM 以内なら、その向きは使わない（MATCH_CM より広く見る）
//   ・班の判断で「前だけで外周する」ことにした。経由点へは必ず前進で向かう（GOTO_FORWARD_ONLY）。
//     後ろで取る動き（ENABLE_REAR_GRAB）は前から false のまま。後退は、完了後の BACKOFF と境界を踏んだときの ESCAPE だけ
//
//  もとにした資料
//   ・班共有資料(F3班・最新版): ピン割り当て、缶と経由点の座標、作戦5の動き、
//     完了の判定、処理の周期、dir で前後を入れ替える組み方
//   ・配布サンプル sketch1(超音波) / sketch2(フォトセンサ) / sketch5(モータ) /
//     sketch6(サーボ Rev.4): ピンの書き方、Trig の出し方、距離の換算 /58.5、
//     IN1/IN2 の組み合わせ(前進・後退・ブレーキ)、STBY、attach(pin,800,2200)
//
//  配布サンプルから変えたところ
//   ・delay() で待たず、millis() で時間を見て状態を進める（班共有資料の方針）
//   ・超音波は while 待ちではなく pulseIn にタイムアウトを付けた（100cm 打ち切り）。
//     缶が見えないときにプログラムが止まらないようにするため
//   ・ピンがポートをまたぐので、AVR のポート直接書き込みではなく digitalWrite を使う
//   ・シリアルは 9600 ではなく 115200bps（表示で 1 ループが遅くならないように）。
//     シリアルモニタの速度を 115200 に合わせること
//
//  座標（班共有資料の「前提」の章と同じ）
//   左上の角が原点、x は右向き 0〜180cm、y は下向き 0〜90cm。
//   向きは上が 0°、右が 90°、時計回りが正。スタートは (90,45) で 90° を向く。
//
//  使い方: 下の MODE を切り替えて書き込む。最初は MODE_SENSOR（モータは回らない）。
//==================================================================

//------------------------------------------------------------------
//  動作モード
//------------------------------------------------------------------
#define MODE_RUN           0  // 本番（作戦5で走る）
#define MODE_SENSOR        1  // センサの値を表示するだけ。モータは止めたまま
#define MODE_CAL_STRAIGHT  2  // CAL_DIST_CM だけ前進→後退。実際の距離と曲がり方を測る
#define MODE_CAL_TURN      3  // その場で 360° 回る（推定）。実際の角度を測る

const uint8_t MODE = MODE_RUN;   // 【2026.12.16 Rev.0.7】MODE_SENSOR→MODE_RUN（実機で走らせる）

// 【Rev.0.8】true: シリアルで 's' を受け取ってから走り出す（USB をつないでログを取るとき）。
//   ★本番（USB なし）は false にする。true のままだと、いつまでも走り出さない
const bool START_BY_SERIAL = true;

// 後ろで取る動きを使うか。班共有資料の進め方どおり、前で取れるのを確かめてから true にする
const bool ENABLE_REAR_GRAB = false;
const bool GOTO_FORWARD_ONLY = true;   // 【Rev.0.13】true: 経由点へは必ず前進で向かう（後ろ向きに走らない）

//------------------------------------------------------------------
//  ピン割り当て（班共有資料「ピン割り当てと電源」/ インターフェース仕様表）
//------------------------------------------------------------------
// 【2026.12.16 左右入れ替え】実機で D5/A0/A1 が右、D6/A2/A3 が左のタイヤを回した（check5a・5b）。配線はそのままで、ピンを入れ替えた
#define M1_PWM      5   // 右モータ 速度【2026.12.16 6→5】
#define M1_IN1     14   // 右モータ 方向（A0）【2026.12.16 A2→A0】
#define M1_IN2     15   // 右モータ 方向（A1）【2026.12.16 A3→A1】
#define M2_PWM      6   // 左モータ 速度【2026.12.16 5→6】
#define M2_IN1     16   // 左モータ 方向（A2）【2026.12.16 A0→A2】
#define M2_IN2     17   // 左モータ 方向（A3）【2026.12.16 A1→A3】
// #define STBY     3   // 【Rev.0.3】JP1 短絡で STBY は常に High。Arduino にはつながない（D3 は空き）
#define SERVO_F_pin 10  // 前のサーボ
#define SERVO_B_pin  9  // 後ろのサーボ【12/10 A5→D9に変更】
#define Trig_F     12   // 前の距離センサ
#define Echo_F     13
#define Trig_B     19   // 後ろの距離センサ（A5）【12/10 D9→A5に変更】
#define Echo_B     11
// 【2026.12.16 実測】フォトセンサの前後が資料と逆だった。check3a（D2・D4）で後ろ、check3b（D7・D8）で前が反応した。
//   前を D7・D8、後ろを D2・D4 にした（元は前 D2/D4、後ろ D7/D8）。組の中の左右（PF1 と PF2 のどちらが右か）は未確認
#define PF1_pin     7   // 前のフォトセンサ（Vp0）【12/16 2→7】
#define PF2_pin     8   // 前のフォトセンサ（Vp1）【12/16 4→8】
#define PB1_pin     2   // 後ろのフォトセンサ（Vp2）【12/16 7→2】
#define PB2_pin     4   // 後ろのフォトセンサ（Vp3）【12/16 8→4】
#define ALARM_pin  18   // ブザーとLED（A4, DA1, 2SK4150 のゲート）

//------------------------------------------------------------------
//  定数。【資料】は班共有資料・手引きの値、【仮】は実測で置き換える値
//------------------------------------------------------------------
// --- モータ ---
const int PWM_MAX       = 230;  // 【手引き】VM3.3V、FA-130定格3V なので約90%から
const int PWM_MIN       = 100;  // 【手引き】これ未満は止まりやすい
const int PWM_CRUISE    = 200;  // 【仮】巡航
const int PWM_SLOW      = 130;  // 【仮】缶の手前、移動の終わり
const int PWM_BACK      = 150;  // 【仮】後退（資料のシミュレーションは後退22cm/s）
const int PWM_TURN      = 150;  // 【仮】その場旋回
const int PWM_TURN_SLOW = 110;  // 【仮】目標の向きの手前
const int PWM_RAMP      = 20;   // 【資料】10msあたりの PWM の変化の上限
const unsigned long MOTOR_TICK_MS    = 10;  // 【資料】モータ指令の更新周期
const unsigned long REVERSE_BRAKE_MS = 50;  // 【資料】前進と後退の切り替えに挟むブレーキ

// 左右の補正（%）。【資料】1mまっすぐ走らせて前進・後退それぞれで決める
const int TRIM_L_FWD = 100, TRIM_R_FWD = 100;
const int TRIM_L_BACK = 100, TRIM_R_BACK = 100;
// 前進の指令で逆に回るモータを true にする（配線とギアボックスの向きしだい）【仮】
const bool INVERT_L = true;   // 【2026.12.16 実測 false→true】IN1=High（前進の指令）で左右とも後ろに回った（test_pulse 8a）
const bool INVERT_R = true;   // 【2026.12.16 実測 false→true】同上

// 速さの表（PWM → cm/s）。ギア114.7:1。【2026.12.16 Rev.0.7 実測】test_pulse 8b の差分法（1000ms と 2500ms の差）
const int   SPEED_PWM[] = {90, 100, 150, 200, 230};
const float SPEED_CMS[] = {0.0, 18.3, 28.3, 36.7, 41.7};  // 【Rev.0.7】旧 {0, 15, 24, 32, 36}。230 の 41.7 は【仮】
const int   N_SPEED = sizeof(SPEED_PWM) / sizeof(SPEED_PWM[0]);
// 実効トレッド（cm）【仮】。MODE_CAL_TURN で実際に回った角度を測り、
//   TRACK_CM ← TRACK_CM × 360 ÷ 実際の角度 で直す
const float TRACK_CM = 11.0;   // 【2026.12.16 Rev.0.8 実測 12→11.0】p150 の r1000 270°・l1000 250° を、動き出しの遅れ込みで割り戻した。
                               //   左右の差（右が少し速い）と l2000 の測り直しは残っている
// 【Rev.0.8】モータの動き出しの遅れ（秒）。8b の 1000ms と 2500ms の差から、どの速さでも約0.12秒ぶん短く走った
//   （p100 2.3cm、p150 3.1cm、p200 4.2cm）。止めるときはブレーキですぐ止まるとみなす
const float MOTOR_LAG_S = 0.12;

// --- 車体と缶の形 ---
const float SONAR_OFFSET_CM = 9.0;   // 【資料】回転中心から距離センサまで（式の a）
const float PHOTO_OFFSET_CM = 10.5;  // 【仮】回転中心からフォトセンサまで（全長23cmから推定）
const float CAN_R_CM        = 3.25;  // 【資料】缶の直径6.5cm
const float CIRCLE_R_CM     = 7.0;   // 【資料】円形シートの半径

// --- 判定のしきい値 ---
const float DONE_CM        = 8.0;   // 【資料】完了の距離（約8cm、要実測）
const float GUARD_CM       = 3.0;   // 【仮】円が見えなくてもこれより近ければ止まる（缶に当てない保険）
const uint8_t GUARD_CONFIRM = 2;    // 【Rev.0.10】GUARD_CM 以内が続けてこの回数なら止まる（1回だけの雑音で止まらない）
const float SONAR_MIN_CM   = 2.0;   // 【Rev.0.10】これより近い値は雑音として捨てる（HC-SR04 は 2cm から）
const float CLOSE_CM       = 10.0;  // 【仮】これより近いと超音波が不安定になるので惰性で寄る
const float SLOW_ZONE_CM   = 20.0;  // 【資料】残り20cm以下は寄りの速さ
const float FRONT_MAX_CM   = 80.0;  // 【資料は25〜70cm】スタートから1番の缶が約70cmなので80にした
const float REAR_GRAB_CM   = 20.0;  // 【資料】後ろの距離センサの読みで約20cm以内なら後ろで取る
const float JUMP_CM        = 15.0;  // 【仮】接近中に前回より急に遠くなったら見失ったとみなす
const float MATCH_CM       = 12.0;  // 【仮】測った缶の位置と地図の缶の位置のずれの許容
const float CIRCLE_IGNORE_CM = CIRCLE_R_CM + 6.0;  // 【仮】フォトセンサが缶の中心からこれ以内なら黒は円とみなす
const float BOUNDARY_SONAR_CM = 15.0; // 【Rev.0.2】【仮】黒を踏んだとき先頭側でこれより近くに物があれば円とみなす
const float FAR_CM         = 35.0;  // 【Rev.0.2】【仮】これより遠い缶は、いったん RESCAN_CM まで寄ってから測り直す
const float RESCAN_CM      = 25.0;  // 【Rev.0.2】【仮】
const float SCAN_SAME_CM   = 1.5;   // 【Rev.0.2】【仮】首振りでいちばん近い距離からこの差以内なら同じ缶とみなす
const float WIDE_NEAR_CM   = 20.0;  // 【Rev.0.2】【仮】広い首振りで、地図と合わなくてもこれより近ければ缶とみなす
const float CORR_MAX_CM    = 20.0;  // 【Rev.0.2】【仮】完了時に、測った缶の位置から地図の缶を選び直す範囲
const float LAST_CAN_EXCLUDE_CM = 20.0;  // 【Rev.0.13】【仮】首振りで、直前に取った缶からこれ以内の物は使わない（完了時に選び直す範囲と同じ）
const float BACKOFF_CM     = 10.0;  // 【資料】完了後に下がる距離
const float ESCAPE_CM      = 15.0;  // 【Rev.0.8 8→15】【仮】境界を踏んだときに戻る距離。8 では実際は 5cm ほどしか戻らず、
                                    //   そのあとその場で回って端がテープを越えた（12/16 試走）
const float BOUNDARY_FIX_CM = 12.0; // 【Rev.0.8】【仮】境界を踏んだとき、推定のフォトセンサ位置から辺までがこれ以内なら位置を直す
const float FIX_DIR_MIN     = 0.3;  // 【Rev.0.11】【仮】踏んだ側が縁へ向かう向きの成分（cos）がこれ以上のときだけ直す（約72°以内）
const float MAX_SONAR_CM   = 100.0; // 【手引き】100cmで打ち切り
const unsigned long SONAR_TIMEOUT_US = 9000;  // 【Rev.0.9 6500→9000】Echo の立ち上がりの遅れ 約2240us（実測）+ 100cm×58.5us + 余裕
const unsigned long SONAR_RETRY_MS  = 20;     // 【Rev.0.9】応答なし・測定中のとき、次に測り直すまで
const unsigned long SCAN_NORESP_MS  = 1200;   // 【Rev.0.9】首振りで1つの向きを測り直す上限（応答なしは多くが約0.77秒で戻った）
const unsigned long NORESP_STOP_MS  = 100;    // 【Rev.0.9】接近中に応答なしがこれより続いたら止まって待つ

const int REAR_SCAN_DEG  = 20;  // 【資料】真後ろ±20°
const int FRONT_SCAN_DEG = 20;  // 【資料】寄る前の測り直し±20°
const int WIDE_SCAN_DEG  = 80;  // 【2026.12.16 Rev.0.6 実測 60→80】前の首は正面±80°まで当たらない（資料は±90°。Rev.0.4 で±60にしていた）。
                                // 2*80/20+1 = 9方向で scD[9] の上限ちょうど。これより広げるなら scD の大きさも直す
const int SCAN_STEP_DEG  = 10;  // 【資料】5方向
const int WIDE_STEP_DEG  = 20;

const uint8_t BOUNDARY_CONFIRM = 2;  // 【資料】境界は2回連続の黒
const uint8_t CIRCLE_CONFIRM   = 3;  // 【資料】円は3回連続の黒
const uint8_t APPROACH_MISS_MAX = 4; // 【仮】接近中に続けて見失ったら測り直す
const uint8_t MAX_RETRIES = 2;       // 【仮】同じ缶を測り直す回数。超えたら次の缶へ
const uint8_t ESCAPE_DIRECT = 2;     // 【Rev.0.2】【仮】同じ缶で境界を踏んだのがこの回数になったら、経由点へ行かずその場で探す
const uint8_t ESCAPE_MAX    = 5;     // 【Rev.0.2】【仮】同じ缶で境界をこの回数踏んだら、その缶は飛ばす

// --- 時間 ---
const unsigned long START_DELAY_MS  = 1000;  // 【仮】電源を入れてから走り出すまで（スタートの合図は要確認）
const unsigned long STOP_MS         = 2200;  // 【資料】停止とLED・ブザー（規定2秒以上）
const unsigned long STOP_SETTLE_MS  = 200;   // 【Rev.0.2】【仮】ブレーキをかけてから車輪が止まるまでの余裕。
                                             //   STOP_MS はこの後から数える（実機で止まるまでの時間を測って直す）
const unsigned long APPROACH_TIMEOUT_MS = 4000;  // 【資料】接近4秒
const unsigned long REAR_TIMEOUT_MS     = 2000;  // 【資料は1秒】114.7:1で遅くなる見込みなので仮に2秒
const unsigned long CLOSE_CREEP_MS  = 800;   // 【仮】近すぎて測れないときに惰性で寄る最長時間
const unsigned long SONAR_APPROACH_MS = 15;  // 【資料】接近中の測定周期
const unsigned long SONAR_GAP_MS    = 10;    // 【sketch1】続けて測るときは間を空ける
const unsigned long PHOTO_MS        = 3;     // 【仮】フォトセンサを読む周期（連続回数の数え方の単位）
const unsigned long SERVO_MS_PER_DEG = 2;    // 【SG90仕様 0.1s/60°】に余裕をみた値
const unsigned long SERVO_STEP_MS   = 40;    // 【資料】1方向あたり約30〜40ms
const unsigned long SERVO_GLIDE_MS  = 5;     // 【Rev.0.12】【sketch6 Rev.4】1°あたり 4.4ms（loop の刻みに合わせて 5ms）
const unsigned long SERVO_SETTLE_MS = 60;    // 【Rev.0.12】【仮】首が着いてから測るまでの待ち
const unsigned long SETTLE_MS       = 80;    // 【仮】止まってから次の動きまで
const unsigned long TURN_TIMEOUT_MS  = 4000; // 【仮】
const unsigned long DRIVE_TIMEOUT_MS = 8000; // 【仮】
const unsigned long LOOP_WATCHDOG_MS = 50;   // 【資料】1ループが50msを超えたら止めてやり直す
const unsigned long PRINT_MS        = 100;   // 【Rev.0.8 200→100】ログを細かく
const float TURN_TOL_DEG  = 2.0;   // 【仮】旋回をやめる角度の誤差
const float TURN_SLOW_DEG = 25.0;  // 【仮】これより目標に近いと旋回を遅くする

// --- サーボ（配布 sketch6 のコメント: 正面90度、一番右180度）---
// 【2026.12.16 Rev.0.6】範囲を前後別にした（Rev.0.4 は前後とも 30〜150）。どちらも車体で振って当たらないことを確認済み。
// 前は正面±80°（20〜180、180 はサーボの端）、後ろは正面±60°。後ろの±60°より外は試していない
const int SERVO_MIN_F = 20;     // 【2026.12.16 実測】前 100−80
const int SERVO_MAX_F = 180;    // 【2026.12.16 実測】前 100+80（サーボの端）
const int SERVO_MIN_B = 22;     // 【2026.12.16 実測】後ろ 82−60
const int SERVO_MAX_B = 142;    // 【2026.12.16 実測】後ろ 82+60
const int SERVO_CENTER_F = 100; // 【2026.12.16 Rev.0.6 実測 90→100】前の首が正面を向く角度（test_servo で測定）
const int SERVO_CENTER_B = 82;  // 【2026.12.16 Rev.0.6 実測 90→82】後ろの首が正面を向く角度（test_servo_rear で測定）
const int SERVO_DIR_F = +1;     // 【2026.12.16 実測】正面+20 で上から見て時計回り → +1
const int SERVO_DIR_B = +1;     // 【2026.12.16 実測】正面+20 で上から見て時計回り → +1

// --- フォトセンサ ---
const int PHOTO_BLACK = HIGH;   // 【sketch2のコメント】缶エリア(黒)に近づくと HIGH

// --- 試験モードの値 ---
// 【Rev.0.2】スタート位置。【要確認】実施要項 p.4 ではスタート地点は競技開始前に指定される。
//   指定されたらここを書き換える（缶の座標・経由点も同じ座標系）
const float START_X = 90, START_Y = 45, START_H = 90;

const float CAL_DIST_CM = 100.0;  // 【資料】1mまっすぐ走らせる
const int   CAL_PWM     = 200;

//------------------------------------------------------------------
//  地図（班共有資料「缶の番号と座標」。缶はテープから約9cmと仮定）
//  配列の添字 0〜11 が缶の番号 1〜12
//------------------------------------------------------------------
const float CAN_X[12] = {172, 170, 130,  90,  50,  10,   8,  10,  50,  90, 130, 170};
const float CAN_Y[12] = { 45,  81,  81,  81,  81,  81,  45,   9,   9,   9,   9,   9};
const float WP_X[12]  = {145, 150.9, 149.1, 109.1, 69.1, 29.1, 27.1, 29.1, 30.9, 70.9, 110.9, 150.9};
const float WP_Y[12]  = { 45,  61.9,  61.9,  61.9, 61.9, 61.9, 64.1, 28.1, 28.1, 28.1,  28.1,  28.1};

//==================================================================
//  変数
//==================================================================
Servo servoF, servoB;
int servoCur[2] = {SERVO_CENTER_F, SERVO_CENTER_B};   // 【Rev.0.12】今の角度（0 前、1 後ろ）
int servoTgt[2] = {SERVO_CENTER_F, SERVO_CENTER_B};   // 【Rev.0.12】目標の角度
unsigned long lastGlideMs = 0;                        // 【Rev.0.12】

// 推定した位置と向き（車輪の指令から積算する）
float px = 90, py = 45, ph = 90;
float odoDist = 0;      // 進んだ距離の合計 cm
float odoTurn = 0;      // 回った角度の合計 deg（時計回りが正）
unsigned long lastOdoMs = 0;

// モータ
int cmdL = 0, cmdR = 0;   // 目標 PWM（符号付き、+ が車体の前向き）
int curL = 0, curR = 0;   // いま出している PWM
unsigned long brakeUntilL = 0, brakeUntilR = 0;
unsigned long lastMotorMs = 0;

// フォトセンサ（連続して黒だった回数）
bool pf1 = false, pf2 = false, pb1 = false, pb2 = false;
uint8_t pfCount = 0, pbCount = 0;
unsigned long lastPhotoMs = 0;

// 超音波
unsigned long lastPingMs = 0;

// 動きの実行（旋回・直進）
enum { MV_IDLE, MV_TURN, MV_DRIVE, MV_SETTLE };
uint8_t mv = MV_IDLE;
float mvTargetH = 0, mvDist = 0, mvStartOdo = 0;
int mvDir = 1, mvPwm = 0;
unsigned long mvStartMs = 0, mvSettleUntil = 0;

// 首振り
enum { SC_IDLE, SC_MOVE_WAIT, SC_RETURN_WAIT, SC_DONE };
uint8_t sc = SC_IDLE;
int scSide = 1, scFrom = 0, scStep = 10, scN = 0, scIdx = 0;
float scD[9];
unsigned long scUntil = 0;
unsigned long scDirStart = 0;   // 【Rev.0.9】いまの向きを測り始めた時刻
int scRetry = 0;                // 【Rev.0.9】首振り1回のうちの測り直しの回数（ログ用）

// 作戦の状態
enum {
  M_WAIT_START, M_GOTO_TURN, M_GOTO_DRIVE, M_FACE,
  M_REAR_SCAN, M_FRONT_SCAN, M_FRONT_WIDE, M_ALIGN, M_APPROACH,
  M_COMPLETE, M_BACKOFF, M_ESCAPE, M_RECOVER, M_END
};
const char* const STATE_NAME[] = {
  "WAIT", "GOTO_TURN", "GOTO_DRIVE", "FACE",
  "REAR_SCAN", "FRONT_SCAN", "FRONT_WIDE", "ALIGN", "APPROACH",
  "COMPLETE", "BACKOFF", "ESCAPE", "RECOVER", "END"
};
uint8_t ms = M_WAIT_START;
bool msEntry = true;
unsigned long msEnter = 0;

int target = 0;        // 次に前で取る缶（0〜11）
int grabbing = -1;     // いま取りに行っている缶
int lastCan = -1;      // 直前に取った缶（続けて取ると0点）
bool viaPrev = false;  // 【Rev.0.13】true: 次の経由点の前に、直前に取った缶（lastCan）の経由点へ寄る
int leadSide = +1;     // +1: 前が先頭、-1: 後ろが先頭（班共有資料の dir）
int moveDir = +1;      // 経由点へ移るときの向き
int escapeDir = -1;
float vEffL = 0, vEffR = 0;       // 【Rev.0.8】動き出しの遅れを入れた車輪の速さ（推定）cm/s
bool turnArmF = true, turnArmB = true;  // 【Rev.0.8】回り始めに白だった側だけ、回っている間の黒を境界とみなす
bool serialStarted = false;      // 【Rev.0.8】START_BY_SERIAL のとき 's' を受け取ったか
uint8_t retries = 0;
uint8_t escapes = 0;   // 【Rev.0.2】いまの缶を狙っている間に境界を踏んだ回数
bool apByCircle = false; // 【Rev.0.2】完了を円で判定したか（位置の直し方に使う）
bool apFar = false;      // 【Rev.0.2】遠い缶なので途中で測り直す
bool apRescanned = false; // 【Rev.0.5】この缶ではもう測り直した（測り直しのくり返しを防ぐ）
bool rearSkip = false; // この経由点では後ろで取るのをやめる（失敗したとき）
float bestTheta = 0, bestD = 0;

// 接近
unsigned long apLastPing = 0, apCloseSince = 0;
unsigned long apNoRespSince = 0;   // 【Rev.0.9】接近中に応答なしが始まった時刻（0 は応答あり）
float apLastD = 0;
uint8_t apMiss = 0;
uint8_t apGuard = 0;   // 【Rev.0.10】GUARD_CM 以内が続いた回数
bool apClose = false;

// 得点（シリアル表示用）
uint16_t visitedMask = 0;
int nDone = 0, score = 0;

unsigned long lastLoopMs = 0, lastPrintMs = 0;

//==================================================================
//  計算の道具
//==================================================================
float wrap180(float a) {
  while (a > 180) a -= 360;
  while (a <= -180) a += 360;
  return a;
}
float wrap360(float a) {
  while (a >= 360) a -= 360;
  while (a < 0) a += 360;
  return a;
}
// いまの位置から点 (x,y) への向き（上0°、時計回り）
float bearingTo(float x, float y) {
  return wrap360(atan2(x - px, -(y - py)) * RAD_TO_DEG);
}
float distTo(float x, float y) {
  return sqrt((x - px) * (x - px) + (y - py) * (y - py));
}
bool timeUp(unsigned long now, unsigned long t) {   // 符号なしの引き算で判定
  return (long)(now - t) >= 0;
}

//==================================================================
//  モータ（配布 sketch5 の IN1/IN2 の組み合わせ）
//   前進: IN1=H, IN2=L / 後退: IN1=L, IN2=H / ブレーキ: IN1=H, IN2=H
//==================================================================
void writeOneMotor(uint8_t pwmPin, uint8_t in1, uint8_t in2, bool invert, int val, int trim) {
  if (val == 0) {                        // ブレーキ（素早く止まる）
    digitalWrite(in1, HIGH);
    digitalWrite(in2, HIGH);
    analogWrite(pwmPin, 0);
    return;
  }
  bool fwd = (val > 0) != invert;
  digitalWrite(in1, fwd ? HIGH : LOW);
  digitalWrite(in2, fwd ? LOW : HIGH);
  analogWrite(pwmPin, constrain((long)abs(val) * trim / 100, 0, 255));
}
void writeMotors() {
  writeOneMotor(M2_PWM, M2_IN1, M2_IN2, INVERT_L, curL, curL >= 0 ? TRIM_L_FWD : TRIM_L_BACK);
  writeOneMotor(M1_PWM, M1_IN1, M1_IN2, INVERT_R, curR, curR >= 0 ? TRIM_R_FWD : TRIM_R_BACK);
}

// PWM の絶対値 → 速さ cm/s（表を直線でつなぐ）
float speedOf(int pwm) {
  int a = abs(pwm);
  if (a <= SPEED_PWM[0]) return 0;
  for (int i = 1; i < N_SPEED; i++) {
    if (a <= SPEED_PWM[i]) {
      float r = (float)(a - SPEED_PWM[i - 1]) / (SPEED_PWM[i] - SPEED_PWM[i - 1]);
      return SPEED_CMS[i - 1] + r * (SPEED_CMS[i] - SPEED_CMS[i - 1]);
    }
  }
  return SPEED_CMS[N_SPEED - 1] * a / SPEED_PWM[N_SPEED - 1];
}

// 【Rev.0.8】速さを目標へ近づける。速くなるときだけ遅れ（一次遅れ）を入れ、止める・遅くするときはすぐ合わせる
float lagSpeed(float eff, float tgt, float dt) {
  if (tgt == 0) return 0;
  if (eff != 0 && ((eff > 0) != (tgt > 0))) eff = 0;   // 向きが変わるときは 0 から
  if (fabs(tgt) <= fabs(eff)) return tgt;
  float k = dt / MOTOR_LAG_S;
  if (k > 1) k = 1;
  return eff + (tgt - eff) * k;
}

// 前回からの時間ぶん、いまの PWM で位置と向きを積算する
void integrateOdometry(unsigned long now) {
  float dt = (now - lastOdoMs) / 1000.0;
  lastOdoMs = now;
  if (dt <= 0) return;
  // 【Rev.0.8】出している PWM の速さに、動き出しの遅れ（MOTOR_LAG_S）をかけてから積算する
  vEffL = lagSpeed(vEffL, (curL >= 0 ? 1 : -1) * speedOf(curL), dt);
  vEffR = lagSpeed(vEffR, (curR >= 0 ? 1 : -1) * speedOf(curR), dt);
  float vL = vEffL, vR = vEffR;
  float v = (vL + vR) / 2;
  float w = (vL - vR) / TRACK_CM * RAD_TO_DEG;   // 左が速いと時計回り
  float hm = (ph + w * dt / 2) * DEG_TO_RAD;
  px += v * dt * sin(hm);
  py -= v * dt * cos(hm);
  ph = wrap360(ph + w * dt);
  odoDist += fabs(v) * dt;
  odoTurn += w * dt;
}

// 1つのモータの PWM を目標へ近づける
int stepToward(int cur, int tgt, unsigned long &brakeUntil, unsigned long now) {
  if (tgt == 0) {                                   // 止めるときはすぐブレーキ
    if (cur != 0) brakeUntil = now + REVERSE_BRAKE_MS;
    return 0;
  }
  if (cur != 0 && ((cur > 0) != (tgt > 0))) {       // 向きが変わる: 0 にしてブレーキ50ms
    brakeUntil = now + REVERSE_BRAKE_MS;
    return 0;
  }
  if (!timeUp(now, brakeUntil)) return 0;           // ブレーキ中
  int a = abs(cur), t = abs(tgt), s = (tgt > 0) ? 1 : -1;
  if (a < PWM_MIN) a = min(t, PWM_MIN);             // 動き出しは PWM_MIN から
  else if (t > a) a = min(t, a + PWM_RAMP);
  else a = max(t, a - PWM_RAMP);
  return s * a;
}

void setMotors(int l, int r) {
  cmdL = constrain(l, -PWM_MAX, PWM_MAX);
  cmdR = constrain(r, -PWM_MAX, PWM_MAX);
}

// すぐにブレーキをかけて止める（10ms の周期を待たない）
void stopMotors(unsigned long now) {
  integrateOdometry(now);
  if (curL != 0) brakeUntilL = now + REVERSE_BRAKE_MS;
  if (curR != 0) brakeUntilR = now + REVERSE_BRAKE_MS;
  cmdL = cmdR = curL = curR = 0;
  writeMotors();
}

void updateMotors(unsigned long now) {
  if (now - lastMotorMs < MOTOR_TICK_MS) return;
  lastMotorMs = now;
  integrateOdometry(now);
  curL = stepToward(curL, cmdL, brakeUntilL, now);
  curR = stepToward(curR, cmdR, brakeUntilR, now);
  writeMotors();
}

//==================================================================
//  センサ
//==================================================================
// フォトセンサ4個を PHOTO_MS ごとに読み、前と後ろの組で連続して黒だった回数を数える
void readPhotos(unsigned long now) {
  if (now - lastPhotoMs < PHOTO_MS) return;
  lastPhotoMs = now;
  pf1 = digitalRead(PF1_pin) == PHOTO_BLACK;
  pf2 = digitalRead(PF2_pin) == PHOTO_BLACK;
  pb1 = digitalRead(PB1_pin) == PHOTO_BLACK;
  pb2 = digitalRead(PB2_pin) == PHOTO_BLACK;
  pfCount = (pf1 || pf2) ? (pfCount < 250 ? pfCount + 1 : 250) : 0;
  pbCount = (pb1 || pb2) ? (pbCount < 250 ? pbCount + 1 : 250) : 0;
}
uint8_t blackCount(int side) { return side > 0 ? pfCount : pbCount; }

// 距離を1回測る（cm）。反射なし・100cm超は 0（配布 sketch1 の Trig の出し方と換算）
// 【Rev.0.5】前の測定の Echo がまだ High なら -1（センサが測定中で、いま Trig を出しても受け付けない）
// 【Rev.0.9】Trig を出しても Echo が上がらなければ -2（応答なし。首を動かした直後に起きる）
float ping(int side) {
  uint8_t trig = side > 0 ? Trig_F : Trig_B;
  uint8_t echo = side > 0 ? Echo_F : Echo_B;
  if (digitalRead(echo) == HIGH) {   // 【Rev.0.5】sketch1 も Echo が Low に戻ってから次を測る
    lastPingMs = millis();
    return -1;
  }
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long t = pulseIn(echo, HIGH, SONAR_TIMEOUT_US);
  lastPingMs = millis();
  // 【Rev.0.9】打ち切られたとき、Echo が High なら反射なし（約47ms High が続く）、Low なら一度も上がっていない
  if (t == 0) return (digitalRead(echo) == HIGH) ? 0 : -2;
  float d = t / 58.5;
  if (d < SONAR_MIN_CM) return -2;   // 【Rev.0.10】短すぎるパルスは雑音。応答なしと同じに扱って測り直す
  return (d > MAX_SONAR_CM) ? 0 : d;
}

// サーボの角度。theta は正面からの角度（上から見て時計回りが正）
void servoWrite(int side, int theta) {
  int a = (side > 0) ? SERVO_CENTER_F + SERVO_DIR_F * theta
                     : SERVO_CENTER_B + SERVO_DIR_B * theta;
  a = (side > 0) ? constrain(a, SERVO_MIN_F, SERVO_MAX_F)    // 【2026.12.16 Rev.0.6】前後別の範囲
                 : constrain(a, SERVO_MIN_B, SERVO_MAX_B);   // （Rev.0.4 は前後とも 30〜150）
  servoTgt[side > 0 ? 0 : 1] = a;   // 【Rev.0.12】すぐには書かない。updateServo が 1°ずつ近づける
}
// 【Rev.0.12】首を 1°ずつ目標へ近づける（配布 sketch6 Rev.4 の回し方）。前の首を先に動かし、着くまで後ろは待つ
void updateServo(unsigned long now) {
  if (now - lastGlideMs < SERVO_GLIDE_MS) return;
  int steps = (now - lastGlideMs) / SERVO_GLIDE_MS;
  lastGlideMs = now;
  int k = (servoCur[0] != servoTgt[0]) ? 0 : 1;
  if (servoCur[k] == servoTgt[k]) return;
  int diff = servoTgt[k] - servoCur[k];
  if (abs(diff) > steps) diff = (diff > 0) ? steps : -steps;
  servoCur[k] += diff;
  if (k == 0) servoF.write(servoCur[0]); else servoB.write(servoCur[1]);
}
bool servoArrived(int side) { int k = side > 0 ? 0 : 1; return servoCur[k] == servoTgt[k]; }   // 【Rev.0.12】

// 先頭側のフォトセンサの推定位置が、どれかの缶の円の近くにあるか
bool photoNearCircle(int side) {
  float sx = px + side * PHOTO_OFFSET_CM * sin(ph * DEG_TO_RAD);
  float sy = py - side * PHOTO_OFFSET_CM * cos(ph * DEG_TO_RAD);
  for (int i = 0; i < 12; i++) {
    float dx = sx - CAN_X[i], dy = sy - CAN_Y[i];
    if (dx * dx + dy * dy < CIRCLE_IGNORE_CM * CIRCLE_IGNORE_CM) return true;
  }
  return false;
}

//==================================================================
//  動きの実行（旋回と直進）。距離と角度は推定値で見る
//==================================================================
void motionTurnTo(float h, unsigned long now) {
  mvTargetH = wrap360(h);
  turnArmF = (pfCount == 0);   // 【Rev.0.8】回り始めにすでに黒の側は、いったん白になるまで見ない
  turnArmB = (pbCount == 0);
  mv = MV_TURN;
  mvStartMs = now;
}
void motionDrive(float cm, int dir, int pwm, unsigned long now) {
  mvDist = cm;
  mvStartOdo = odoDist;
  mvDir = dir;
  mvPwm = pwm;
  mv = MV_DRIVE;
  mvStartMs = now;
}
bool motionDone() { return mv == MV_IDLE; }
void motionAbort(unsigned long now) {
  stopMotors(now);
  mv = MV_IDLE;
}
void motionFinish(unsigned long now) {
  stopMotors(now);
  mv = MV_SETTLE;
  mvSettleUntil = now + SETTLE_MS;
}

void updateMotion(unsigned long now) {
  switch (mv) {
    case MV_TURN: {
      float e = wrap180(mvTargetH - ph);
      if (fabs(e) <= TURN_TOL_DEG || now - mvStartMs > TURN_TIMEOUT_MS) { motionFinish(now); break; }
      int p = fabs(e) > TURN_SLOW_DEG ? PWM_TURN : PWM_TURN_SLOW;
      if (e > 0) setMotors(p, -p);   // 時計回り
      else       setMotors(-p, p);
      break;
    }
    case MV_DRIVE: {
      float rem = mvDist - (odoDist - mvStartOdo);
      if (rem <= 0.3 || now - mvStartMs > DRIVE_TIMEOUT_MS) { motionFinish(now); break; }
      int p = (rem < 6) ? min(mvPwm, PWM_SLOW) : mvPwm;
      setMotors(mvDir * p, mvDir * p);
      break;
    }
    case MV_SETTLE:
      if (timeUp(now, mvSettleUntil)) mv = MV_IDLE;
      break;
  }
}

//==================================================================
//  首振り（サーボを振りながら距離を測る）。サーボは1個ずつ動かす
//==================================================================
void scanStart(int side, int halfDeg, int step, unsigned long now) {
  scSide = side;
  scFrom = -halfDeg;
  scStep = step;
  scN = 2 * halfDeg / step + 1;
  if (scN > 9) scN = 9;
  scIdx = 0;
  servoWrite(side, scFrom);
  scUntil = now + SERVO_SETTLE_MS;                   // 【Rev.0.12】着いてからの待ちは SC_MOVE_WAIT で数え直す
  scDirStart = scUntil;                              // 【Rev.0.9】
  scRetry = 0;
  sc = SC_MOVE_WAIT;
}
int scanAngle(int i) { return scFrom + i * scStep; }
// 【Rev.0.2】i 番目の向きと距離がほぼ同じ（SCAN_SAME_CM 以内）向きが続く範囲の真ん中の角度。
//   距離センサは幅をもって拾うので、同じ距離が並んだら端ではなく真ん中を缶の方向にする
float scanCenter(int i) {
  int lo = i, hi = i;
  while (lo > 0 && scD[lo - 1] > 0 && fabs(scD[lo - 1] - scD[i]) <= SCAN_SAME_CM) lo--;
  while (hi < scN - 1 && scD[hi + 1] > 0 && fabs(scD[hi + 1] - scD[i]) <= SCAN_SAME_CM) hi++;
  return (scanAngle(lo) + scanAngle(hi)) / 2.0;
}

// 【Rev.0.8】ログ: 首振りの結果（角度:距離、0 は反射なし、-2 は応答なしのまま、-1 は測定中のまま）
// 【Rev.0.9】retry は測り直した回数
void logScan() {
  Serial.print(F("# scan ")); Serial.print(scSide > 0 ? 'F' : 'B');
  for (int i = 0; i < scN; i++) {
    Serial.print(' '); Serial.print(scanAngle(i)); Serial.print(':'); Serial.print(scD[i], 0);
  }
  Serial.print(F(" retry=")); Serial.print(scRetry);   // 【Rev.0.9】
  Serial.println();
}

void updateScanner(unsigned long now) {
  switch (sc) {
    case SC_MOVE_WAIT:
      // 【Rev.0.12】首が着くまでは待ち、着いてから SERVO_SETTLE_MS 待って測る
      if (!servoArrived(scSide)) { scUntil = now + SERVO_SETTLE_MS; scDirStart = scUntil; break; }
      if (!timeUp(now, scUntil) || now - lastPingMs < SONAR_GAP_MS) break;
      {
        float d = ping(scSide);
        // 【Rev.0.9】応答なし(-2)・測定中(-1)なら、同じ向きのまま SCAN_NORESP_MS まで測り直す
        if (d < 0 && now - scDirStart < SCAN_NORESP_MS) {
          scRetry++;
          scUntil = now + SONAR_RETRY_MS;
          break;
        }
        scD[scIdx] = d;
      }
      scIdx++;
      if (scIdx < scN) {
        servoWrite(scSide, scanAngle(scIdx));
        scUntil = now + SERVO_SETTLE_MS;             // 【Rev.0.12】着いてから数え直す
        scDirStart = scUntil;                        // 【Rev.0.9】
      } else {
        servoWrite(scSide, 0);                       // 正面に戻す
        scUntil = now;                               // 【Rev.0.12】着くまで SC_RETURN_WAIT で待つ
        sc = SC_RETURN_WAIT;
      }
      break;
    case SC_RETURN_WAIT:
      if (timeUp(now, scUntil) && servoArrived(scSide)) { sc = SC_DONE; logScan(); }   // 【Rev.0.8】【Rev.0.12】着くまで待つ
      break;
  }
}

// 測った角度と距離から、缶の中心の位置（地図上）を出す
void canPosFromScan(int side, float thetaDeg, float d, float &cx, float &cy) {
  float sx = px + side * SONAR_OFFSET_CM * sin(ph * DEG_TO_RAD);
  float sy = py - side * SONAR_OFFSET_CM * cos(ph * DEG_TO_RAD);
  float b = (ph + (side > 0 ? 0 : 180) + thetaDeg) * DEG_TO_RAD;
  float r = d + CAN_R_CM;
  cx = sx + r * sin(b);
  cy = sy - r * cos(b);
}
// 地図でいちばん近い缶。MATCH_CM より遠ければ -1
int matchCan(float cx, float cy) {
  int best = -1;
  float bestD2 = MATCH_CM * MATCH_CM;
  for (int i = 0; i < 12; i++) {
    float dx = cx - CAN_X[i], dy = cy - CAN_Y[i];
    float d2 = dx * dx + dy * dy;
    if (d2 < bestD2) { bestD2 = d2; best = i; }
  }
  return best;
}
// 缶へ向くために回る角度。班共有資料の式 φ = atan2(d·sinθ, a + d·cosθ)。
// d は缶の表面までの距離なので、缶の半径を足して中心までにした
float alignAngle(float thetaDeg, float d) {
  float r = d + CAN_R_CM, t = thetaDeg * DEG_TO_RAD;
  return atan2(r * sin(t), SONAR_OFFSET_CM + r * cos(t)) * RAD_TO_DEG;
}

//==================================================================
//  作戦の状態遷移
//==================================================================
void setState(uint8_t s, unsigned long now) {
  ms = s;
  msEntry = true;
  msEnter = now;
  Serial.print(F("# "));
  Serial.print(now);
  Serial.print(F(" -> "));
  Serial.print(STATE_NAME[s]);
  Serial.print(F(" target="));
  Serial.print(target + 1);
  Serial.print(F(" pose="));
  Serial.print(px, 1); Serial.print(','); Serial.print(py, 1); Serial.print(','); Serial.println(ph, 0);
}

void skipTarget(unsigned long now) {
  Serial.print(F("# skip can ")); Serial.println(target + 1);
  target = (target + 1) % 12;
  retries = 0;
  escapes = 0;           // 【Rev.0.2】
  apRescanned = false;   // 【Rev.0.5】
  rearSkip = false;
  setState(M_GOTO_TURN, now);
}

// 取りに行けなかったときの扱い
void approachFailed(unsigned long now) {
  motionAbort(now);
  if (leadSide < 0) {               // 後ろで取るのは諦めて、前の缶へ
    rearSkip = true;
    leadSide = +1;
    setState(M_GOTO_TURN, now);
    return;
  }
  retries++;
  if (retries > MAX_RETRIES) skipTarget(now);
  else setState(M_FRONT_SCAN, now);
}

void enterComplete(unsigned long now, const __FlashStringHelper* why) {
  Serial.print(F("# complete can ")); Serial.print(grabbing + 1);
  Serial.print(F(" d=")); Serial.print(apLastD, 1);
  Serial.print(F(" by ")); Serial.println(why);
  setState(M_COMPLETE, now);
}

// 【Rev.0.8】ログ: 境界を踏んだときのセンサと位置
void logBoundary(const __FlashStringHelper* what, int side) {
  Serial.print(F("# ")); Serial.print(what);
  Serial.print(F(" side=")); Serial.print(side > 0 ? 'F' : 'B');
  Serial.print(F(" state=")); Serial.print(STATE_NAME[ms]);
  Serial.print(F(" P:")); Serial.print(pf1); Serial.print(pf2); Serial.print(pb1); Serial.print(pb2);
  Serial.print(F(" pose=")); Serial.print(px, 1); Serial.print(','); Serial.print(py, 1); Serial.print(','); Serial.println(ph, 0);
}

// 【Rev.0.8】境界を踏んだ側のフォトセンサの推定位置が辺の近く（BOUNDARY_FIX_CM 以内）なら、その辺に合わせて位置を直す。
//   いちばん近い辺に垂直な向きだけ直す（辺に沿った向きの位置は分からないので触らない）
void fixPoseAtBoundary(int side) {
  float sx = px + side * PHOTO_OFFSET_CM * sin(ph * DEG_TO_RAD);
  float sy = py - side * PHOTO_OFFSET_CM * cos(ph * DEG_TO_RAD);
  float d[4] = { sx, 180 - sx, sy, 90 - sy };   // 左・右・上・下の辺まで
  int k = 0;
  for (int i = 1; i < 4; i++) if (d[i] < d[k]) k = i;
  if (d[k] > BOUNDARY_FIX_CM) return;
  // 【Rev.0.11】踏んだ所が缶の円の近くなら、縁ではなく円かもしれないので直さない
  if (photoNearCircle(side)) { Serial.println(F("# fix skip: near circle")); return; }
  // 【Rev.0.11】踏んだ側がその縁へ向かって進んでいなければ直さない（縁の向きの成分: 左 -x、右 +x、上 -y、下 +y）
  float ux = side * sin(ph * DEG_TO_RAD), uy = -side * cos(ph * DEG_TO_RAD);
  float toward = (k == 0) ? -ux : (k == 1) ? ux : (k == 2) ? -uy : uy;
  if (toward < FIX_DIR_MIN) { Serial.print(F("# fix skip: dir ")); Serial.println(toward, 2); return; }
  // 【Rev.0.11】直したあとの中心が台の外なら直さない
  float nx = px, ny = py;
  if (k == 0) nx -= sx;
  else if (k == 1) nx += 180 - sx;
  else if (k == 2) ny -= sy;
  else ny += 90 - sy;
  if (nx < 0 || nx > 180 || ny < 0 || ny > 90) { Serial.println(F("# fix skip: outside")); return; }
  px = nx; py = ny;
  Serial.print(F("# fix pose edge=")); Serial.print(k);
  Serial.print(F(" by ")); Serial.print(d[k], 1);
  Serial.print(F(" -> ")); Serial.print(px, 1); Serial.print(','); Serial.println(py, 1);
}

// 境界の判定（最優先）。true を返したら境界を踏んだので戻る動きに入った
bool checkBoundary(unsigned long now) {
  // 【Rev.0.8】戻っている途中で、進む側が黒を踏んだら、そこで戻るのをやめる（角で反対の辺を越えないように）
  if (ms == M_ESCAPE) {
    if (mv == MV_DRIVE && blackCount(mvDir) >= BOUNDARY_CONFIRM) {
      logBoundary(F("escape blocked"), mvDir);
      motionFinish(now);
    }
    return false;
  }
  // 【Rev.0.8】その場で回っている間も見る。回り始めに白だった側が黒を踏んだら、止めて反対へ下がる
  if (mv == MV_TURN && (ms == M_GOTO_TURN || ms == M_FACE || ms == M_ALIGN)) {
    if (pfCount == 0) turnArmF = true;
    if (pbCount == 0) turnArmB = true;
    bool hitF = turnArmF && pfCount >= BOUNDARY_CONFIRM;
    bool hitB = turnArmB && pbCount >= BOUNDARY_CONFIRM;
    if (!hitF && !hitB) return false;
    int s = hitF ? +1 : -1;
    logBoundary(F("BOUNDARY in turn"), s);
    motionAbort(now);
    fixPoseAtBoundary(s);
    escapeDir = -s;
    setState(M_ESCAPE, now);
    return true;
  }
  int side = 0;
  if ((ms == M_GOTO_DRIVE || ms == M_BACKOFF || ms == M_ESCAPE) && mv == MV_DRIVE) side = mvDir;
  else if (ms == M_APPROACH) side = leadSide;
  if (side == 0 || ms == M_ESCAPE) return false;   // 戻っている最中は見ない
  if (blackCount(side) < BOUNDARY_CONFIRM) return false;
  // 黒が円かもしれないとき（缶の近く）は境界にしない
  if (ms == M_APPROACH && (apClose || (apLastD > 0 && apLastD <= SLOW_ZONE_CM))) return false;
  // 【Rev.0.2】推定位置で円とみなすのは接近中だけにした。推定がずれていると、移動中に本物の境界を見逃して場外へ出るため
  if (ms == M_APPROACH && photoNearCircle(side)) return false;
  // 【Rev.0.2】推定位置がずれていると円を境界と思い込むので、先頭側の距離センサでも確かめる。
  //   すぐ前に物（缶）があれば円とみなし、戻らずにその缶を測り直して取りに行く
  //   （後ろ向きに進んでいるときは、前へ戻っても害がないのでこの確認はしない）
  if (side > 0 && blackCount(side) == BOUNDARY_CONFIRM) {
    float d = ping(side);
    if (d > 0 && d <= BOUNDARY_SONAR_CM) {
      Serial.println(F("# black but can ahead -> circle"));
      motionAbort(now);
      setState(M_FRONT_SCAN, now);
      return true;
    }
  }
  logBoundary(F("BOUNDARY"), side);   // 【Rev.0.8】センサと位置も出す
  motionAbort(now);
  fixPoseAtBoundary(side);             // 【Rev.0.8】
  escapeDir = -side;
  setState(M_ESCAPE, now);
  return true;
}

void updateMission(unsigned long now) {
  bool entry = msEntry;
  msEntry = false;

  if (checkBoundary(now)) return;

  switch (ms) {
    case M_WAIT_START:
      // 【Rev.0.8】START_BY_SERIAL のときは 's' を受け取ってから START_DELAY_MS 待つ
      if (START_BY_SERIAL && !serialStarted) {
        if (Serial.available() && Serial.read() == 's') {
          serialStarted = true;
          msEnter = now;
          Serial.print(F("# start by serial at ")); Serial.println(now);
        }
        break;
      }
      if (now - msEnter >= START_DELAY_MS) {
        px = START_X; py = START_Y; ph = START_H;   // スタート位置（班共有資料）【Rev.0.2】定数にした
        target = 0;                  // 1番の缶はまっすぐ前
        setState(M_FACE, now);
      }
      break;

    case M_GOTO_TURN: {              // 経由点のほうへ向く（前進と後退で回る角度が小さいほう）
      if (entry) {
        int w = (viaPrev && lastCan >= 0) ? lastCan : target;   // 【Rev.0.13】
        float b = bearingTo(WP_X[w], WP_Y[w]);
        if (distTo(WP_X[w], WP_Y[w]) < 3) {
          if (w != target) { viaPrev = false; setState(M_GOTO_TURN, now); }   // 【Rev.0.13】次の経由点へ
          else setState(M_FACE, now);
          break;
        }
        float e = wrap180(b - ph);
        if (GOTO_FORWARD_ONLY || fabs(e) <= 90) { moveDir = +1; motionTurnTo(b, now); }   // 【Rev.0.13】
        else               { moveDir = -1; motionTurnTo(b + 180, now); }
      } else if (motionDone()) {
        setState(M_GOTO_DRIVE, now);
      }
      break;
    }

    case M_GOTO_DRIVE:
      if (entry) {
        int w = (viaPrev && lastCan >= 0) ? lastCan : target;   // 【Rev.0.13】
        motionDrive(distTo(WP_X[w], WP_Y[w]), moveDir,
                    moveDir > 0 ? PWM_CRUISE : PWM_BACK, now);
      } else if (motionDone()) {
        if (viaPrev) { viaPrev = false; setState(M_GOTO_TURN, now); }   // 【Rev.0.13】取った缶の経由点に着いた → 次の経由点へ
        else setState(M_FACE, now);
      }
      break;

    case M_FACE:                     // 次の缶のほうを向く
      if (entry) {
        viaPrev = false;             // 【Rev.0.13】境界から直接ここへ来たときも、寄り道は取り消す
        motionTurnTo(bearingTo(CAN_X[target], CAN_Y[target]), now);
      } else if (motionDone()) {
        if (ENABLE_REAR_GRAB && lastCan >= 0 && !rearSkip) setState(M_REAR_SCAN, now);
        else setState(M_FRONT_SCAN, now);
      }
      break;

    case M_REAR_SCAN:                // 真後ろ±20°に近い缶があるか
      if (entry) { scanStart(-1, REAR_SCAN_DEG, SCAN_STEP_DEG, now); break; }
      if (sc != SC_DONE) break;
      sc = SC_IDLE;
      {
        int found = -1;
        for (int i = 0; i < scN; i++) {
          float d = scD[i];
          if (d <= 0 || d > REAR_GRAB_CM) continue;
          float cx, cy;
          canPosFromScan(-1, scanAngle(i), d, cx, cy);
          int idx = matchCan(cx, cy);
          if (idx < 0 || idx == lastCan) continue;   // 直前に取った缶は除く
          if (found < 0 || d < bestD) { found = idx; bestD = d; bestTheta = scanCenter(i); }  // 【Rev.0.2】
        }
        if (found >= 0) {
          grabbing = found;
          leadSide = -1;
          setState(M_ALIGN, now);
        } else {
          setState(M_FRONT_SCAN, now);
        }
      }
      break;

    case M_FRONT_SCAN:               // 寄る前に前の缶の方向を測り直す
    case M_FRONT_WIDE: {             // 見つからないときは広く振る（保険）
      bool wide = (ms == M_FRONT_WIDE);
      if (entry) {
        scanStart(+1, wide ? WIDE_SCAN_DEG : FRONT_SCAN_DEG, wide ? WIDE_STEP_DEG : SCAN_STEP_DEG, now);
        break;
      }
      if (sc != SC_DONE) break;
      sc = SC_IDLE;
      int foundMatch = -1, foundAny = -1;
      float dMatch = 999, dAny = 999;
      int iMatch = 0, iAny = 0;
      for (int i = 0; i < scN; i++) {
        float d = scD[i];
        if (d <= 0 || d > FRONT_MAX_CM) continue;
        float cx, cy;
        canPosFromScan(+1, scanAngle(i), d, cx, cy);
        int idx = matchCan(cx, cy);
        if (idx == lastCan && idx >= 0) continue;
        // 【Rev.0.13】直前に取った缶の近く（LAST_CAN_EXCLUDE_CM 以内）も使わない（推定位置が少しずれていても同じ缶に戻らない）
        if (lastCan >= 0 && (cx - CAN_X[lastCan]) * (cx - CAN_X[lastCan]) + (cy - CAN_Y[lastCan]) * (cy - CAN_Y[lastCan])
                            < LAST_CAN_EXCLUDE_CM * LAST_CAN_EXCLUDE_CM) continue;
        if (idx == target && d < dMatch) { foundMatch = idx; dMatch = d; iMatch = i; }
        // 狭い首振りでは地図と合わなくても一番近いものを使う（位置の推定がずれていても取れるように）
        // 広い首振りでは場外の物を拾わないよう、地図と合う缶だけにする
        // 【Rev.0.2】広い首振りでも、すぐ近く（WIDE_NEAR_CM 以内）の物は缶とみなす（推定位置がずれていても取れるように）
        if ((idx >= 0 || !wide || d <= WIDE_NEAR_CM) && d < dAny) { foundAny = (idx >= 0 ? idx : target); dAny = d; iAny = i; }
      }
      if (foundMatch >= 0) { grabbing = foundMatch; bestD = dMatch; bestTheta = scanCenter(iMatch); }  // 【Rev.0.2】
      else if (foundAny >= 0) { grabbing = foundAny; bestD = dAny; bestTheta = scanCenter(iAny); }
      if (foundMatch >= 0 || foundAny >= 0) {
        leadSide = +1;
        setState(M_ALIGN, now);
      } else if (!wide) {
        setState(M_FRONT_WIDE, now);
      } else {
        skipTarget(now);
      }
      break;
    }

    case M_ALIGN:                    // 測った方向へ向きを合わせる
      if (entry) {
        motionTurnTo(ph + alignAngle(bestTheta, bestD), now);
      } else if (motionDone()) {
        setState(M_APPROACH, now);
      }
      break;

    case M_APPROACH: {               // 先頭側の距離センサだけを見ながら寄る
      if (entry) {
        apMiss = 0;
        apGuard = 0;                   // 【Rev.0.10】
        apLastD = bestD;
        apClose = (bestD <= CLOSE_CM);
        apCloseSince = now;
        apLastPing = 0;
        apNoRespSince = 0;             // 【Rev.0.9】
        apByCircle = false;            // 【Rev.0.2】
        apFar = (bestD > FAR_CM) && !apRescanned;  // 【Rev.0.2】【Rev.0.5】測り直しは缶ごとに1回まで
      }
      unsigned long limit = (leadSide > 0) ? APPROACH_TIMEOUT_MS : REAR_TIMEOUT_MS;
      if (now - msEnter > limit) { Serial.println(F("# approach timeout")); approachFailed(now); break; }

      bool circle = blackCount(leadSide) >= CIRCLE_CONFIRM;
      // 完了: 先頭側のフォトセンサが円 かつ 距離が DONE_CM 以内（班共有資料）
      if (circle && (apClose || (apLastD > 0 && apLastD <= DONE_CM))) {
        stopMotors(now); apByCircle = true; enterComplete(now, F("circle")); break;
      }
      if (now - apLastPing < SONAR_APPROACH_MS || now - lastPingMs < SONAR_GAP_MS) break;
      apLastPing = now;
      float d = ping(leadSide);
      // 【Rev.0.9】応答なし(-2)が NORESP_STOP_MS より続いたら、止まって戻るのを待つ（見えないまま進まない）
      if (d == -2) {
        if (apNoRespSince == 0) apNoRespSince = now;
        else if (now - apNoRespSince > NORESP_STOP_MS) setMotors(0, 0);
        break;
      }
      apNoRespSince = 0;
      if (d < 0) break;   // 【Rev.0.5】センサが前の測定中。見失いには数えず、次の周期で測る
      bool valid = (d > 0) && (d <= apLastD + JUMP_CM);

      // 【Rev.0.10】GUARD_CM 以内が GUARD_CONFIRM 回続いたときだけ止まる
      if (valid && d <= GUARD_CM) apGuard++; else apGuard = 0;
      if (valid && apGuard >= GUARD_CONFIRM) { // 円が見えないまま缶に当たりそうなとき
        apLastD = d; stopMotors(now); enterComplete(now, F("guard")); break;
      }
      if (apClose && !valid) {                // 近すぎて測れない。遅い速さで少しだけ寄る
        if (now - apCloseSince > CLOSE_CREEP_MS) { stopMotors(now); enterComplete(now, F("creep")); break; }
        setMotors(leadSide * PWM_MIN, leadSide * PWM_MIN);
        break;
      }
      if (!valid) {
        if (++apMiss >= APPROACH_MISS_MAX) { Serial.println(F("# lost")); approachFailed(now); }
        break;
      }
      apMiss = 0;
      apLastD = d;
      // 【Rev.0.2】遠い缶はまっすぐ寄るあいだに左右差で曲がるので、RESCAN_CM まで来たら測り直す（やり直し回数には数えない）
      if (apFar && leadSide > 0 && d <= RESCAN_CM) {
        apRescanned = true;            // 【Rev.0.5】次に入ったときは測り直さない
        Serial.println(F("# rescan"));
        stopMotors(now); setState(M_FRONT_SCAN, now); break;
      }
      if (d <= CLOSE_CM && !apClose) { apClose = true; apCloseSince = now; }
      int far = (leadSide > 0) ? PWM_CRUISE : PWM_BACK;
      int p = (d - DONE_CM > SLOW_ZONE_CM) ? far : PWM_SLOW;
      setMotors(leadSide * p, leadSide * p);
      break;
    }

    case M_COMPLETE:                 // 止まって LED とブザーを 2.2 秒
      if (entry) {
        stopMotors(now);
        digitalWrite(ALARM_pin, HIGH);
        // 【Rev.0.2】位置の直し方を変えた（旧: 向きを地図の缶への方向で上書きしていた）。
        //   1) 測った距離から缶の中心の位置を出し、地図でいちばん近い缶を選び直す（CORR_MAX_CM より遠ければ直さない）
        //   2) 向きは、推定の向きと「地図の缶への方向」の中間にする（首振りの刻みの誤差を丸ごと入れない）
        //   3) 円で止まったときは、フォトセンサが円の縁にある位置関係から距離を出す
        float hs = wrap360(ph + (leadSide > 0 ? 0 : 180));                // 先頭側が向いている向き
        float r = apByCircle ? PHOTO_OFFSET_CM + CIRCLE_R_CM - 1.0
                             : SONAR_OFFSET_CM + ((apLastD > 0) ? apLastD : DONE_CM) + CAN_R_CM;
        float mx = px + r * sin(hs * DEG_TO_RAD), my = py - r * cos(hs * DEG_TO_RAD);
        int ci = -1;
        float cbest = CORR_MAX_CM * CORR_MAX_CM;
        for (int i = 0; i < 12; i++) {
          float dx = mx - CAN_X[i], dy = my - CAN_Y[i];
          if (dx * dx + dy * dy < cbest) { cbest = dx * dx + dy * dy; ci = i; }
        }
        if (ci >= 0) {
          grabbing = ci;
          float b = bearingTo(CAN_X[ci], CAN_Y[ci]);
          float hNew = wrap360(hs + 0.5 * wrap180(b - hs));
          ph = wrap360(hNew - (leadSide > 0 ? 0 : 180));
          px = CAN_X[ci] - r * sin(hNew * DEG_TO_RAD);
          py = CAN_Y[ci] + r * cos(hNew * DEG_TO_RAD);
        }
        nDone++;
        if (grabbing != lastCan) {
          if (!(visitedMask & (1 << grabbing))) { score += 10; visitedMask |= (1 << grabbing); }
          else score += 2;
        }
        lastCan = grabbing;
        Serial.print(F("# matched can ")); Serial.print(grabbing + 1);   // 【Rev.0.11】選び直したあとの缶
        Serial.print(F(" score=")); Serial.print(score);
        Serial.print(F(" n=")); Serial.println(nDone);
      } else if (now - msEnter >= STOP_SETTLE_MS + STOP_MS) {   // 【Rev.0.2】止まるまでの余裕を足した
        digitalWrite(ALARM_pin, LOW);
        setState(M_BACKOFF, now);
      }
      break;

    case M_BACKOFF:                  // 向きを変えずに 10cm 下がる
      if (entry) {
        motionDrive(BACKOFF_CM, -leadSide, PWM_BACK, now);
      } else if (motionDone()) {
        if (leadSide > 0) {          // 前で取った: 次の番号の缶へ
          target = (grabbing + 1) % 12;
          viaPrev = true;            // 【Rev.0.13】まず今取った缶の経由点へ戻る
          retries = 0;
          escapes = 0;               // 【Rev.0.2】
          rearSkip = false;
        }                            // 後ろで取った: 同じ経由点に戻って前の缶を取る
        apRescanned = false;         // 【Rev.0.5】
        leadSide = +1;
        setState(M_GOTO_TURN, now);
      }
      break;

    case M_ESCAPE:                   // 境界を踏んだ: 反対へ戻ってから経由点へ
      if (entry) {
        motionDrive(ESCAPE_CM, escapeDir, PWM_SLOW, now);
      } else if (motionDone()) {
        leadSide = +1;
        // 【Rev.0.2】同じ道をもう一度走ると同じ黒を踏んで無限ループになるので、回数で動きを変える
        escapes++;
        if (escapes >= ESCAPE_MAX) skipTarget(now);            // この缶は諦める
        else if (escapes >= ESCAPE_DIRECT) setState(M_FACE, now); // 経由点へ行かず、その場で缶の方を向いて探す
        else setState(M_GOTO_TURN, now);
      }
      break;

    case M_RECOVER:                  // 1ループが長すぎたとき: 止めてやり直す
      if (entry) motionAbort(now);
      else if (now - msEnter >= 100) setState(M_GOTO_TURN, now);
      break;
  }
}

//==================================================================
//  試験モード
//==================================================================
uint8_t calStep = 0;
unsigned long calT = 0;

// 【Rev.0.5】距離の表示。反射なし・100cm超は「--」、Echo が High のまま（センサが測定中）は「busy」
void printDist(float d) {
  if (d > 0) Serial.print(d, 1);
  else if (d == 0) Serial.print(F("--"));
  else if (d == -2) Serial.print(F("noresp"));   // 【Rev.0.9】
  else Serial.print(F("busy"));
}

void runSensorMode(unsigned long now) {
  static bool front = true;
  static float dF = 0, dB = 0;
  if (now - lastPingMs >= 30) {          // 前と後ろを交互に測る
    if (front) dF = ping(+1); else dB = ping(-1);
    front = !front;
  }
  if (now - lastPrintMs >= PRINT_MS) {
    lastPrintMs = now;
    Serial.print(F("PF1:")); Serial.print(pf1);
    Serial.print(F(" PF2:")); Serial.print(pf2);
    Serial.print(F(" PB1:")); Serial.print(pb1);
    Serial.print(F(" PB2:")); Serial.print(pb2);
    Serial.print(F(" dF:")); printDist(dF);
    Serial.print(F(" dB:")); printDist(dB);
    Serial.println();
  }
}

void printOdo() {
  Serial.print(F("odo dist=")); Serial.print(odoDist, 1);
  Serial.print(F(" turn=")); Serial.print(odoTurn, 1);
  Serial.print(F(" pose=")); Serial.print(px, 1); Serial.print(',');
  Serial.print(py, 1); Serial.print(','); Serial.println(ph, 1);
}

void runCalStraight(unsigned long now) {
  switch (calStep) {
    case 0: if (now - calT >= 2000) { motionDrive(CAL_DIST_CM, +1, CAL_PWM, now); calStep = 1; } break;
    case 1: if (motionDone()) { printOdo(); calT = now; calStep = 2; } break;
    case 2: if (now - calT >= 3000) { motionDrive(CAL_DIST_CM, -1, CAL_PWM, now); calStep = 3; } break;
    case 3: if (motionDone()) { printOdo(); Serial.println(F("done")); calStep = 4; } break;
  }
}

void runCalTurn(unsigned long now) {
  switch (calStep) {
    case 0: if (now - calT >= 2000) { odoTurn = 0; calStep = 1; } break;
    case 1:
      if (odoTurn >= 360.0) { stopMotors(now); printOdo(); Serial.println(F("done")); calStep = 2; }
      else setMotors(PWM_TURN, -PWM_TURN);
      break;
  }
}

//==================================================================
void setup() {
  Serial.begin(115200);

  // 【Rev.0.3】JP1 短絡のため STBY は操作しない。D3 を LOW にすると Vcc とぶつかる
  // pinMode(STBY, OUTPUT);
  // digitalWrite(STBY, LOW);
  pinMode(M1_PWM, OUTPUT); pinMode(M1_IN1, OUTPUT); pinMode(M1_IN2, OUTPUT);
  pinMode(M2_PWM, OUTPUT); pinMode(M2_IN1, OUTPUT); pinMode(M2_IN2, OUTPUT);
  writeMotors();                 // ブレーキ
  pinMode(Trig_F, OUTPUT); digitalWrite(Trig_F, LOW);
  pinMode(Trig_B, OUTPUT); digitalWrite(Trig_B, LOW);
  pinMode(Echo_F, INPUT);  pinMode(Echo_B, INPUT);
  pinMode(PF1_pin, INPUT); pinMode(PF2_pin, INPUT);
  pinMode(PB1_pin, INPUT); pinMode(PB2_pin, INPUT);
  pinMode(ALARM_pin, OUTPUT); digitalWrite(ALARM_pin, LOW);

  // サーボは1個ずつ正面へ（2個同時に動かすと5Vが下がるおそれ。班共有資料）
  servoF.attach(SERVO_F_pin, 800, 2200);   // パルス幅は sketch6 Rev.4 と同じ
  servoF.write(SERVO_CENTER_F);            // 【Rev.0.12】起動時だけ直接書く（servoCur は正面で始まる）
  delay(400);
  servoB.attach(SERVO_B_pin, 800, 2200);
  servoB.write(SERVO_CENTER_B);
  delay(400);

  // 【Rev.0.5】版と MODE を出す。文字が化けるときはシリアルモニタの速度が 115200 になっていない
  Serial.print(F("robot_main Rev.0.13 start MODE="));   // 【2026.12.16 Rev.0.13】
  Serial.print(MODE);
  Serial.println(F(" (0=RUN 1=SENSOR 2=CAL_STRAIGHT 3=CAL_TURN)"));
  if (MODE == MODE_RUN && START_BY_SERIAL) Serial.println(F("# send 's' to start (START_BY_SERIAL)"));   // 【Rev.0.8】

  // if (MODE != MODE_SENSOR) digitalWrite(STBY, HIGH);   // 【Rev.0.3】JP1 短絡のため不要

  unsigned long now = millis();
  lastOdoMs = lastMotorMs = lastLoopMs = calT = now;
  lastGlideMs = now;   // 【Rev.0.12】
  setState(M_WAIT_START, now);
}

void loop() {
  unsigned long now = millis();

  // 1ループが長すぎたら、止めて状態をやり直す（止まったままだと打ち切られる）
  unsigned long loopDt = now - lastLoopMs;
  lastLoopMs = now;
  if (MODE == MODE_RUN && loopDt > LOOP_WATCHDOG_MS &&
      ms != M_WAIT_START && ms != M_COMPLETE && ms != M_RECOVER) {
    Serial.print(F("# watchdog ")); Serial.println(loopDt);
    if (sc != SC_IDLE) { servoWrite(scSide, 0); sc = SC_IDLE; }
    setState(M_RECOVER, now);
  }

  readPhotos(now);

  switch (MODE) {
    case MODE_SENSOR:       runSensorMode(now); break;
    case MODE_CAL_STRAIGHT: runCalStraight(now); break;
    case MODE_CAL_TURN:     runCalTurn(now); break;
    default:
      updateScanner(now);
      updateMission(now);
      if (now - lastPrintMs >= PRINT_MS) {
        lastPrintMs = now;
        // 【Rev.0.8】時刻、PWM（左右）、接近中の距離も出す
        Serial.print(now); Serial.print(' ');
        Serial.print(STATE_NAME[ms]); Serial.print(' ');
        Serial.print(px, 0); Serial.print(','); Serial.print(py, 0); Serial.print(',');
        Serial.print(ph, 0); Serial.print(F(" P:"));
        Serial.print(pf1); Serial.print(pf2); Serial.print(pb1); Serial.print(pb2);
        Serial.print(F(" L:")); Serial.print(curL); Serial.print(F(" R:")); Serial.print(curR);
        if (ms == M_APPROACH) { Serial.print(F(" d:")); Serial.print(apLastD, 1); }
        Serial.print(F(" s=")); Serial.println(score);
      }
      break;
  }
  updateMotion(now);
  updateMotors(now);
  updateServo(now);    // 【Rev.0.12】首を 1°ずつ回す
}
