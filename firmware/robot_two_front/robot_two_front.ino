#include "Arduino.h"
#include "avr/io.h"
#include "Servo.h"
//==================================================================
//  探索ロボット F3班 本番用プログラム（前の距離センサ2個版）
//  作戦5: 外周を右回り + 真後ろが近いときだけ後ろで取る
//  Arduino UNO
//  【2026-12-11 2個方式】robot_main Rev.0.2 を写して、前の距離センサを固定の2個にした版。
//   前のサーボは外し、FR は D10 の1本で Trig と Echo を兼ねる
//  2026.12.04  Rev.0.1（実機では未確認。定数はほぼ全部「仮」）
//  2026.12.09  Rev.0.2  PC上のシミュレーションで見つかった問題を直した（下の【Rev.0.2】の箇所）
//   ・境界で戻ったあと同じ道を走り続ける無限ループを止める（ESCAPE の回数を数える）
//   ・黒を踏んだとき、すぐ前に缶が見えれば円とみなす（推定位置だけで判断しない）
//   ・完了時の位置の直し方を、向きを半分だけ寄せる形にし、どの缶か測った位置で選び直す
//   ・首振りで同じ距離が並んだときは、その範囲の真ん中を缶の方向にする
//   ・35cmより遠い缶は25cmまで寄ってから測り直す
//   ・停止時間にブレーキ分の余裕を足す、スタート位置を定数にする
//  2026.12.10  配線の変更に合わせ、後ろのサーボと後ろの距離センサ Trig のピンを入れ替えた（D9⇔A5）
//  2026.12.11  Rev.1.0【2026-12-11 2個方式】前の距離センサを固定の2個にした（robot_main Rev.0.2 から分岐）
//   ・FL は今までの前の距離センサ（Trig D12 / Echo D13）。FR は D10 の1本で Trig と Echo を兼ねる。
//     前のサーボ（D10）は外した。後ろのセンサとサーボは今までどおり
//   ・FL と FR を33msごとに交互に1回だけ測り、100msより古い値は無効として扱う（pingFront）
//   ・首振り（FRONT_SCAN）をやめ、止まったまま2個を測る FRONT_CHECK にした。片側だけ見えたら
//     その側へ10°回って測り直す（3回まで）
//   ・前の缶の方向は、2つの円（センサの位置と距離＋缶の半径）の交点から出す
//   ・寄りながら左右の距離の差で向きを直す（差分ステアリング、KP_STEER・STEER_MAX）
//   ・35cmより遠い缶を25cmで止まって測り直す動き（apFar）はやめた
//   ・完了した道（photo+apClose / photo+near / guard / creep）をシリアルに出す
//  2026.12.15  Rev.1.1  robot_main Rev.0.3 に合わせ、モータドライバの JP1 短絡（STBY は Vcc 直結で常に High）に
//               対応して STBY を D3 で操作する3行を止めた（下の【Rev.1.1】の箇所）。D3 は空きピン
//  2026.12.16  Rev.1.2  robot_main Rev.0.7 と同じく、2026-12-16 に測った値を定数に入れた（下の【Rev.1.2】の箇所）。
//               ピンとモータの論理は変えていない
//   ・速さの表 SPEED_CMS を実測にした（PWM100→18.3、150→28.3、200→36.7cm/s。230 の 41.7 は外挿【計算】）
//     実効トレッド TRACK_CM を 12.0 → 10.8 にした（p150 の 28.3cm/s と 300°/s から 2v/ω【計算】）
//   ・距離センサの位置を前後別にした（SONAR_OFFSET_F_CM 11.5 / SONAR_OFFSET_B_CM 10.3）。
//     前の2個の取付位置 FL_X_CM / FR_X_CM も、実測の前のセンサと同じ 11.5 にそろえた
//   ・フォトセンサの位置 PHOTO_OFFSET_CM を 10.5 → 13.3 にした（全長 23 → 29.5cm になったため）
//   ・後ろのサーボの正面を 90 → 82 にした（12/16 に実機で測定。robot_main Rev.0.6 と同じ値）
//   ・缶の座標・経由点・スタート位置を実測にした（白い面 170.5×80、スタート (85.3, 40)）
//   ・完了の手前で止める距離 STOP_CM を足した（下の【Rev.1.2】の箇所）。先頭の突起が距離センサの面より
//     3.5cm 前にあるので、円を踏むまで寄ると先頭が缶に当たって倒す。止まる直前の速さも PWM_MIN に落とした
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

const uint8_t MODE = MODE_SENSOR;

// 後ろで取る動きを使うか。班共有資料の進め方どおり、前で取れるのを確かめてから true にする
const bool ENABLE_REAR_GRAB = false;

//------------------------------------------------------------------
//  ピン割り当て（班共有資料「ピン割り当てと電源」/ インターフェース仕様表）
//------------------------------------------------------------------
// 【2026.12.16 左右入れ替え】robot_main と同じく、実機に合わせて左右のピンを入れ替えた
#define M1_PWM      5   // 右モータ 速度【2026.12.16 6→5】
#define M1_IN1     14   // 右モータ 方向（A0）【2026.12.16 A2→A0】
#define M1_IN2     15   // 右モータ 方向（A1）【2026.12.16 A3→A1】
#define M2_PWM      6   // 左モータ 速度【2026.12.16 5→6】
#define M2_IN1     16   // 左モータ 方向（A2）【2026.12.16 A0→A2】
#define M2_IN2     17   // 左モータ 方向（A3）【2026.12.16 A1→A3】
// #define STBY     3   // 【Rev.1.1】JP1 短絡で STBY は常に High。Arduino にはつながない（D3 は空き）
#define SERVO_B_pin  9  // 後ろのサーボ【12/10 A5→D9に変更】
#define Trig_F     12   // 前の距離センサ FL（今までの前の距離センサ）
#define Echo_F     13
// 【2026-12-11 2個方式】前の距離センサ FR は Trig と Echo を1本（D10）で兼ねる。
//   前のサーボをやめて空いたピン。測るときは出力でパルスを出してから入力に戻す
#define FR_pin     10
#define Trig_B     19   // 後ろの距離センサ（A5）【12/10 D9→A5に変更】
#define Echo_B     11
// 【2026.12.16 前後入れ替え】MODE_SENSOR で1個ずつ黒を当てて確かめた。前の距離センサ側で D8・D7、
//   後ろで D4・D2 が反応したので、配線はそのままでピンを入れ替えた（前左 D8、前右 D7、後左 D4、後右 D2）
#define PF1_pin     8   // 前の左のフォトセンサ【2026.12.16 2→8】
#define PF2_pin     7   // 前の右のフォトセンサ【2026.12.16 4→7】
#define PB1_pin     4   // 後ろの左のフォトセンサ【2026.12.16 7→4】
#define PB2_pin     2   // 後ろの右のフォトセンサ【2026.12.16 8→2】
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

// 速さの表（PWM → cm/s）【2026.12.16 Rev.1.2 実測】robot_main Rev.0.7 と同じ値（8b の実測）。
//   230 の 41.7 だけは 150→200 の傾きで伸ばした【計算】
const int   SPEED_PWM[] = {90, 100, 150, 200, 230};
const float SPEED_CMS[] = {0.0, 18.3, 28.3, 36.7, 41.7};   // 【2026.12.16 実測 15.0→18.3、24.0→28.3、32.0→36.7、36.0→41.7】
const int   N_SPEED = sizeof(SPEED_PWM) / sizeof(SPEED_PWM[0]);
// 実効トレッド（cm）【2026.12.16 Rev.1.2 計算】10.8（p150 の 28.3cm/s と右回り 300°/s から 2v/ω）。
//   接地の中心どうしの 9.45cm【実測】より広い。MODE_CAL_TURN で測り直したら
//   TRACK_CM ← TRACK_CM × 360 ÷ 実際の角度 で直す
const float TRACK_CM = 10.8;

// --- 車体と缶の形 ---
// 【2026.12.16 Rev.1.2】距離センサの位置を前後別にした（Rev.1.1 までは前後共通の 9.0）。
//   実測は前 11.5・後ろ 10.3（トランスデューサの面まで）。式の a は先頭側の値を使う（sonarOffset）
const float SONAR_OFFSET_F_CM = 11.5;  // 【2026.12.16 実測 9.0→11.5】回転中心から前の距離センサの面まで
const float SONAR_OFFSET_B_CM = 10.3;  // 【2026.12.16 実測 9.0→10.3】回転中心から後ろの距離センサの面まで
const float PHOTO_OFFSET_CM = 13.3;  // 【2026.12.16 実測 10.5→13.3】回転中心からフォトセンサの窓の中心まで（全長29.5cm）
const float CAN_R_CM        = 3.25;  // 【資料】缶の直径6.5cm
const float CIRCLE_R_CM     = 7.0;   // 【資料】円形シートの半径

// 先頭側（+1: 前、-1: 後ろ）の距離センサの位置（回転中心から先頭方向へ）
float sonarOffset(int side) { return (side > 0) ? SONAR_OFFSET_F_CM : SONAR_OFFSET_B_CM; }

// --- 前の距離センサ2個【2026-12-11 2個方式】（車体/車体.md 第1節）---
// 位置は回転の中心から見た値。前が +、右が +（cm）
// 【2026.12.16 Rev.1.2】前後の位置を 9.0 → 11.5 にした。車体.md の「今と同じ SONAR_OFFSET_CM」が
//   実測で 11.5 になったため（9.0 は実測前の値）。左右 ∓4cm と内側 5° は設計のまま。
//   【要確認】2個の板を作ったら、面の位置を実測して FL_X_CM / SONAR_OFFSET_F_CM をそろえる
const float FL_X_CM = 11.5, FL_Y_CM = -4.0;   // FL（左）。前 11.5cm【実測 12-16】・左 4cm【設計】
const float FR_X_CM = 11.5, FR_Y_CM = +4.0;   // FR（右）。前 11.5cm【実測 12-16】・右 4cm【設計】
const float FRONT_IN_DEG = 5.0;              // 【資料】内側に向けた角。片側だけで測ったときに使う
const unsigned long FRONT_PING_MS  = 33;     // 【資料】FL と FR を交互に測る間隔（1個あたり66ms）
const unsigned long FRONT_STALE_MS = 100;    // 【資料】これより古い値は無効として扱う

// --- 判定のしきい値 ---
const float DONE_CM        = 8.0;   // 【資料】完了の距離（約8cm、要実測）
// 【2026.12.16 Rev.1.2】缶の手前で止まる距離（距離センサの読み）。実測の車体は先頭の突起が距離センサの面より
//   3.5cm 前にあるので、フォトセンサが円の外側（缶の中心から7cm）を踏んだ時点で止まると、先頭は缶の中心から
//   5.3cm まで来る。ブレーキが効くまでに 1cm ほど進むと缶に当たって倒すので、先頭が円の内側に入る
//   7.0cm で止める（robot_main Rev.0.7 と同じ）
const float STOP_CM        = 7.0;   // 【仮】先頭が円の内側に入る距離（実機で止まる位置を測って直す）
const float GUARD_CM       = 3.0;   // 【仮】円が見えなくてもこれより近ければ止まる（缶に当てない保険）
const float CLOSE_CM       = 10.0;  // 【仮】これより近いと超音波が不安定になるので惰性で寄る
const float SLOW_ZONE_CM   = 20.0;  // 【資料】残り20cm以下は寄りの速さ
// 【2026.12.16 Rev.1.2】実測の寸法でも、いちばん遠いのはスタートから1番の缶（センサの面から缶の面まで 69.0cm）なので 80 のままで足りる
const float FRONT_MAX_CM   = 80.0;  // 【資料は25〜70cm】スタートから1番の缶が約70cmなので80にした
const float REAR_GRAB_CM   = 20.0;  // 【資料】後ろの距離センサの読みで約20cm以内なら後ろで取る
const float JUMP_CM        = 15.0;  // 【仮】接近中に前回より急に遠くなったら見失ったとみなす
const float MATCH_CM       = 12.0;  // 【仮】測った缶の位置と地図の缶の位置のずれの許容
// 【2026.12.16 Rev.1.2】缶が枠の内側の縁から1.5〜3cm しか離れていないので 13cm の輪は枠にかかるが、
//   この判定を使うのは接近中で、距離が SLOW_ZONE_CM(20) 以下のときは先に境界を無視する（そのときフォトセンサは
//   缶の中心から約21cm）。枠を円と見誤るのは 20cm より遠いときだけで、そのときは輪の外にいるので 13 のままでよい
const float CIRCLE_IGNORE_CM = CIRCLE_R_CM + 6.0;  // 【仮】フォトセンサが缶の中心からこれ以内なら黒は円とみなす
const float BOUNDARY_SONAR_CM = 15.0; // 【Rev.0.2】【仮】黒を踏んだとき先頭側でこれより近くに物があれば円とみなす
const float SCAN_SAME_CM   = 1.5;   // 【Rev.0.2】【仮】首振りでいちばん近い距離からこの差以内なら同じ缶とみなす
const float WIDE_NEAR_CM   = 20.0;  // 【Rev.0.2】【仮】広い首振りで、地図と合わなくてもこれより近ければ缶とみなす
const float CORR_MAX_CM    = 20.0;  // 【Rev.0.2】【仮】完了時に、測った缶の位置から地図の缶を選び直す範囲
// 【2026.12.16 Rev.1.2】全長 23 → 29.5cm の確認。前で取るとき完了の位置は回転中心から 11.5＋8＋3.25＝22.75cm
//   （缶の中心まで）、後ろで取るとき 10.3＋8＋3.25＝21.55cm。10cm 下がっても 32.75cm 以下で、経由点（枠から
//   20.6cm 以上）へ戻る動きに収まる。8cm 戻れば先頭のフォトセンサは 21.3cm 枠から離れる（車体の角 16.1cm）
const float BACKOFF_CM     = 10.0;  // 【資料】完了後に下がる距離
const float ESCAPE_CM      = 8.0;   // 【仮】境界を踏んだときに戻る距離
const float MAX_SONAR_CM   = 100.0; // 【手引き】100cmで打ち切り
const unsigned long SONAR_TIMEOUT_US = 6500;  // 100cm×58.5us + 送信までの遅れ分

const int REAR_SCAN_DEG  = 20;  // 【資料】真後ろ±20°
const int SCAN_STEP_DEG  = 10;  // 【資料】5方向

// --- 2個方式の前の缶の測り方と寄り方【2026-12-11 2個方式】---
const float FRONT_ALIGN_DEG = 8.0;   // 【仮】缶の方向のずれがこれ以下なら回らずに寄る
const int   FRONT_RETRY_DEG = 10;    // 【仮】片側だけ見えたときに、その側へ回って測り直す角
const uint8_t FRONT_RETRY_MAX = 3;   // 【仮】片側だけのときに測り直す回数
const float FRONT_WIDE_DEG  = 45.0;  // 【仮】FRONT_WIDE で車体ごと回る範囲（±。資料は±90°）
const int   FRONT_WIDE_STEP_DEG = 15;  // 【仮】FRONT_WIDE の刻み
const int   KP_STEER = 8;            // 【仮】左右の距離の差1cmあたりのPWM（差分ステアリング）
const int   STEER_MAX = 40;          // 【仮】差分ステアリングで振れるPWMの上限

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
const unsigned long SETTLE_MS       = 80;    // 【仮】止まってから次の動きまで
const unsigned long TURN_TIMEOUT_MS  = 4000; // 【仮】
const unsigned long DRIVE_TIMEOUT_MS = 8000; // 【仮】
const unsigned long LOOP_WATCHDOG_MS = 50;   // 【資料】1ループが50msを超えたら止めてやり直す
const unsigned long PRINT_MS        = 200;
const float TURN_TOL_DEG  = 2.0;   // 【仮】旋回をやめる角度の誤差
const float TURN_SLOW_DEG = 25.0;  // 【仮】これより目標に近いと旋回を遅くする

// --- サーボ（配布 sketch6 のコメント: 正面90度、一番右180度）---
// 【2026-12-11 2個方式】前のサーボは外したので、後ろだけ。
//   使う範囲は 82±20°（62〜102）で、実測の当たらない範囲 22〜142 の内側（robot_main Rev.0.6）
const int SERVO_CENTER_B = 82;  // 【2026.12.16 Rev.1.2 実測 90→82】後ろの首が正面を向く角度（robot_main と同じ）
const int SERVO_DIR_B = +1;     // 【2026.12.16 実測】正面+20 で上から見て時計回り → +1

// --- フォトセンサ ---
const int PHOTO_BLACK = HIGH;   // 【sketch2のコメント】缶エリア(黒)に近づくと HIGH

// --- 試験モードの値 ---
// 【Rev.0.2】スタート位置。【要確認】実施要項 p.4 ではスタート地点は競技開始前に指定される。
//   指定されたらここを書き換える（缶の座標・経由点も同じ座標系）
// 【2026.12.16 Rev.1.2 実測】白い面（170.5×80）の中央 (85.3, 40)。向きは 90°（右）
const float START_X = 85.3, START_Y = 40, START_H = 90;

const float CAL_DIST_CM = 100.0;  // 【資料】1mまっすぐ走らせる
const int   CAL_PWM     = 200;

//------------------------------------------------------------------
//  地図【2026.12.16 Rev.1.2 実測】docs/FIELD.md「実測から求めた缶の座標」（robot_main Rev.0.7 と同じ）
//  白い面（黒い枠の内側）は 170.5×80cm。原点はその左上の角。缶は枠の内側の縁から 1.5cm または 3cm（角）。
//  経由点は「缶から来る側の内側へ斜め45°・27cm」（1番だけ缶の真左27cm）。斜めの成分は 27÷√2＝19.1cm
//  配列の添字 0〜11 が缶の番号 1〜12
//------------------------------------------------------------------
const float CAN_X[12] = {169.0, 167.5, 126.4,  85.3,  44.1,   3.0,   1.5,   3.0,  44.1,  85.3, 126.4, 167.5};
const float CAN_Y[12] = { 40.0,  77.0,  78.5,  78.5,  78.5,  77.0,  40.0,   3.0,   1.5,   1.5,   1.5,   3.0};
const float WP_X[12]  = {142.0, 148.4, 145.5, 104.4,  63.2,  22.1,  20.6,  22.1,  25.0,  66.2, 107.3, 148.4};
const float WP_Y[12]  = { 40.0,  57.9,  59.4,  59.4,  59.4,  57.9,  59.1,  22.1,  20.6,  20.6,  20.6,  22.1};

//==================================================================
//  変数
//==================================================================
Servo servoB;   // 【2026-12-11 2個方式】前のサーボは外した（servoF は使わない）

// 推定した位置と向き（車輪の指令から積算する）
float px = 85.3, py = 40, ph = 90;   // 【Rev.1.2】START_X/Y/H と同じ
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

// 【2026-12-11 2個方式】前の距離センサ（0=FL, 1=FR）の距離と、測った時刻
float dFL = 0, dFR = 0;          // cm。反射なし・100cm超は 0
unsigned long tFL = 0, tFR = 0;  // 測った時刻（millis）
uint8_t pingNext = 0;            // 次に測る側（0=FL, 1=FR）
unsigned long lastFrontPingMs = 0;  // 前の計測をした時刻（33ms の決まりに使う）
float dB = 0;                    // 【2026-12-11 2個方式】MODE_SENSOR で表示する後ろの距離

// 動きの実行（旋回・直進）
enum { MV_IDLE, MV_TURN, MV_DRIVE, MV_SETTLE };
uint8_t mv = MV_IDLE;
float mvTargetH = 0, mvDist = 0, mvStartOdo = 0;
int mvDir = 1, mvPwm = 0;
unsigned long mvStartMs = 0, mvSettleUntil = 0;

// 首振り
enum { SC_IDLE, SC_MOVE_WAIT, SC_RETURN_WAIT, SC_DONE };
uint8_t sc = SC_IDLE;
int scFrom = 0, scStep = 10, scN = 0, scIdx = 0;
float scD[9];
unsigned long scUntil = 0;

// 作戦の状態
enum {
  M_WAIT_START, M_GOTO_TURN, M_GOTO_DRIVE, M_FACE,
  M_REAR_SCAN, M_FRONT_CHECK, M_FRONT_WIDE, M_ALIGN, M_APPROACH,
  M_COMPLETE, M_BACKOFF, M_ESCAPE, M_RECOVER, M_END
};
const char* const STATE_NAME[] = {
  "WAIT", "GOTO_TURN", "GOTO_DRIVE", "FACE",
  "REAR_SCAN", "FRONT_CHECK", "FRONT_WIDE", "ALIGN", "APPROACH",
  "COMPLETE", "BACKOFF", "ESCAPE", "RECOVER", "END"
};
uint8_t ms = M_WAIT_START;
bool msEntry = true;
unsigned long msEnter = 0;

int target = 0;        // 次に前で取る缶（0〜11）
int grabbing = -1;     // いま取りに行っている缶
int lastCan = -1;      // 直前に取った缶（続けて取ると0点）
int leadSide = +1;     // +1: 前が先頭、-1: 後ろが先頭（班共有資料の dir）
int moveDir = +1;      // 経由点へ移るときの向き
int escapeDir = -1;
uint8_t retries = 0;
uint8_t escapes = 0;   // 【Rev.0.2】いまの缶を狙っている間に境界を踏んだ回数
bool apByCircle = false; // 【Rev.0.2】完了を円で判定したか（位置の直し方に使う）
bool rearSkip = false; // この経由点では後ろで取るのをやめる（失敗したとき）
float bestTheta = 0, bestD = 0;   // 後ろの首振りで測った缶の向き（正面からの角）と距離
float bestTurn = 0;               // 【2026-12-11 2個方式】M_ALIGN で回る角（車体から見た缶の向き）

// FRONT_CHECK【2026-12-11 2個方式】止まったまま2個で測る
uint8_t fcRetry = 0;                 // 片側だけだったので測り直した回数
uint8_t fcPhase = 0;                 // 0: 測って待つ、1: 片側へ回っている
unsigned long fcMeasuredFrom = 0;    // この時刻以降に測った値だけを使う

// FRONT_WIDE【2026-12-11 2個方式】車体ごと回りながら探す
uint8_t wideStep = 0;
bool wideSettled = false;             // 回り終わってから測り直したか
float wideBaseH = 0;
unsigned long wideMeasuredFrom = 0;
bool wideFound = false;
float wideBestH = 0, wideBestD = 0;   // 選んだ缶の地図上の向き（絶対）と距離
int8_t wideBestCan = -1;

// 接近
unsigned long apLastPing = 0, apCloseSince = 0, apSeen = 0;
float apLastD = 0;
uint8_t apMiss = 0;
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

// 前回からの時間ぶん、いまの PWM で位置と向きを積算する
void integrateOdometry(unsigned long now) {
  float dt = (now - lastOdoMs) / 1000.0;
  lastOdoMs = now;
  if (dt <= 0) return;
  float vL = (curL >= 0 ? 1 : -1) * speedOf(curL);
  float vR = (curR >= 0 ? 1 : -1) * speedOf(curR);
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

// エコーの時間（us）を距離（cm）にする。反射なし・100cm超は 0
float cmFromPulse(unsigned long t) {
  if (t == 0) return 0;
  float d = t / 58.5;
  return (d > MAX_SONAR_CM) ? 0 : d;
}

// 距離を1回測る（配布 sketch1 の Trig の出し方）
float pingPins(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long t = pulseIn(echo, HIGH, SONAR_TIMEOUT_US);
  lastPingMs = millis();
  return cmFromPulse(t);
}

// 【2026-12-11 2個方式】前の距離センサ FL（今までの前のセンサと同じ Trig/Echo の2本）
float pingFL() { return pingPins(Trig_F, Echo_F); }

// 【2026-12-11 2個方式】前の距離センサ FR。Trig と Echo が1本（D10）なので、
//   出力で10usのパルスを出してから入力に戻し、同じピンで pulseIn する（NewPing と同じ使い方）
float pingFR() {
  pinMode(FR_pin, OUTPUT);
  digitalWrite(FR_pin, LOW);
  delayMicroseconds(2);
  digitalWrite(FR_pin, HIGH);
  delayMicroseconds(10);
  digitalWrite(FR_pin, LOW);
  pinMode(FR_pin, INPUT);
  unsigned long t = pulseIn(FR_pin, HIGH, SONAR_TIMEOUT_US);
  lastPingMs = millis();
  return cmFromPulse(t);
}

// 後ろの距離センサを1回測る
float pingBack() { return pingPins(Trig_B, Echo_B); }

// 【2026-12-11 2個方式】FL と FR を交互に、前回の前の計測から FRONT_PING_MS 以上あけて1回だけ測る。
//   測った距離と時刻を残す（which: 0=FL, 1=FR）
void pingFront(unsigned long now) {
  if (now - lastFrontPingMs < FRONT_PING_MS) return;
  lastFrontPingMs = now;
  if (pingNext == 0) { dFL = pingFL(); tFL = now; pingNext = 1; }
  else               { dFR = pingFR(); tFR = now; pingNext = 0; }
}

// 【2026-12-11 2個方式】前の距離センサの値。測っていない・FRONT_STALE_MS より古い・反射なしは 0（無効）
float frontValid(int which) {
  unsigned long t = (which == 0) ? tFL : tFR;
  if (t == 0) return 0;
  if (millis() - t > FRONT_STALE_MS) return 0;
  return (which == 0) ? dFL : dFR;
}

// 【2026-12-11 2個方式】FL・FR のうち有効で近いほうの距離（どちらも無効なら 0）
float frontNear() {
  float a = frontValid(0), b = frontValid(1);
  if (a <= 0) return b;
  if (b <= 0) return a;
  return min(a, b);
}

// 【2026-12-11 2個方式】t0 以降に FL と FR の両方を測り終えたか
bool frontMeasuredSince(unsigned long t0) {
  return (long)(tFL - t0) >= 0 && (long)(tFR - t0) >= 0;
}

// 【2026-12-11 2個方式】2つの円（センサの位置と「距離＋缶の半径」）の交点のうち前にあるほうを
//   缶の中心とする。車体の座標（前が +、右が +）で返す。交点が無ければ false
bool frontTwoCan(float fl, float fr, float &bx, float &by) {
  float r1 = fl + CAN_R_CM, r2 = fr + CAN_R_CM;
  float dx = FR_X_CM - FL_X_CM, dy = FR_Y_CM - FL_Y_CM;
  float d = sqrt(dx * dx + dy * dy);
  if (d < 0.1) return false;
  float a = (d * d + r1 * r1 - r2 * r2) / (2 * d);
  float h2 = r1 * r1 - a * a;
  if (h2 < 0) return false;                 // 2つの円が交わらない（距離の誤差が大きい）
  float h = sqrt(h2);
  float ux = dx / d, uy = dy / d;
  float mx = FL_X_CM + a * ux, my = FL_Y_CM + a * uy;   // 2つのセンサを結ぶ線の上の点
  float x1 = mx - h * uy, y1 = my + h * ux;             // 交点は2つ
  float x2 = mx + h * uy, y2 = my - h * ux;
  bx = (x1 > x2) ? x1 : x2;                 // 前にあるほうを缶の中心にする
  by = (x1 > x2) ? y1 : y2;
  return true;
}

// 【2026-12-11 2個方式】片側だけで測ったときの缶の中心（車体の座標）。取り付けの内側5°を含める
void frontOneCan(int which, float d, float &bx, float &by) {
  float r = d + CAN_R_CM;
  float a = ((which == 0) ? +FRONT_IN_DEG : -FRONT_IN_DEG) * DEG_TO_RAD;
  bx = ((which == 0) ? FL_X_CM : FR_X_CM) + r * cos(a);
  by = ((which == 0) ? FL_Y_CM : FR_Y_CM) + r * sin(a);
}

// 【2026-12-11 2個方式】車体の座標（前が +、右が +）を地図の座標にする
void bodyToMap(float bx, float by, float &mx, float &my) {
  float s = sin(ph * DEG_TO_RAD), c = cos(ph * DEG_TO_RAD);
  mx = px + bx * s + by * c;
  my = py - bx * c + by * s;
}

// 【2026-12-11 2個方式】黒を踏んだとき、すぐ前に物（缶）があるかを1回だけ測って確かめる。
//   FL・FR のうち最後に測っていないほうを測る（33ms の決まりを守る）。
//   33ms たっていなければ測らずに -1 を返す（次のループで測る）
float frontProbeAhead(unsigned long now) {
  if (now - lastFrontPingMs < FRONT_PING_MS) return -1;
  lastFrontPingMs = now;
  if (tFL <= tFR) { dFL = pingFL(); tFL = now; pingNext = 1; }
  else            { dFR = pingFR(); tFR = now; pingNext = 0; }
  return frontNear();
}

// サーボの角度（後ろだけ）。theta は正面からの角度（上から見て時計回りが正）
void servoWrite(int theta) {
  int a = constrain(SERVO_CENTER_B + SERVO_DIR_B * theta, 0, 180);
  servoB.write(a);
}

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
//  【2026-12-11 2個方式】前のサーボを外したので、首振りは後ろだけ
//==================================================================
void scanStart(int halfDeg, int step, unsigned long now) {
  scFrom = -halfDeg;
  scStep = step;
  scN = 2 * halfDeg / step + 1;
  if (scN > 9) scN = 9;
  scIdx = 0;
  servoWrite(scFrom);
  scUntil = now + halfDeg * SERVO_MS_PER_DEG + 40;   // 正面から端まで動く時間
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

void updateScanner(unsigned long now) {
  switch (sc) {
    case SC_MOVE_WAIT:
      if (!timeUp(now, scUntil) || now - lastPingMs < SONAR_GAP_MS) break;
      scD[scIdx] = pingBack();
      scIdx++;
      if (scIdx < scN) {
        servoWrite(scanAngle(scIdx));
        scUntil = now + SERVO_STEP_MS;
      } else {
        servoWrite(0);                               // 正面に戻す
        scUntil = now + abs(scanAngle(scN - 1)) * SERVO_MS_PER_DEG + 40;
        sc = SC_RETURN_WAIT;
      }
      break;
    case SC_RETURN_WAIT:
      if (timeUp(now, scUntil)) sc = SC_DONE;
      break;
  }
}

// 後ろの首振りで測った角度と距離から、缶の中心の位置（地図上）を出す
void canPosFromBackScan(float thetaDeg, float d, float &cx, float &cy) {
  float sx = px - SONAR_OFFSET_B_CM * sin(ph * DEG_TO_RAD);   // 【Rev.1.2】後ろは 10.3
  float sy = py + SONAR_OFFSET_B_CM * cos(ph * DEG_TO_RAD);
  float b = (ph + 180 + thetaDeg) * DEG_TO_RAD;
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
float alignAngle(int side, float thetaDeg, float d) {   // 【Rev.1.2】side を足して前後別の a にした
  float r = d + CAN_R_CM, t = thetaDeg * DEG_TO_RAD;
  return atan2(r * sin(t), sonarOffset(side) + r * cos(t)) * RAD_TO_DEG;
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
  else setState(M_FRONT_CHECK, now);
}

void enterComplete(unsigned long now, const __FlashStringHelper* why) {
  Serial.print(F("# complete can ")); Serial.print(grabbing + 1);
  Serial.print(F(" d=")); Serial.print(apLastD, 1);
  Serial.print(F(" by ")); Serial.println(why);
  setState(M_COMPLETE, now);
}

// 境界の判定（最優先）。true を返したら境界を踏んだので戻る動きに入った
bool checkBoundary(unsigned long now) {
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
  // 【2026-12-11 2個方式】前の距離センサは2個なので、FL・FR のうち測っていないほうを1回測って見る。
  //   33ms の決まりでまだ測れないとき（-1）は、次のループで測り直す
  if (side > 0 && blackCount(side) == BOUNDARY_CONFIRM) {
    float d = frontProbeAhead(now);
    if (d < 0) return false;
    if (d > 0 && d <= BOUNDARY_SONAR_CM) {
      Serial.println(F("# black but can ahead -> circle"));
      motionAbort(now);
      setState(M_FRONT_CHECK, now);
      return true;
    }
  }
  Serial.println(F("# BOUNDARY"));
  motionAbort(now);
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
      if (now - msEnter >= START_DELAY_MS) {
        px = START_X; py = START_Y; ph = START_H;   // スタート位置（班共有資料）【Rev.0.2】定数にした
        target = 0;                  // 1番の缶はまっすぐ前
        setState(M_FACE, now);
      }
      break;

    case M_GOTO_TURN: {              // 経由点のほうへ向く（前進と後退で回る角度が小さいほう）
      if (entry) {
        float b = bearingTo(WP_X[target], WP_Y[target]);
        if (distTo(WP_X[target], WP_Y[target]) < 3) { setState(M_FACE, now); break; }
        float e = wrap180(b - ph);
        if (fabs(e) <= 90) { moveDir = +1; motionTurnTo(b, now); }
        else               { moveDir = -1; motionTurnTo(b + 180, now); }
      } else if (motionDone()) {
        setState(M_GOTO_DRIVE, now);
      }
      break;
    }

    case M_GOTO_DRIVE:
      if (entry) {
        motionDrive(distTo(WP_X[target], WP_Y[target]), moveDir,
                    moveDir > 0 ? PWM_CRUISE : PWM_BACK, now);
      } else if (motionDone()) {
        setState(M_FACE, now);
      }
      break;

    case M_FACE:                     // 次の缶のほうを向く
      if (entry) {
        motionTurnTo(bearingTo(CAN_X[target], CAN_Y[target]), now);
      } else if (motionDone()) {
        if (ENABLE_REAR_GRAB && lastCan >= 0 && !rearSkip) setState(M_REAR_SCAN, now);
        else setState(M_FRONT_CHECK, now);
      }
      break;

    case M_REAR_SCAN:                // 真後ろ±20°に近い缶があるか
      if (entry) { scanStart(REAR_SCAN_DEG, SCAN_STEP_DEG, now); break; }
      if (sc != SC_DONE) break;
      sc = SC_IDLE;
      {
        int found = -1;
        for (int i = 0; i < scN; i++) {
          float d = scD[i];
          if (d <= 0 || d > REAR_GRAB_CM) continue;
          float cx, cy;
          canPosFromBackScan(scanAngle(i), d, cx, cy);
          int idx = matchCan(cx, cy);
          if (idx < 0 || idx == lastCan) continue;   // 直前に取った缶は除く
          if (found < 0 || d < bestD) { found = idx; bestD = d; bestTheta = scanCenter(i); }  // 【Rev.0.2】
        }
        if (found >= 0) {
          grabbing = found;
          leadSide = -1;
          bestTurn = alignAngle(-1, bestTheta, bestD);   // 【2026-12-11 2個方式】回る角はここで決める（後ろの首振り）【Rev.1.2 side】
          setState(M_ALIGN, now);
        } else {
          setState(M_FRONT_CHECK, now);
        }
      }
      break;

    // 【2026-12-11 2個方式】止まったまま FL と FR を1回ずつ測る（首振りはやめた）。
    //   両方見えれば2つの円の交点から缶の方向を出し、8°を超えるずれのときだけ ALIGN で回る。
    //   片方だけ見えれば、その側へ10°回って測り直す（3回まで）。どちらも見えなければ FRONT_WIDE へ
    case M_FRONT_CHECK: {
      if (entry) {
        stopMotors(now);
        fcRetry = 0;
        fcPhase = 0;
        fcMeasuredFrom = now;
        break;
      }
      if (fcPhase == 1) {                 // 片側へ回り終わるのを待って、測り直す
        if (motionDone()) { fcPhase = 0; fcMeasuredFrom = now; }
        break;
      }
      if (!frontMeasuredSince(fcMeasuredFrom)) break;
      {
        // 100ms より古い値は無効（測り直した直後なので、ふつうは新しい）
        float fl = frontValid(0), fr = frontValid(1);   // 0 は見えていない
        bool vL = (fl > 0) && (fl <= FRONT_MAX_CM);
        bool vR = (fr > 0) && (fr <= FRONT_MAX_CM);
        bool got = false;
        float bx = 0, by = 0;
        if (vL && vR) {
          got = frontTwoCan(fl, fr, bx, by);
          if (!got) { frontOneCan(0, fl, bx, by); got = true; }  // 円が交わらないときは1個で代用
        } else if (vL) { frontOneCan(0, fl, bx, by); got = true; }
        else if (vR) { frontOneCan(1, fr, bx, by); got = true; }

        if (got && (vL != vR) && fcRetry < FRONT_RETRY_MAX) {
          // 片方だけ見えている: その側へ回って測り直す（左が見えたら左へ）
          fcRetry++;
          motionTurnTo(ph + (vL ? -1 : +1) * FRONT_RETRY_DEG, now);
          fcPhase = 1;
          break;
        }
        if (got) {
          float mx, my;
          bodyToMap(bx, by, mx, my);
          int idx = matchCan(mx, my);                  // 地図の缶と照合する（得点と完了時の直しに使う）
          grabbing = (idx >= 0) ? idx : target;
          leadSide = +1;
          bestTurn = atan2(by, bx) * RAD_TO_DEG;       // 車体から見た缶の向き（右回りが +）
          bestD = (vL && vR) ? min(fl, fr) : (vL ? fl : fr);
          if (fabs(bestTurn) > FRONT_ALIGN_DEG) setState(M_ALIGN, now);
          else setState(M_APPROACH, now);
        } else {
          setState(M_FRONT_WIDE, now);                 // どちらも見えない
        }
      }
      break;
    }

    // 【2026-12-11 2個方式】保険: 車体ごと −45°〜+45° を15°ずつ回りながら測り、
    //   いちばん近い缶の向きを選ぶ。見つからなければ今と同じく飛ばす
    case M_FRONT_WIDE: {
      if (entry) {
        stopMotors(now);
        wideBaseH = ph;
        wideStep = 0;
        wideFound = false;
        wideBestD = 0;
        wideBestH = 0;
        wideBestCan = -1;
        wideMeasuredFrom = now;
        wideSettled = false;
        motionTurnTo(ph - FRONT_WIDE_DEG, now);
        break;
      }
      if (!motionDone()) break;                         // まだ回っている
      if (!wideSettled) {                               // 止まってから測った値だけを使う
        wideSettled = true;
        wideMeasuredFrom = now;
        break;
      }
      if (!frontMeasuredSince(wideMeasuredFrom)) break; // 止まった向きで測り終えるまで待つ
      {
        float fl = frontValid(0), fr = frontValid(1);
        bool vL = (fl > 0) && (fl <= FRONT_MAX_CM);
        bool vR = (fr > 0) && (fr <= FRONT_MAX_CM);
        bool got = false;
        float bx = 0, by = 0;
        if (vL && vR) {
          got = frontTwoCan(fl, fr, bx, by);
          if (!got) { frontOneCan(0, fl, bx, by); got = true; }
        } else if (vL) { frontOneCan(0, fl, bx, by); got = true; }
        else if (vR) { frontOneCan(1, fr, bx, by); got = true; }
        if (got) {
          float mx, my;
          bodyToMap(bx, by, mx, my);
          int idx = matchCan(mx, my);
          float dn = distTo(mx, my);
          // 場外の物を拾わないよう、地図と合う缶だけにする。すぐ近く（WIDE_NEAR_CM 以内）の物は缶とみなす
          if ((idx >= 0 || dn <= WIDE_NEAR_CM) && idx != lastCan && (!wideFound || dn < wideBestD)) {
            wideFound = true;
            wideBestD = dn;
            // 向きは地図の向き（絶対）で残す。決めるときには車体の向きが変わっているため
            wideBestH = wrap360(ph + atan2(by, bx) * RAD_TO_DEG);
            wideBestCan = (idx >= 0) ? (int8_t)idx : (int8_t)target;
          }
        }
        int nStep = (int)(2 * FRONT_WIDE_DEG / FRONT_WIDE_STEP_DEG);
        if (wideStep >= nStep) {
          if (wideFound) {
            grabbing = wideBestCan;
            leadSide = +1;
            bestTurn = wrap180(wideBestH - ph);   // いまの車体の向きから見た回る角
            bestD = wideBestD;
            setState(M_ALIGN, now);
          } else {
            skipTarget(now);
          }
          break;
        }
        wideStep++;
        motionTurnTo(wideBaseH - FRONT_WIDE_DEG + wideStep * FRONT_WIDE_STEP_DEG, now);
        wideMeasuredFrom = now;
        wideSettled = false;
      }
      break;
    }

    case M_ALIGN:                    // 測った方向へ向きを合わせる
      if (entry) {
        motionTurnTo(ph + bestTurn, now);   // 【2026-12-11 2個方式】回る角は測ったときに決めてある
      } else if (motionDone()) {
        setState(M_APPROACH, now);
      }
      break;

    case M_APPROACH: {               // 先頭側の距離センサを見ながら寄る
      if (entry) {
        apMiss = 0;
        apLastD = bestD;
        apClose = (bestD <= CLOSE_CM);
        apCloseSince = now;
        apLastPing = 0;
        apSeen = 0;
        apByCircle = false;            // 【Rev.0.2】
      }
      unsigned long limit = (leadSide > 0) ? APPROACH_TIMEOUT_MS : REAR_TIMEOUT_MS;
      if (now - msEnter > limit) { Serial.println(F("# approach timeout")); approachFailed(now); break; }

      bool circle = blackCount(leadSide) >= CIRCLE_CONFIRM;
      // 完了: 先頭側のフォトセンサが円 かつ 距離が DONE_CM 以内（班共有資料）
      // 【2026-12-11 2個方式】前で取るときは FL・FR の近いほうで見る。どの道で完了したかをシリアルに出す
      float near = (leadSide > 0) ? frontNear() : apLastD;
      if (circle && (apClose || (near > 0 && near <= DONE_CM))) {
        stopMotors(now); apByCircle = true;
        enterComplete(now, apClose ? F("photo+apClose") : F("photo+near"));
        break;
      }
      // 【Rev.1.2】円を踏むまで待たず、先頭が円の内側に入ったら止まる（缶に当てないため。理由は STOP_CM の説明）
      if (near > 0 && near <= STOP_CM) {
        stopMotors(now); apByCircle = false; enterComplete(now, F("near"));
        break;
      }

      if (leadSide < 0) {
        // 後ろで取る: 今までどおり、後ろの距離センサを SONAR_APPROACH_MS ごとに測る
        if (now - apLastPing < SONAR_APPROACH_MS || now - lastPingMs < SONAR_GAP_MS) break;
        apLastPing = now;
        float d = pingBack();
        bool valid = (d > 0) && (d <= apLastD + JUMP_CM);
        if (valid && d <= GUARD_CM) {           // 円が見えないまま缶に当たりそうなとき
          apLastD = d; stopMotors(now); enterComplete(now, F("guard")); break;
        }
        if (apClose && !valid) {                // 近すぎて測れない。遅い速さで少しだけ寄る
          if (now - apCloseSince > CLOSE_CREEP_MS) { stopMotors(now); enterComplete(now, F("creep")); break; }
          setMotors(-PWM_MIN, -PWM_MIN);
          break;
        }
        if (!valid) {
          if (++apMiss >= APPROACH_MISS_MAX) { Serial.println(F("# lost")); approachFailed(now); }
          break;
        }
        apMiss = 0;
        apLastD = d;
        if (d <= CLOSE_CM && !apClose) { apClose = true; apCloseSince = now; }
        int p = (d - DONE_CM > SLOW_ZONE_CM) ? PWM_BACK : PWM_SLOW;
        setMotors(-p, -p);
        break;
      }

      // 【2026-12-11 2個方式】前で取る: 新しい値が入るたびに、左右の差で向きを直しながら進む
      unsigned long newest = (tFL > tFR) ? tFL : tFR;
      // 入った直後は、ALIGN の前に測った古い値が片方だけ残っているので、
      // この状態に入ってから両方を測り終えるまで待つ
      if (newest == apSeen || !frontMeasuredSince(msEnter)) break;
      apSeen = newest;
      float fl = frontValid(0), fr = frontValid(1);
      bool vL = fl > 0, vR = fr > 0;

      if (!vL && !vR) {                            // 両方見えない
        if (apClose) {                             // 近すぎて測れない。遅い速さで少しだけ寄る
          if (now - apCloseSince > CLOSE_CREEP_MS) { stopMotors(now); enterComplete(now, F("creep")); break; }
          setMotors(PWM_MIN, PWM_MIN);
          break;
        }
        if (++apMiss >= APPROACH_MISS_MAX) { Serial.println(F("# lost")); approachFailed(now); }
        break;
      }
      apMiss = 0;
      float d = (vL && vR) ? min(fl, fr) : (vL ? fl : fr);
      if (d <= GUARD_CM) {                         // 円が見えないまま缶に当たりそうなとき
        apLastD = d; stopMotors(now); enterComplete(now, F("guard")); break;
      }
      apLastD = d;
      if (d <= CLOSE_CM && !apClose) { apClose = true; apCloseSince = now; }
      if (apClose) {                               // 近くなったら向きの直しをやめて、まっすぐ惰性で寄る
        setMotors(PWM_MIN, PWM_MIN);               // 【Rev.1.2】止まる直前は PWM_SLOW → PWM_MIN に落として、
        break;                                     //   ブレーキが効くまでに進む距離を短くする
      }
      int base = (d - DONE_CM > SLOW_ZONE_CM) ? PWM_CRUISE : PWM_SLOW;
      int l = base, r = base;
      if (vL && vR) {
        // 左が近い（缶が左）と diff が正になり、左を遅くして左へ曲がる
        int diff = constrain((int)(KP_STEER * (fr - fl)), -STEER_MAX, STEER_MAX);
        l = base - diff;
        r = base + diff;
      } else {
        // 片方だけ見えている: その側へ STEER_MAX/2 で曲がる
        int diff = STEER_MAX / 2;
        if (vL) { l = base - diff; r = base + diff; }
        else    { l = base + diff; r = base - diff; }
      }
      if (l < PWM_MIN) l = PWM_MIN;                // 左右とも PWM_MIN 未満にしない
      if (r < PWM_MIN) r = PWM_MIN;
      setMotors(l, r);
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
        // 【2026-12-11 2個方式】前で止まったときは、FL・FR の両方が使えれば2つの円の交点から、
        //   片方だけならそのセンサの位置と向き（内側5°）から、缶の中心を出す
        float hs, r, mx = 0, my = 0;
        bool got = false;
        if (leadSide > 0) {
          float fl = frontValid(0), fr = frontValid(1);
          float bx = 0, by = 0;
          if (fl > 0 && fr > 0 && frontTwoCan(fl, fr, bx, by)) got = true;
          else if (fl > 0) { frontOneCan(0, fl, bx, by); got = true; }
          else if (fr > 0) { frontOneCan(1, fr, bx, by); got = true; }
          if (got) {
            bodyToMap(bx, by, mx, my);
            hs = bearingTo(mx, my);       // 回転の中心から見た缶の中心の向き
            r = distTo(mx, my);
          }
        }
        if (!got) {
          hs = wrap360(ph + (leadSide > 0 ? 0 : 180));                    // 先頭側が向いている向き
          r = apByCircle ? PHOTO_OFFSET_CM + CIRCLE_R_CM - 1.0
                         : sonarOffset(leadSide) + ((apLastD > 0) ? apLastD : DONE_CM) + CAN_R_CM;   // 【Rev.1.2】前後別
          mx = px + r * sin(hs * DEG_TO_RAD);
          my = py - r * cos(hs * DEG_TO_RAD);
        }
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
        Serial.print(F("# score=")); Serial.print(score);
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
          retries = 0;
          escapes = 0;               // 【Rev.0.2】
          rearSkip = false;
        }                            // 後ろで取った: 同じ経由点に戻って前の缶を取る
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

void runSensorMode(unsigned long now) {
  // 【2026-12-11 2個方式】FL → FR → 後ろ の順に交互に測る
  static uint8_t step = 0;
  if (now - lastPingMs >= 30) {
    if (step == 0) { dFL = pingFL(); tFL = now; }
    else if (step == 1) { dFR = pingFR(); tFR = now; }
    else { dB = pingBack(); }
    step = (step + 1) % 3;
  }
  if (now - lastPrintMs >= PRINT_MS) {
    lastPrintMs = now;
    Serial.print(F("PF1:")); Serial.print(pf1);
    Serial.print(F(" PF2:")); Serial.print(pf2);
    Serial.print(F(" PB1:")); Serial.print(pb1);
    Serial.print(F(" PB2:")); Serial.print(pb2);
    Serial.print(F(" dFL:")); Serial.print(dFL, 1);
    Serial.print(F(" dFR:")); Serial.print(dFR, 1);
    Serial.print(F(" dB:")); Serial.println(dB, 1);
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

  // 【Rev.1.1】JP1 短絡のため STBY は操作しない。D3 を LOW にすると Vcc とぶつかる
  // pinMode(STBY, OUTPUT);
  // digitalWrite(STBY, LOW);
  pinMode(M1_PWM, OUTPUT); pinMode(M1_IN1, OUTPUT); pinMode(M1_IN2, OUTPUT);
  pinMode(M2_PWM, OUTPUT); pinMode(M2_IN1, OUTPUT); pinMode(M2_IN2, OUTPUT);
  writeMotors();                 // ブレーキ
  pinMode(Trig_F, OUTPUT); digitalWrite(Trig_F, LOW);
  pinMode(Echo_F, INPUT);
  pinMode(FR_pin, INPUT);        // 【2026-12-11 2個方式】FR は Trig と Echo の1本兼用（測るときだけ出力にする）
  pinMode(Trig_B, OUTPUT); digitalWrite(Trig_B, LOW);
  pinMode(Echo_B, INPUT);
  pinMode(PF1_pin, INPUT); pinMode(PF2_pin, INPUT);
  pinMode(PB1_pin, INPUT); pinMode(PB2_pin, INPUT);
  pinMode(ALARM_pin, OUTPUT); digitalWrite(ALARM_pin, LOW);

  // 【2026-12-11 2個方式】サーボは後ろだけ（前のサーボは外した）
  servoB.attach(SERVO_B_pin, 800, 2200);   // パルス幅は sketch6 Rev.4 と同じ
  servoWrite(0);
  delay(400);

  Serial.print(F("robot_two_front start MODE="));
  Serial.println(MODE);

  // if (MODE != MODE_SENSOR) digitalWrite(STBY, HIGH);   // 【Rev.1.1】JP1 短絡のため不要

  unsigned long now = millis();
  lastOdoMs = lastMotorMs = lastLoopMs = calT = now;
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
    if (sc != SC_IDLE) { servoWrite(0); sc = SC_IDLE; }
    setState(M_RECOVER, now);
  }

  readPhotos(now);

  switch (MODE) {
    case MODE_SENSOR:       runSensorMode(now); break;
    case MODE_CAL_STRAIGHT: runCalStraight(now); break;
    case MODE_CAL_TURN:     runCalTurn(now); break;
    default:
      // 【2026-12-11 2個方式】前の2個は、前の缶を見る状態のときだけ33msごとに交互に測る
      if (ms == M_FRONT_CHECK || ms == M_FRONT_WIDE || (ms == M_APPROACH && leadSide > 0)) pingFront(now);
      updateScanner(now);
      updateMission(now);
      if (now - lastPrintMs >= PRINT_MS) {
        lastPrintMs = now;
        Serial.print(STATE_NAME[ms]); Serial.print(' ');
        Serial.print(px, 0); Serial.print(','); Serial.print(py, 0); Serial.print(',');
        Serial.print(ph, 0); Serial.print(F(" P:"));
        Serial.print(pf1); Serial.print(pf2); Serial.print(pb1); Serial.print(pb2);
        Serial.print(F(" s=")); Serial.println(score);
      }
      break;
  }
  updateMotion(now);
  updateMotors(now);
}
