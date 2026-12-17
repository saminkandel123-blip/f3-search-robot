#include "Arduino.h"
#include "avr/io.h"
#include "Servo.h"
//==================================================================
//  探索ロボット F3班 本番用プログラム
//  作戦04: ポケット往復（1周して12個そろえたあと、11番と12番の間で前後に動いて交互に取る）
//  Arduino UNO
//  【2026.12.17 缶基準】firmware/strategy_04_pocket（地図基準の版）から作った缶基準版。
//   地図は「次の缶はだいたいこの辺」の目安にだけ使い、目標は毎回測った缶で決める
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
//  2026.12.16  Rev.0.7  2026-12-16 に測った値と、その日の練習用フィールドの寸法を定数に入れた（下の【Rev.0.7】の箇所）。
//               ピン・モータの論理・サーボの値は Rev.0.6 のまま変えていない
//   ・速さの表 SPEED_CMS を実測にした（PWM100→18.3、150→28.3、200→36.7cm/s。230 の 41.7 は外挿【計算】）
//     実効トレッド TRACK_CM を 12.0 → 10.8 にした（p150 の 28.3cm/s と 300°/s から 2v/ω【計算】）
//   ・距離センサの位置を前後別にした（SONAR_OFFSET_F_CM 11.5 / SONAR_OFFSET_B_CM 10.3）。
//     缶までの距離から缶の位置を出す式と、完了時の位置の直し方で、先頭側に合わせて使い分ける
//   ・フォトセンサの位置 PHOTO_OFFSET_CM を 10.5 → 13.3 にした（全長 23 → 29.5cm になったため）
//   ・缶の座標・経由点・スタート位置を実測にした（白い面 170.5×80、スタート (85.3, 40)）
//  2026.12.16  Rev.0.1（作戦04）robot_main Rev.0.7 から作成。サーボ・INVERT・モータの論理は変えていない
//   ・フォトセンサのピンを前後入れ替えた（実機で前の距離センサ側が D8・D7 だった。PF1_pin の所）
//   ・1周目の経由点を、実測フィールド（缶が枠から1.5〜3cm）に合わせて作り直した。辺の途中の缶は
//     枠の内側へまっすぐ26cm、角の缶は対角45°・27cmから寄る（下の【2026.12.16 経由点】）
//   ・12個そろったあとは、11番（後ろ）と12番（前）の間で向きを変えずに前後へ往復する状態を足した
//     （M_POCKET_*。下の【2026.12.16 ポケット往復】）。12番は1周目では取らず、ポケットの最初に前で取る
//   ・完了は1周目もポケットも「フォトセンサの円 AND 距離センサ」だけ（実施要項 p1）。最後の約7cm は
//     PWM_MIN で短く押してはブレーキで止まり、写真を確かめる（小刻み押し）。角の缶は近くで細かく測り直す
//   ・推定の車輪の速さに1次遅れを入れ、旋回と直進は止めたあとの惰性を見込んで先に止める。
//     旋回のあと向きが外れていたら回り直す（下の【2026.12.16 作戦04】）
//  2026.12.16  Rev.0.2（作戦04）原因分析用のログを足した（【2026.12.16 ログ】の箇所）。動きは変えていない
//   ・1行1レコード（H/T/E/W/P/F、2列目は millis）。出来事（E）は番号で出す（表は EV_* と
//     firmware/diag/log_decode.py）。ポケット往復の間は T を 20ms ごと、それ以外は 50ms ごと
//   ・ログを出すときはシリアルを 500000bps にした（115200 では送信待ちでウォッチドッグに落ちた）
//   ・LOG_VERBOSE=false か MODE_SENSOR のときは、今までの出力だけ（115200bps）
//  2026.12.17  Rev.0.3（作戦04）缶基準: strategy_04_pocket Rev.0.2 から作った缶基準版【2026.12.17 缶基準】
//   （firmware/strategy_04_pocket は地図基準の版としてそのまま残す）
//   ・地図（CAN_X/CAN_Y、WP_X/WP_Y、ポケットの座標）は「次の缶はだいたいこの辺」の目安にだけ使う
//   ・どの缶を取ったかは狙っていた target（数え）で決める。地図の12個から選び直す処理はしない
//   ・完了のたびに「取った缶（grabbing）が地図の座標に来る」ように推定位置を置き直す。これは地図を
//     測った缶に合わせて局所的に平行移動するのと同じで、以後の目標は地図の座標（CAN/WP）のままでよい
//   ・向きは「前の缶→今の缶の向き（今の枠）と地図の同じ2缶の向きの差」を HEAD_FIX_GAIN 倍だけ戻す
//     （地図の缶への方向へ寄せる方式と sim で比べて良いほうを採用）
//   ・首振りは、予定の位置（地図。首振りで測った位置に置き換わる）から WIN_CM 以内の物だけを候補にする
//   ・ポケット往復: 11番・12番の予定の位置（pkX/pkY）から往復の線（pocketH・pocketLat）と位置の上限を決める。
//     入ったあとの位置は、前後2つの距離から2円の交点で出す（pocketFix2。pk と今の向き ph で解く）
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
//     【2026.12.16 ログ】ログを出すとき（LOG_ON）は 500000bps（下の SERIAL_BAUD）
//
//  座標（docs/FIELD.md と同じ）
//   白い面（黒いテープの内側）の左上の角が原点、x は右向き 0〜170.5cm、y は下向き 0〜80cm。
//   向きは上が 0°、右が 90°、時計回りが正。スタートは (85.3,40.0) で 90° を向く【計算】。
//   【要確認】当日のスタート位置と向きは競技開始前に指定される（実施要項 p.4）。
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

const uint8_t MODE = MODE_RUN;   // 【2026.12.16 ログ】ログを取りながら走らせるため MODE_SENSOR → MODE_RUN

// 【2026.12.16 ログ】原因分析用のログ（下の「解析用のログ」の節）を出すか。false にすると今までの出力だけ。
//   MODE_SENSOR のときは出さない（センサの表示と photo_watch.py をそのまま使うため）
const bool LOG_VERBOSE = true;
const bool LOG_ON = LOG_VERBOSE && MODE != MODE_SENSOR;
// 【2026.12.16 ログ】ログを出すときは 500000bps（16MHz で誤差 0%）。115200 では1ループで出来事が
//   7行ほど重なると送信待ちで 50ms を超え、ウォッチドッグで M_RECOVER に落ちた（シミュレーター）
const unsigned long SERIAL_BAUD = LOG_ON ? 500000UL : 115200UL;
const unsigned long LOG_T_POCKET_MS = 20;   // 【2026.12.16 ログ】T 行の周期（ポケット往復の間）
const unsigned long LOG_T_MS        = 50;   // 【2026.12.16 ログ】T 行の周期（それ以外）

// 後ろで取る動きを使うか。班共有資料の進め方どおり、前で取れるのを確かめてから true にする
const bool ENABLE_REAR_GRAB = false;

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
// 【2026.12.16 作戦04】車輪の速さは指令どおりにすぐ変わらない。推定にも1次遅れを入れる。
//   遅れを入れないと、止めたあとの惰性（旋回では数度）が推定に入らず、ポケットのような狭い所で
//   向きが 6° ずれた（シミュレーターの左右差 1.5% の回）。値はシミュレーターと同じ【仮】
//   （sim/config/default.yaml の motor_tau_ms・brake_tau_ms）。
//   【要確認】8b では 1000ms 走らせると表の速さより約0.1秒分短く進んだので、実機は加速の遅れのほうが
//   大きい見込み。MODE_CAL_TURN で回った角度を測って直す
const float WHEEL_TAU_UP_MS   = 40.0;   // 【仮】速くなるときの時定数
const float WHEEL_TAU_DOWN_MS = 60.0;   // 【仮】遅くなる・止まるとき（ブレーキ）の時定数

// 左右の補正（%）。【資料】1mまっすぐ走らせて前進・後退それぞれで決める
const int TRIM_L_FWD = 100, TRIM_R_FWD = 100;
const int TRIM_L_BACK = 100, TRIM_R_BACK = 100;
// 前進の指令で逆に回るモータを true にする（配線とギアボックスの向きしだい）【仮】
const bool INVERT_L = true;   // 【2026.12.16 実測 false→true】IN1=High（前進の指令）で左右とも後ろに回った（test_pulse 8a）
const bool INVERT_R = true;   // 【2026.12.16 実測 false→true】同上

// 速さの表（PWM → cm/s）【2026.12.16 Rev.0.7 実測】8b（MODE_CAL_STRAIGHT）で1mを走らせて測った。
//   230 の 41.7 だけは 150→200 の傾きで伸ばした【計算】。MODE_CAL_STRAIGHT で測り直したら書き換える
const int   SPEED_PWM[] = {90, 100, 150, 200, 230};
const float SPEED_CMS[] = {0.0, 18.3, 28.3, 36.7, 41.7};   // 【2026.12.16 実測 15.0→18.3、24.0→28.3、32.0→36.7】
                                                           // 230 の 41.7 は 150→200 の傾きで伸ばした【計算】
const int   N_SPEED = sizeof(SPEED_PWM) / sizeof(SPEED_PWM[0]);
// 実効トレッド（cm）【2026.12.16 Rev.0.7 計算】10.8。
//   p150 で直進 28.3cm/s・その場旋回 右回り 約300°/s → 2v/ω = 2×28.3÷(300×π/180) = 10.8。
//   タイヤの接地の中心どうしは 9.45cm【実測】だが、旋回では外側が滑るので実効値はそれより広い。
//   左回り（l2000）は要再測定なので、右回りの値だけで決めた。MODE_CAL_TURN で測り直したら
//   TRACK_CM ← TRACK_CM × 360 ÷ 実際の角度 で直す
const float TRACK_CM = 10.8;

// --- 車体と缶の形 ---
// 【2026.12.16 Rev.0.7】距離センサの位置を前後別にした（Rev.0.6 までは前後共通の 9.0）。
//   実測は前 11.5・後ろ 10.3（トランスデューサの面まで）。式の a は先頭側の値を使う（sonarOffset）
const float SONAR_OFFSET_F_CM = 11.5;  // 【2026.12.16 実測 9.0→11.5】回転中心から前の距離センサの面まで
const float SONAR_OFFSET_B_CM = 10.3;  // 【2026.12.16 実測 9.0→10.3】回転中心から後ろの距離センサの面まで
const float PHOTO_OFFSET_CM = 13.3;  // 【2026.12.16 実測 10.5→13.3】回転中心からフォトセンサの窓の中心まで（全長29.5cm）
const float CAN_R_CM        = 3.25;  // 【資料】缶の直径6.5cm
const float CIRCLE_R_CM     = 7.0;   // 【資料】円形シートの半径

// 先頭側（+1: 前、-1: 後ろ）の距離センサの位置（回転中心から先頭方向へ）
float sonarOffset(int side) { return (side > 0) ? SONAR_OFFSET_F_CM : SONAR_OFFSET_B_CM; }

// --- 判定のしきい値 ---
const float DONE_CM        = 8.0;   // 【資料】完了の距離（約8cm、要実測）
const float GUARD_CM       = 3.0;   // 【仮】円が見えなくてもこれより近ければ止まる（缶に当てない保険）
const float CLOSE_CM       = 10.0;  // 【仮】これより近いと超音波が不安定になるので惰性で寄る
const float SLOW_ZONE_CM   = 20.0;  // 【資料】残り20cm以下は寄りの速さ
// 【2026.12.16 Rev.0.7】実測の寸法でも、いちばん遠いのはスタートから1番の缶（169.0−85.3＝83.7cm の中心どうし、
//   センサの面から缶の面まで 83.7−11.5−3.25＝69.0cm）なので、80 のままで足りる（変えない）
const float FRONT_MAX_CM   = 80.0;  // 【資料は25〜70cm】スタートから1番の缶が約70cmなので80にした
const float REAR_GRAB_CM   = 20.0;  // 【資料】後ろの距離センサの読みで約20cm以内なら後ろで取る
const float JUMP_CM        = 15.0;  // 【仮】接近中に前回より急に遠くなったら見失ったとみなす
// 【2026.12.17 缶基準】地図は目安にだけ使い、目標は測った缶で決める。
//   完了のたびに「取った缶が地図の座標に来る」ように推定位置を置き直す（地図を測った缶に合わせて
//   局所的に平行移動するのと同じ）。以後の目標は地図の座標のままでよい
const float HEAD_FIX_GAIN  = 0.5;   // 【仮】向きのずれを1回で戻す割合（0.5 と 1.0 を sim で比べ、0.5 が良かった）
const float HEAD_FIX_MAX   = 8.0;   // 【仮】これより大きい差は測り間違いとみなして向きを直さない（度）
const float WIN_CM         = 15.0;  // 【仮】狭い首振り（±20°・10°刻み）で候補にする、予定の位置からの距離
const float WIN_WIDE_CM    = 20.0;  // 【仮】広い首振り（±80°・20°刻み）で候補にする距離。1方向が粗いので広く取る
const float SAME_CAN_CM    = 10.0;  // 【仮】直前に取った缶の測った位置からこれ以内の物は候補にしない（取り違えの歯止め）
// 【2026.12.16 Rev.0.7】缶が枠の内側の縁から1.5〜3cm しか離れていないので、13cm の輪は枠にかかる。
//   それでもこの値でよい: この判定を使うのは接近中で、距離が SLOW_ZONE_CM(20) 以下のときは手前で
//   「円かもしれない」として先に境界を無視する。そのときフォトセンサは缶の中心から約21cm 離れているので、
//   13cm の輪の外にいる。つまり「枠を円と見誤る」のは 20cm より遠いときだけで、そのときは輪の外
// 【2026.12.16 作戦04】寄るときに缶を中心線からこれだけ左に見る（前だけ）。
//   PF1（中心から左 3.03cm）が缶の真ん前を通るので、円に入るのが缶の中心から
//   13.3＋7.0＝20.3cm になる（ずらさないと PF2 が 18.97cm で先に黒になり、ブレーキの
//   1.2cm と合わせて缶に届く）。これで止まったとき缶の面まで約 0.9cm 残る【計算】
// 【2026.12.16 作戦04】最後の寄りは小刻みに押す。読みが PULSE_NEAR_CM 以下になったら連続で走らず、
//   PWM_MIN で PULSE_PUSH_MS だけ押し、ブレーキをかけて PULSE_SETTLE_MS 待ってから写真を見る。
//   連続で走ると止めるとき約 1.1cm 進み、缶の面まで 1.36cm しかないので 0.2cm まで詰まる。
//   短く押すと押し終わりの速さが約 12cm/s になり、止まるまで約 0.7cm になる【計算】
//   【仮】押す長さ・待ち・回数は実機で測って直す
const float PULSE_NEAR_CM = 7.0;               // 【仮】この読み以下で小刻みに切り替える
const unsigned long PULSE_PUSH_MS = 40;        // 【仮】1回に押す時間
const unsigned long PULSE_SETTLE_MS = 200;     // 【仮】ブレーキ後に止まるまで待つ（写真はそのあと読む）
const uint8_t PULSE_MAX = 15;                  // 【仮】押す回数の上限。超えたら完了せず測り直す
// 【2026.12.16 作戦04】角の缶（2・6・8番）だけ、寄る途中で近くで細かく測り直す。
//   缶が両方の枠から3cmしかなく、向きが対角から数度ずれると車体の角が枠に出るため。
//   読みが CORNER_RESCAN_CM 以下になったら止まり、前の首を ±15°・5°刻みで振って缶の向きを測り、
//   その向きへ寄り直す（近いので首振りの角度の誤差が横ずれになりにくい）。缶ごとに1回
const float CORNER_RESCAN_CM = 18.0;     // 【仮】ここまで寄ったら細かく測り直す
const int   CORNER_SCAN_DEG  = 15;       // 【仮】±15°（5°刻みで7方向。scD[9] に入る）
const int   CORNER_SCAN_STEP = 5;        // 【仮】1方向の刻み   // 【要確認】横ずれ寄りは 3.03 で試したが、1周目が安定しなかったので 0 に戻した
const float CIRCLE_IGNORE_CM = CIRCLE_R_CM + 6.0;  // 【仮】フォトセンサが缶の中心からこれ以内なら黒は円とみなす
// 【2026.12.16 Rev.0.7】缶が枠から1.5〜3cmなので、この確認（黒のすぐ先に物があるか）は
//   主に「缶のすぐ横の枠」で働く。缶に当たる手前で止まる 8cm より大きいので、15 のままでよい
const float BOUNDARY_SONAR_CM = 15.0; // 【Rev.0.2】【仮】黒を踏んだとき先頭側でこれより近くに物があれば円とみなす
const float FAR_CM         = 35.0;  // 【Rev.0.2】【仮】これより遠い缶は、いったん RESCAN_CM まで寄ってから測り直す
const float RESCAN_CM      = 25.0;  // 【Rev.0.2】【仮】
const float SCAN_SAME_CM   = 1.5;   // 【Rev.0.2】【仮】首振りでいちばん近い距離からこの差以内なら同じ缶とみなす
// 【2026.12.16 Rev.0.7】全長が 23 → 29.5cm になったことの確認。完了の位置は前で取るとき回転中心から
//   11.5＋8＋3.25＝22.75cm（缶の中心まで）、後ろで取るとき 10.3＋8＋3.25＝21.55cm。10cm 下がっても
//   32.75cm 以下で、経由点（枠から20.6cm以上）へ戻る動きに収まる。8cm 戻っても先頭のフォトセンサは
//   13.3＋8＝21.3cm 枠から離れる（車体の角の半径 16.1cm より広い）ので、そのまま使う
const float BACKOFF_CM     = 10.0;  // 【資料】完了後に下がる距離
const float ESCAPE_CM      = 8.0;   // 【仮】境界を踏んだときに戻る距離
const float MAX_SONAR_CM   = 100.0; // 【手引き】100cmで打ち切り
const unsigned long SONAR_TIMEOUT_US = 6500;  // 100cm×58.5us + 送信までの遅れ分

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
const unsigned long SETTLE_MS       = 80;    // 【仮】止まってから次の動きまで
const unsigned long TURN_TIMEOUT_MS  = 4000; // 【仮】
const unsigned long DRIVE_TIMEOUT_MS = 8000; // 【仮】
const unsigned long LOOP_WATCHDOG_MS = 50;   // 【資料】1ループが50msを超えたら止めてやり直す
const unsigned long PRINT_MS        = 200;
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
// 【2026.12.16 Rev.0.7 実測】白い面（170.5×80）の中央 (85.3, 40)。向きは 90°（右）
const float START_X = 85.3, START_Y = 40, START_H = 90;

const float CAL_DIST_CM = 100.0;  // 【資料】1mまっすぐ走らせる
const int   CAL_PWM     = 200;

//------------------------------------------------------------------
//  地図【2026.12.16 Rev.0.7 実測】docs/FIELD.md「実測から求めた缶の座標」
//  白い面（黒い枠の内側）は 170.5×80cm。原点はその左上の角。
//  缶は枠の内側の縁から 1.5cm（長辺の途中・短辺の中央）または 3cm（角）。
//  経由点【2026.12.16 作戦04 で作り直した】:
//   辺の途中の缶（1・3・4・5・7・9・10・11番）は、枠の内側へまっすぐ26cmの点から寄る。
//     こうすると車体の前端が缶から 7.25cm・枠から 8.75cm になり、45°で寄るより角が縁に近づかない
//     （12/16 の測定値では、45°で寄ると7番と9番で完了のあと車体の角が白い面を0.05cm越えた）
//   角の缶（2・6・8・12番）は、内側への斜め45°・27cm（3cm しか余白がないので車体を斜めにする）
//   斜めの成分は 27÷√2＝19.1cm。角の缶の経由点は、缶から (−19.1,−19.1) か (+19.1,−19.1) など
//  配列の添字 0〜11 が缶の番号 1〜12
//------------------------------------------------------------------
const float CAN_X[12] = {169.0, 167.5, 126.4,  85.3,  44.1,   3.0,   1.5,   3.0,  44.1,  85.3, 126.4, 167.5};
const float CAN_Y[12] = { 40.0,  77.0,  78.5,  78.5,  78.5,  77.0,  40.0,   3.0,   1.5,   1.5,   1.5,   3.0};
const float WP_X[12]  = {143.0, 148.4, 126.4,  85.3,  44.1,  22.1,  27.5,  22.1,  44.1,  85.3, 126.4, 148.4};
const float WP_Y[12]  = { 40.0,  57.9,  52.5,  52.5,  52.5,  57.9,  40.0,  22.1,  27.5,  27.5,  27.5,  22.1};

//------------------------------------------------------------------
//  作戦04 ポケット往復（12個そろったあと、11番と12番の間で前後に動く）
//  【2026.12.17 缶基準】往復の寸法は、下の PK_* のように「測った缶から何cm」で持つ（pkX/pkY）。
//   この下の説明の座標（POCKET_Y 11.5、POCKET_X 141.5、POCKET_X_F_MAX 152.5 など）は、
//   地図どおりのときの値として残す（定数は PK_* に置き換えた）。線と向きは2つの缶の測った位置から決める
//  【2026.12.16 ポケット往復】幾何はすべて実測値からの計算【計算】。出どころは docs/FIELD.md の
//  缶の座標（11番 (126.4,1.5)、12番 (167.5,3.0)）と、上の PHOTO_OFFSET_CM 13.3、
//  車体の幅（板 9.2＝中心から4.6、タイヤの外側 5.85）と長さ（前15.0・後ろ14.5）
//
//  向き POCKET_H=90（上のテープと平行、前が12番側）で、車体の中心線を y=POCKET_Y に置くと
//   前のフォトセンサ PF1（中心から左 3.03）の位置は (x+13.3, y-3.03)
//   後ろのフォトセンサ PB1（中心から左 4.10）の位置は (x-13.3, y-4.10)
//  円の半径は 7.0【資料】なので、円に入るのは
//    PF1: (x+13.3-167.5)^2 + (y-3.03-3.0)^2 < 7^2
//    PB1: (x-13.3-126.4)^2 + (y-4.10-1.5)^2 < 7^2
//  y=11.5 のとき PF1 は x が 149.8 以上、PB1 は x が 143.5 以下で黒になる。
//   間の 6.4cm が「どちらも黒でない帯」で、その真ん中は 146.6。
//  往復は、この帯をまたいで、後ろは x≈141.5〜143.5、前は x≈149.8〜152.5 で止まる【計算】。
//  車体の縁（y−4.6＝6.9）は12番の缶の上の端（3.0＋3.25＝6.25）から 0.65cm、11番（4.75）から 2.15cm 離れる
//   ので、前へ行き過ぎても缶の横を通る（行き過ぎの上限 POCKET_X_F_MAX）。
//  タイヤの外側は 11.5−5.85＝5.65cm テープから内側【計算】。
//  【2026.12.16】12.0 から 11.5 に下げた。シミュレーターの左右差 1.5% の回で、推定より 1〜2cm 内側
//   （y≈14）にいて前のフォトセンサが12番の円に届かず、行き過ぎて場外になったため
//
//  【要確認】当初は y=7.0（タイヤの外側がテープから 1.15cm）を想定したが、この車体は
//  中心から角まで 15.7cm あり、y=7.0 では「その場で向きを変える」ことができない（角が白い面の外へ出る）。
//  ポケットへ入るには進入の最後に 90° 近く向きを変える必要があるので、向きを変えても角が
//  白い面（y=0）を越えない高さにした。y≤12.9 なら PF1、y≤12.5 なら PB1 が円に入るので、
//  11.5 なら 1cm ほど内側へずれても往復はできる。y=11.5 で 90°±20° より大きく向きを変えると角が出る
//------------------------------------------------------------------
const uint8_t POCKET_REAR_CAN  = 10;    // 後ろで取る缶（11番、添字10）
const uint8_t POCKET_FRONT_CAN = 11;    // 前で取る缶（12番、添字11）
// 【2026.12.17 缶基準】往復の寸法は「測った缶から何cm」で持つ。地図どおりのときの座標も併記する
const float PK_LAT_R  = 10.0;   // 【計算】POCKET_Y 11.5 − CAN_Y[10] 1.5。後ろの缶から中心線までの横の距離
const float PK_LAT_F  = 8.5;    // 【計算】POCKET_Y 11.5 − CAN_Y[11] 3.0。前の缶から中心線までの横の距離
const float PK_S_BACK = 15.1;   // 【計算】POCKET_X 141.5 − CAN_X[10] 126.4。後ろ側で止まる位置（後ろの缶から）
const float PK_S_FMAX = -16.0;  // 【計算】POCKET_X_F_MAX 152.5 − CAN_X[11] 167.5 から 1cm 手前【仮】。
                                //   交点の位置が2cmずれても角が右の縁を越えないように（円に入る 149.8 より先）
const float PK_S_BMIN = 10.6;   // 【計算】POCKET_X_B_MIN 137.0 − CAN_X[10] 126.4。後ろの行き過ぎ（後ろの缶から）
const float PK_LAT_MIN = -2.5;  // 【計算】POCKET_Y_MIN 9.0 − POCKET_Y 11.5。線よりテープ側へ外れたら止める
const float PK_LAT_MAX = 2.0;   // 【計算】POCKET_Y_MAX 13.5 − POCKET_Y 11.5。線より内側へ外れたら止める
const float PK_LAT_TAPE = -0.5; // 【計算】11.0 − POCKET_Y。これよりテープ側のときだけ、反対側の黒をテープとみなす
const float PK_TILT_MAX = 8.0;  // 【仮】往復の線の傾きの上限（角が白い面を越えないため。90°±20°より十分小さく）
const float POCKET_MAX_CM   = 12.0;     // 【仮】1回の往復で進む上限。超えても円が来なければ止めて測り直す
// 前の上限: 角が右の縁に届くのは x≈155（15.0＋角の 0.4 で x+15.4 ≦ 170.5）。推定が 2cm 以上ずれても
//   出ないように 2.5cm 手前にした（12番の円に入る 149.8 より 2.7cm 先）【計算】→ PK_S_FMAX
// たて向きの上限（旧 POCKET_Y_MIN/MAX）は、線からの横のずれ PK_LAT_MIN/MAX に直した
const float POCKET_NEAR_CM  = 30.0;     // 【仮】「距離センサが缶を近くに見ている」とする読み
const float POCKET_ALIGN_CM = 0.8;      // 【仮】入ったあと、測った11番から x を PK_S_BACK に合わせる許容【2026.12.17 缶基準】
const float POCKET_TRIM_TOL_CM = 0.4;   // 【仮】線からの横のずれがこれ以上なら向きを変えて直す【2026.12.17 缶基準】
// 【2026.12.16】横のずれの直し方を、浅い角度で前へ進むだけにした（25°で振ると y≈11 で角が白い面を越えた。
//   シミュレーターの左右差 1.5% の回）。向き pocketH±15° のとき、テープ側の角は中心から
//   15·sin15°＋4.6·cos15° ＝ 8.3cm テープへ出る【計算】ので、線から −2.5cm（PK_LAT_MIN）より内側なら越えない。
//   前へ進むのは後ろ側（PK_S_BACK、地図どおりなら x=141.5）からだけにする。1.5cm 直すと 5.6cm 進み、
//   前の左角は12番の缶から約 2cm 離れる【計算】。後ろへ動いて直すと、後ろの左角が11番の缶に入るので使わない
const float POCKET_TRIM_MAX_CM = 1.5;   // 【計算】1回で直す横のずれの上限（2.5 も試したが d_m15 が落ちたので 1.5）
const float POCKET_TRIM_DEG    = 15.0;  // 【計算】横のずれを直すときに向ける角（pocketH からのずれ）
const unsigned long POCKET_SEEN_MS = 400;   // 【仮】近い読みがあってからこれ以内なら「見えている」とみなす
const uint8_t POCKET_LEG_MAX = 4;       // 下の POCKET_ENTRY の長さ（増やしたらここも直す）

// ポケットへ入る道（12番を取って BACKOFF したあとの姿勢から）。
//   軸: 0=距離だけ進む、1=px が目標に届くまで、2=py が目標に届くまで。below=1 は「以下になったら止める」。
//   道は、車体の角が白い面を越えない範囲（向き h で y ≥ 15cos(h)+4.6sin(h)）を通るように選んだ【計算】
struct PocketLeg {
  float h;        // その区間の向き
  uint8_t axis;   // 0: 距離、1: px、2: py
  float stopAt;   // axis=0 のときは進む距離 [cm]
  uint8_t below;  // 1: 値が stopAt 以下になったら止める、0: 以上
  int dir;        // +1 前進、-1 後退
  int pwm;
};
//   【2026.12.17 缶基準】表の stopAt（軸1 の x、軸2 の y）は地図の座標そのもの。完了のたびに推定位置を
//   地図へ置き直しているので、ポケットの予定の位置（pk[0]・pk[1]）も地図の11番・12番のまま使える
//   x は 12番の缶に近づけすぎないこと: 向き 75°で前端の左角は (x+13.7, y−7.6) に出るので、
//   x=152 まで来ると 12番（167.5,3）の円に入る（12/16 の最初の走行でここで衝突した）
//   高い向き（75°以上）で長く走ると x が増えて12番に近づくので、最後は 65°で y を決めてから 90°へ回す
const PocketLeg POCKET_ENTRY[POCKET_LEG_MAX] = {
  { 90.0, 1, 132.0, 1, -1, PWM_BACK },   // 90 を向いて後ろへ。x を 132 まで戻して道をつくる
  { 35.0, 2,  16.5, 1, +1, PWM_SLOW },   // 35° で寄る（この向きは y≥14.9 まで。16.5 で止めて 1.6cm 残す）
  { 70.0, 1, 141.0, 0, +1, PWM_SLOW },   // 70° で寄る。x（推定）で止める。推定が数cmずれても12番に鼻先を当てない値
  { 90.0, 0,   0.0, 1, +1, PWM_SLOW },   // 向きだけ 90 に合わせる
};
// 【仮】円が来なかったときの入り直しは、M_POCKET_CHECK で前後の距離から位置を測り直し、
//   y を直して x を合わせる（M_POCKET_FIXD）。車体が 29.5cm あり、y≈12 では向きを変えられる
//   範囲が ±20°しかないので、「いったん外へ出て入り直す」動きは取れない

//==================================================================
//  変数
//==================================================================
Servo servoF, servoB;

// 推定した位置と向き（車輪の指令から積算する）
float px = 85.3, py = 40, ph = 90;   // 【Rev.0.7】START_X/Y/H と同じ
float odoDist = 0;      // 進んだ距離の合計 cm
float odoTurn = 0;      // 回った角度の合計 deg（時計回りが正）
unsigned long lastOdoMs = 0;

// モータ
int cmdL = 0, cmdR = 0;   // 目標 PWM（符号付き、+ が車体の前向き）
float wheelL = 0, wheelR = 0;  // 【2026.12.16 作戦04】推定の車輪の速さ cm/s（指令の1次遅れ）
int curL = 0, curR = 0;   // いま出している PWM
unsigned long brakeUntilL = 0, brakeUntilR = 0;
unsigned long lastMotorMs = 0;

// フォトセンサ（連続して黒だった回数）
bool pf1 = false, pf2 = false, pb1 = false, pb2 = false;
uint8_t pfCount = 0, pbCount = 0;
// 【2026.12.16 作戦04】完了の円は、中心線に近い側のフォトセンサだけで見る。
//   PF1（左 3.03）と PB2（右 3.03）は 13.3＋√(7²−3.03²)＝19.6cm で黒になり、
//   横に 4.1cm ずれた PF2 / PB1（18.97cm）より 0.6cm 遠くで止まれる
uint8_t pf1Count = 0, pb2Count = 0;
unsigned long lastPhotoMs = 0;

// 超音波
unsigned long lastPingMs = 0;
float lastDF = 0, lastDB = 0;   // 【2026.12.16 ログ】ping が最後に返した値（-1: Echo が High のまま、0: 反射なし）

// 動きの実行（旋回・直進）
enum { MV_IDLE, MV_TURN, MV_DRIVE, MV_SETTLE };
uint8_t mv = MV_IDLE;
bool mvWasTurn = false;   // 【2026.12.16 作戦04】いまの動きが旋回か（止まったあとの回り直しに使う）
float mvTargetH = 0, mvDist = 0, mvStartOdo = 0;
int mvDir = 1, mvPwm = 0;
unsigned long mvStartMs = 0, mvSettleUntil = 0;
// 【2026.12.16 ポケット往復】px か py が目標に届くまで直進するときの目標（軸 0:距離、1:px、2:py）
uint8_t mvAxis = 0;
float mvStopAt = 0;
bool mvStopBelow = true;

// 首振り
enum { SC_IDLE, SC_MOVE_WAIT, SC_RETURN_WAIT, SC_DONE };
uint8_t sc = SC_IDLE;
int scSide = 1, scFrom = 0, scStep = 10, scN = 0, scIdx = 0;
float scD[9];
unsigned long scUntil = 0;

// 作戦の状態
enum {
  M_WAIT_START, M_GOTO_TURN, M_GOTO_DRIVE, M_FACE,
  M_REAR_SCAN, M_FRONT_SCAN, M_FRONT_WIDE, M_ALIGN, M_APPROACH,
  M_COMPLETE, M_BACKOFF, M_ESCAPE, M_RECOVER,
  M_POCKET_ENTRY, M_POCKET_FIXD, M_POCKET_AIM, M_POCKET_MEAS, M_POCKET_ALIGNX,
  M_POCKET_MOVE, M_POCKET_CHECK, M_POCKET_COMPLETE, M_END     // 【2026.12.16 ポケット往復】を追加
};
const char* const STATE_NAME[] = {
  "WAIT", "GOTO_TURN", "GOTO_DRIVE", "FACE",
  "REAR_SCAN", "FRONT_SCAN", "FRONT_WIDE", "ALIGN", "APPROACH",
  "COMPLETE", "BACKOFF", "ESCAPE", "RECOVER",
  "POCKET_ENTRY", "POCKET_FIXD", "POCKET_AIM", "POCKET_MEAS", "POCKET_ALIGNX",
  "POCKET_MOVE", "POCKET_CHECK", "POCKET_COMPLETE", "END"
};
uint8_t ms = M_WAIT_START;
bool msEntry = true;
unsigned long msEnter = 0;

int target = 0;        // 次に前で取る缶（0〜11）
int grabbing = -1;     // いま取りに行っている缶
int lastCan = -1;      // 直前に取った缶（続けて取ると0点）
float tgtX = CAN_X[0], tgtY = CAN_Y[0];  // いま狙っている缶の予定の位置（地図。首振りで測った位置に置き換わる）
float lastMX = 0, lastMY = 0;  // 直前に取った缶の位置（置き直したあとの枠で CAN_X/Y[lastCan]。無ければ使わない）
int leadSide = +1;     // +1: 前が先頭、-1: 後ろが先頭（班共有資料の dir）
int moveDir = +1;      // 経由点へ移るときの向き
int escapeDir = -1;
uint8_t retries = 0;
uint8_t escapes = 0;   // 【Rev.0.2】いまの缶を狙っている間に境界を踏んだ回数
bool apByCircle = false; // 【Rev.0.2】完了を円で判定したか（位置の直し方に使う）
// 【2026.12.16】角の缶の細かい測り直しの状態（0:まだ、1:首振り中、2:向き直し中、3:終わり）
uint8_t apFine = 0;
// 【2026.12.16】小刻み押しの状態（1周目の寄りとポケットで共用。同時には動かない）
//   0: 連続で走る、1: 押している、2: ブレーキ後に止まるのを待つ
uint8_t apPulse = 0;
uint8_t apPulseN = 0;
unsigned long apPulseT = 0;
// 【2026.12.16 作戦04】完了の理由別の回数（circle / guard / creep / pocket）。Serial と結果に出す
uint16_t nComplete[4] = {0, 0, 0, 0};
bool apFar = false;      // 【Rev.0.2】遠い缶なので途中で測り直す
bool apRescanned = false; // 【Rev.0.5】この缶ではもう測り直した（測り直しのくり返しを防ぐ）
bool rearSkip = false; // この経由点では後ろで取るのをやめる（失敗したとき）
float bestTheta = 0, bestD = 0;

// 【2026.12.16 ポケット往復】
uint8_t pocketLeg = 0;          // いま実行している区間（POCKET_ENTRY の添字）
uint8_t pocketPhase = 0;        // 0:向きを合わせる 1:旋回中 2:直進を始める 3:直進中 4:次の区間
uint8_t pocketFails = 0;        // 続けて「円が来なかった」回数
bool pocketAlignPending = false; // 入ったあと、x を測った11番から PK_S_BACK に合わせる（1回だけ）
// 【2026.12.17 缶基準】[0]=11番（後ろ）[1]=12番（前）の位置。今は完了の置き直しで地図の座標に来ているので
//   地図のまま（12番を首振りで測り直す案 (B) は sim で負けたので採らず、更新しない）
float pkX[2] = {CAN_X[10], CAN_X[11]}, pkY[2] = {CAN_Y[10], CAN_Y[11]};
float pocketH = 90.0;           // 【2026.12.17 缶基準】往復の向き（2つの缶の測った位置から決める）
// 線の基準点 R（後ろの缶から PK_LAT_R 内側の点）と、R→F の単位ベクトル
float pkRx = 0, pkRy = 0, pkDx = 1, pkDy = 0;
int pocketAimTh = 0;            // ポケットの測り直しで首を向けた角（首振りの中心）
float pocketFixDF = 0, pocketFixDR = 0, pocketTrimCm = 0;   // 測り直しで測った前後の距離と、横のずれを直す距離
float pocketTrimDy = 0;         // 【2026.12.16】今回直す横のずれの量（±POCKET_TRIM_MAX_CM まで）
float pocketLastD = 0;          // ポケットで最後に測った距離
unsigned long pocketSeenMs = 0; // 缶を近くに見た最後の時刻
unsigned long pocketAimUntil = 0;
float pocketStartOdo = 0;

// 接近
unsigned long apLastPing = 0, apCloseSince = 0;
float apLastD = 0;
uint8_t apMiss = 0;
bool apClose = false;

// 得点（シリアル表示用）
uint16_t visitedMask = 0;
int nDone = 0, score = 0;

unsigned long lastLoopMs = 0, lastPrintMs = 0;

// 【2026.12.16 ログ】解析用のログの状態（動きには使わない）
uint8_t logLoopMax = 0;        // T 行の窓の中の loop の最大間隔 ms
uint8_t logAfwFull = 0;        // T 行の窓の中で、送信バッファが満杯だった回数（ログが loop を待たせた目安）
unsigned long logTNext = 0;
uint8_t logPhotoPrev = 0, logPhotoSkip = 0;
unsigned long logPhotoMs = 0;
bool logSeenFirst = false, logStaleOnce = false;   // ポケットの1往復で1回だけ出す出来事
float logLegOdo = 0;           // ポケットへ入る道の区間の始まりの odoDist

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
//  解析用のログ【2026.12.16 ログ】
//   実機の動画と突き合わせて原因を調べるためのもの。値を読んで出すだけで、動きは変えない。
//   1行1レコード、カンマ区切り、2列目は millis。列の意味は firmware/diag/log_decode.py にもある
//     H,名前,版,MODE,速度,ビルド日時                       起動時に1回
//     T,t,状態,pph,plg,mv,px,py,ph,cmdL,cmdR,curL,curR,wL,wR,写真4bit,pf,pb,dF,dB,thF,thB,odo,
//       lead,grab,apPulse,apPulseN,loop最大ms,送信満杯の回数     ポケット中 20ms、ほかは 50ms
//       （首振りの距離は P 行に首の角といっしょに出る）
//     E,t,番号,a,px,py,ph,状態,lead,grab,apLastD,pocketLastD,odo   出来事（番号と a は下の EV_* の表）
//     P,t,side,首の角,d                         ping のたび（d: -1 測定中、0 反射なし）
//     F,t,写真4bit,pf,pb,飛ばした変化の数       フォトセンサが変わったとき（10ms に1行まで）
//   状態は番号（STATE_NAME の並び）。写真4bit は PF1 PF2 PB1 PB2 の順に 0/1。
//   状態遷移・完了・ブザー（COMPLETE / POCKET_COMPLETE に入った時刻に鳴り始め、出た時刻に止まる）は
//   今までの「# t -> 状態」などの行に出る。
//   UNO のフラッシュ（32KB）に入れるため、出来事は値を1つだけにし、ほかはどの出来事でも同じ並びで出す
//==================================================================
#if defined(ARDUINO_ARCH_AVR)
#define LOG_AVR 1      // Serial.availableForWrite() は AVR のコアだけにある（シミュレーターには無い）
#else
#define LOG_AVR 0
#endif
// 出来事の番号と a の意味
enum {
  EV_RESEL = 1,   // 完了時に地図の缶で位置を直した: a=缶（この行の姿勢は直す前、直したあとは次の行）
  EV_APFAIL,      // 取りに行けなかった: a=apMiss
  EV_BCIRC,       // 1周目で黒を円とみなした: a=1 缶が近い / 2 推定位置が円の近く
  EV_BNONE,       // 1周目で黒、前に缶が無かった（このあと # BOUNDARY）: a=距離
  EV_CORNER_ST,   // 角の缶の測り直しに入った: a=0
  EV_PULSE_ST,    // 1周目の小刻み押しに切り替えた: a=距離
  EV_PULSE,       // 1周目の小刻み押しの1回: a=距離
  EV_P_LEG,       // ポケットへ入る道の区間の始まり: a=区間（POCKET_ENTRY の添字）
  EV_P_LEND,      // 区間の終わり: a=stopAt との差（距離の区間は予定の残り）
  EV_P_SERVO,     // 首を缶へ向けた: a=角（前か後ろかは状態と T の thF/thB で見る）
  EV_P_FIX,       // 【2026.12.17 缶基準】もう出さない（旧 pocketFixXY の番号は詰めない）
  EV_P_FIXY,      // 入ったあとの線からの横のずれ: a=−pocketLat()（このあとの動きで直し方が分かる）
  EV_P_TRIM,      // y を直すために進む距離: a=cm
  EV_P_SONAR,     // pocketCorrectBySonar: a=直した x（直さなかったときは 101 d≦0 / 102 近すぎ / 103 真横）
  EV_P_MEAS,      // M_POCKET_MEAS で測った: a=直す前の px（距離は直前の P 行）
  EV_P_SEEN,      // 往復の1回で初めて缶を近くに見た: a=距離
  EV_P_DONE,      // ポケットの完了: a=近い読みからの ms
  EV_P_STALE,     // 黒なのに近い読みが古くて完了にしなかった（1回の往復で最初だけ）: a=近い読みからの ms（-1 なし）
  EV_P_OVER,      // 進み過ぎ・外れで止めた: a=1 進み過ぎ ＋2 x が外 ＋4 y が外
  EV_P_PULSE,     // ポケットの小刻み押しの1回: a=距離
  EV_M_TURN,      // 旋回の開始: a=目標の向き
  EV_M_DRIVE,     // 距離の直進の開始: a=距離（後退は負）
  EV_M_AXIS,      // 座標の直進の開始: a=stopAt
  EV_M_END,       // 動きを止めた（届いたか時間切れ）: a=残り（旋回は角、座標は stopAt との差、距離は cm）
  EV_M_RESET,     // 旋回のあと外れていたので回り直す: a=残りの角
  EV_M_SETTLE,    // 止まり終わった: a=旋回なら残りの角、直進なら進んだ距離
  EV_M_ABORT      // 動きを打ち切った: a=始めてからの ms
};
void logI(long v) { Serial.print(','); Serial.print(v); }
void logF1(float v) { Serial.print(','); Serial.print(v, 1); }
void logHead(char tag) {
#if LOG_AVR
  if (Serial.availableForWrite() == 0 && logAfwFull < 255) logAfwFull++;
#endif
  Serial.print(tag);
  logI(millis());
}
void logE(uint8_t id, float a) {
  logHead('E');
  logI(id); logF1(a);
  logF1(px); logF1(py); logF1(ph); logI(ms);
  logI(leadSide); logI(grabbing + 1); logF1(apLastD); logF1(pocketLastD); logF1(odoDist);
  Serial.println();
}
#define LOGE(id, a) do { if (LOG_ON) logE(id, a); } while (0)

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
  // 【2026.12.16 作戦04】指令の速さへ1次遅れで近づく車輪の速さで積算する（止めたあとの惰性も入る）
  float tL = (curL >= 0 ? 1 : -1) * speedOf(curL);
  float tR = (curR >= 0 ? 1 : -1) * speedOf(curR);
  float dtMs = dt * 1000.0;
  float tauL = (fabs(tL) > fabs(wheelL) && tL * wheelL >= 0) ? WHEEL_TAU_UP_MS : WHEEL_TAU_DOWN_MS;
  float tauR = (fabs(tR) > fabs(wheelR) && tR * wheelR >= 0) ? WHEEL_TAU_UP_MS : WHEEL_TAU_DOWN_MS;
  wheelL += (tL - wheelL) * dtMs / (tauL + dtMs);
  wheelR += (tR - wheelR) * dtMs / (tauR + dtMs);
  float vL = wheelL, vR = wheelR;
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
  pf1Count = pf1 ? (pf1Count < 250 ? pf1Count + 1 : 250) : 0;   // 【2026.12.16】
  pb2Count = pb2 ? (pb2Count < 250 ? pb2Count + 1 : 250) : 0;
  if (LOG_ON) {                         // 【2026.12.16 ログ】4個のどれかが変わったら F 行（10ms に1行まで）
    uint8_t bits = (pf1 ? 8 : 0) | (pf2 ? 4 : 0) | (pb1 ? 2 : 0) | (pb2 ? 1 : 0);
    if (bits != logPhotoPrev) {
      logPhotoPrev = bits;
      if (now - logPhotoMs < 10) { if (logPhotoSkip < 255) logPhotoSkip++; }
      else {
        logPhotoMs = now;
        logHead('F');
        Serial.print(','); Serial.print(pf1); Serial.print(pf2); Serial.print(pb1); Serial.print(pb2);
        logI(pfCount); logI(pbCount); logI(logPhotoSkip);
        Serial.println();
        logPhotoSkip = 0;
      }
    }
  }
}
uint8_t blackCount(int side) { return side > 0 ? pfCount : pbCount; }

// 【2026.12.16 ポケット往復】いま書いてある首の向き（正面からの角）。同じ向きなら動かさない
//   【2026.12.16 ログ】ping のログでも使うので servoWrite の前からここへ移した
int servoLastTheta[2] = {0, 0};
// 【2026.12.16 ログ】P 行（ping のたび）。そのときの首の角と、返した値
void logPing(int side, float d) {
  if (side > 0) lastDF = d; else lastDB = d;
  if (!LOG_ON) return;
  logHead('P');
  logI(side); logI(servoLastTheta[side > 0 ? 0 : 1]); logF1(d);
  Serial.println();
}

// 距離を1回測る（cm）。反射なし・100cm超は 0（配布 sketch1 の Trig の出し方と換算）
// 【Rev.0.5】前の測定の Echo がまだ High なら -1（センサが測定中で、いま Trig を出しても受け付けない）
float ping(int side) {
  uint8_t trig = side > 0 ? Trig_F : Trig_B;
  uint8_t echo = side > 0 ? Echo_F : Echo_B;
  if (digitalRead(echo) == HIGH) {   // 【Rev.0.5】sketch1 も Echo が Low に戻ってから次を測る
    lastPingMs = millis();
    logPing(side, -1);               // 【2026.12.16 ログ】
    return -1;
  }
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long t = pulseIn(echo, HIGH, SONAR_TIMEOUT_US);
  lastPingMs = millis();
  float d = t / 58.5;
  if (t == 0 || d > MAX_SONAR_CM) d = 0;   // 【2026.12.16 ログ】戻す値を1つにまとめてログにも出す（値は今までと同じ）
  logPing(side, d);
  return d;
}

// サーボの角度。theta は正面からの角度（上から見て時計回りが正）
void servoWrite(int side, int theta) {
  int a = (side > 0) ? SERVO_CENTER_F + SERVO_DIR_F * theta
                     : SERVO_CENTER_B + SERVO_DIR_B * theta;
  a = (side > 0) ? constrain(a, SERVO_MIN_F, SERVO_MAX_F)    // 【2026.12.16 Rev.0.6】前後別の範囲
                 : constrain(a, SERVO_MIN_B, SERVO_MAX_B);   // （Rev.0.4 は前後とも 30〜150）
  if (side > 0) servoF.write(a); else servoB.write(a);
  servoLastTheta[side > 0 ? 0 : 1] = theta;
}

// 【2026.12.17 缶基準】先頭側のフォトセンサの推定位置が、いま狙っている缶の予定の位置（tgt）か、
//   直前に取った缶の測った位置（lastM）の円の近くにあるか（地図の12個では見ない）
bool photoNearCircle(int side) {
  float sx = px + side * PHOTO_OFFSET_CM * sin(ph * DEG_TO_RAD);
  float sy = py - side * PHOTO_OFFSET_CM * cos(ph * DEG_TO_RAD);
  float dx = sx - tgtX, dy = sy - tgtY;
  if (dx * dx + dy * dy < CIRCLE_IGNORE_CM * CIRCLE_IGNORE_CM) return true;
  if (lastCan < 0) return false;
  dx = sx - lastMX; dy = sy - lastMY;
  return dx * dx + dy * dy < CIRCLE_IGNORE_CM * CIRCLE_IGNORE_CM;
}

//==================================================================
//  動きの実行（旋回と直進）。距離と角度は推定値で見る
//==================================================================
void motionTurnTo(float h, unsigned long now) {
  mvTargetH = wrap360(h);
  mv = MV_TURN;
  mvWasTurn = true;
  mvStartMs = now;
  LOGE(EV_M_TURN, mvTargetH);   // 【2026.12.16 ログ】
}
void motionDrive(float cm, int dir, int pwm, unsigned long now) {
  mvWasTurn = false;
  mvDist = cm;
  mvStartOdo = odoDist;
  mvDir = dir;
  mvPwm = pwm;
  mvAxis = 0;                    // 【2026.12.16 ポケット往復】距離で止める
  mv = MV_DRIVE;
  mvStartMs = now;
  LOGE(EV_M_DRIVE, dir * cm);   // 【2026.12.16 ログ】
}
// 【2026.12.16 ポケット往復】px か py が目標に届くまで直進する（向きは変えない）。
//   ポケットへ入る道は、開始の姿勢が数cmずれても同じ高さまで降りられるように、座標で止める
void motionDriveAxis(uint8_t axis, float stopAt, bool below, int dir, int pwm, unsigned long now) {
  mvWasTurn = false;
  mvAxis = axis;
  mvStopAt = stopAt;
  mvStopBelow = below;
  mvDist = 99.0;                 // 距離では止めない（時間切れだけ見る）
  mvStartOdo = odoDist;
  mvDir = dir;
  mvPwm = pwm;
  mv = MV_DRIVE;
  mvStartMs = now;
  LOGE(EV_M_AXIS, stopAt);   // 【2026.12.16 ログ】
}
bool motionDone() { return mv == MV_IDLE; }
void motionAbort(unsigned long now) {
  stopMotors(now);
  if (mv != MV_IDLE) LOGE(EV_M_ABORT, now - mvStartMs);   // 【2026.12.16 ログ】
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
      // 【2026.12.16 作戦04】止めてから惰性で回る角（車輪の推定の速さ × 止まるときの時定数）を見込んで先に止める
      float coast = (wheelL - wheelR) / TRACK_CM * RAD_TO_DEG * (WHEEL_TAU_DOWN_MS / 1000.0);
      if (fabs(e - coast) <= TURN_TOL_DEG || now - mvStartMs > TURN_TIMEOUT_MS) {
        LOGE(EV_M_END, e);   // 【2026.12.16 ログ】
        motionFinish(now); break;
      }
      e -= coast;
      int p = fabs(e) > TURN_SLOW_DEG ? PWM_TURN : PWM_TURN_SLOW;
      if (e > 0) setMotors(p, -p);   // 時計回り
      else       setMotors(-p, p);
      break;
    }
    case MV_DRIVE: {
      bool reached = false;
      int p = mvPwm;
      // 【2026.12.16 作戦04】止めてから惰性で進む距離を見込んで先に止める
      float vc = (wheelL + wheelR) / 2 * (WHEEL_TAU_DOWN_MS / 1000.0);
      float qx = px + vc * sin(ph * DEG_TO_RAD), qy = py - vc * cos(ph * DEG_TO_RAD);
      if (mvAxis == 1) {                      // 【2026.12.16 ポケット往復】px で止める
        reached = mvStopBelow ? (qx <= mvStopAt) : (qx >= mvStopAt);
        if (fabs(px - mvStopAt) < 6) p = min(mvPwm, PWM_SLOW);
      } else if (mvAxis == 2) {               // py で止める
        reached = mvStopBelow ? (qy <= mvStopAt) : (qy >= mvStopAt);
        if (fabs(py - mvStopAt) < 6) p = min(mvPwm, PWM_SLOW);
      } else {
        float rem = mvDist - (odoDist - mvStartOdo) - fabs(vc);
        reached = (rem <= 0.3);
        if (rem < 6) p = min(mvPwm, PWM_SLOW);
      }
      if (reached || now - mvStartMs > DRIVE_TIMEOUT_MS) {
        // 【2026.12.16 ログ】残り: 座標なら目標との差、距離なら予定の残り
        LOGE(EV_M_END, mvAxis == 1 ? px - mvStopAt : (mvAxis == 2 ? py - mvStopAt : mvDist - (odoDist - mvStartOdo)));
        motionFinish(now); break;
      }
      setMotors(mvDir * p, mvDir * p);
      break;
    }
    case MV_SETTLE:
      if (!timeUp(now, mvSettleUntil)) break;
      // 【2026.12.16 作戦04】旋回のあと、惰性を入れた推定の向きが目標から外れていたら回り直す（時間切れまで）
      if (mvWasTurn && fabs(wrap180(mvTargetH - ph)) > 2 * TURN_TOL_DEG
          && now - mvStartMs <= TURN_TIMEOUT_MS) {
        LOGE(EV_M_RESET, wrap180(mvTargetH - ph));   // 【2026.12.16 ログ】
        mv = MV_TURN; break;
      }
      LOGE(EV_M_SETTLE, mvWasTurn ? wrap180(mvTargetH - ph) : odoDist - mvStartOdo);   // 【2026.12.16 ログ】止まり終わった
      mv = MV_IDLE;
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
  scUntil = now + (unsigned long)abs(servoLastTheta[side > 0 ? 0 : 1] - scFrom) * SERVO_MS_PER_DEG + 40;
  servoWrite(side, scFrom);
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
      scD[scIdx] = ping(scSide);
      scIdx++;
      if (scIdx < scN) {
        servoWrite(scSide, scanAngle(scIdx));
        scUntil = now + SERVO_STEP_MS;
      } else {
        servoWrite(scSide, 0);                       // 正面に戻す
        scUntil = now + abs(scanAngle(scN - 1)) * SERVO_MS_PER_DEG + 40;
        sc = SC_RETURN_WAIT;
      }
      break;
    case SC_RETURN_WAIT:
      if (timeUp(now, scUntil)) sc = SC_DONE;
      break;
  }
}

// 測った角度と距離から、缶の中心の位置（地図上）を出す
void canPosFromScan(int side, float thetaDeg, float d, float &cx, float &cy) {
  float sx = px + side * sonarOffset(side) * sin(ph * DEG_TO_RAD);   // 【Rev.0.7】前後別
  float sy = py - side * sonarOffset(side) * cos(ph * DEG_TO_RAD);
  float b = (ph + (side > 0 ? 0 : 180) + thetaDeg) * DEG_TO_RAD;
  float r = d + CAN_R_CM;
  cx = sx + r * sin(b);
  cy = sy - r * cos(b);
}
// 缶へ向くために回る角度。班共有資料の式 φ = atan2(d·sinθ, a + d·cosθ)。
// d は缶の表面までの距離なので、缶の半径を足して中心までにした
float alignAngle(int side, float thetaDeg, float d) {   // 【Rev.0.7】side を足して前後別の a にした
  float r = d + CAN_R_CM, t = thetaDeg * DEG_TO_RAD;
  return atan2(r * sin(t), sonarOffset(side) + r * cos(t)) * RAD_TO_DEG;
}

//==================================================================
//  ポケット往復（11番を後ろ、12番を前で交互に取る）
//   【2026.12.16 ポケット往復】決まった2個を、向きを変えずに前後へ動いて取るだけなので、
//   首の向きは測った缶の位置（pkX/pkY）から見た角で決める。動かすのは前後を切り替えるときだけ
//   （サーボは1個ずつ、動かしたら待つ）【2026.12.17 缶基準】で地図ではなく測った缶を使う
//==================================================================
// 先頭側の番号から、ねらう缶の添字
int pocketCanOf(int side) { return (side > 0) ? POCKET_FRONT_CAN : POCKET_REAR_CAN; }

// 先頭側の距離センサを缶の中心へ向ける角（正面からの角、時計回りが正）。
//   いまの推定位置から、測った缶の位置（pk）へ向ける（入り口で数cmずれていても缶を外さない）
float pocketServoTheta(int side) {
  int k = (side > 0) ? 1 : 0;               // 【2026.12.17 缶基準】[0]=11番、[1]=12番
  float so = sonarOffset(side);
  float sx = px + side * so * sin(ph * DEG_TO_RAD);
  float sy = py - side * so * cos(ph * DEG_TO_RAD);
  float b = atan2(pkX[k] - sx, -(pkY[k] - sy)) * RAD_TO_DEG;
  return wrap180(b - (ph + (side > 0 ? 0 : 180)));
}

// 距離の読み1つで、缶までの距離が合うように推定位置を直す。直すのは x だけにする。
//   ポケットでは向きを変えないので、y は道のり（入るときの高さ）のままにしておきたい。
//   線に沿って両方を直すと、読みの誤差がそのまま y のずれになり、缶の円に入らなくなる
void pocketCorrectBySonar(int side, float d) {
  if (d <= 0) { LOGE(EV_P_SONAR, 101); return; }   // 【2026.12.16 ログ】
  int k = (side > 0) ? 1 : 0;               // 【2026.12.17 缶基準】測った缶の位置を使う
  float so = sonarOffset(side);
  float sx = px + side * so * sin(ph * DEG_TO_RAD);
  float sy = py - side * so * cos(ph * DEG_TO_RAD);
  float vx = pkX[k] - sx;
  float rp = sqrt(vx * vx + (pkY[k] - sy) * (pkY[k] - sy));
  if (rp < 5) { LOGE(EV_P_SONAR, 102); return; }                 // 近すぎるときは直さない（測れていない）
  if (fabs(vx) < 0.4 * rp) { LOGE(EV_P_SONAR, 103); return; }   // 缶が真横に近いと x の感度が悪い（直さない）
  float e = rp - (d + CAN_R_CM);            // 推定のほうが遠いと正
  if (e > 6) e = 6;                          // 1回で直す量の上限【仮】
  if (e < -6) e = -6;
  float dx = e * rp / vx;                   // 距離のずれを x のずれに直す（|vx|>0.4rp のとき）
  if (dx > 6) dx = 6;
  if (dx < -6) dx = -6;
  px += dx;
  LOGE(EV_P_SONAR, dx);   // 【2026.12.16 ログ】
}

// 【2026.12.17 缶基準】往復の線を、11番・12番の予定の位置（pk）から決め直す。
//   車体の中心線が通るのは R=(pkX[0], pkY[0]+PK_LAT_R) と F=(pkX[1], pkY[1]+PK_LAT_F) を結ぶ線。
//   向き pocketH は 90°＋線の傾き（角が白い面を越えないように ±PK_TILT_MAX で頭打ち）
void pocketLineUpdate() {
  pkRx = pkX[0]; pkRy = pkY[0] + PK_LAT_R;
  float ex = pkX[1] - pkRx, ey = pkY[1] + PK_LAT_F - pkRy;
  float len = sqrt(ex * ex + ey * ey);
  if (len < 1.0) len = 1.0;                 // 2点が重なったときの保険（向きは 90° のまま）
  pkDx = ex / len; pkDy = ey / len;
  float t = atan2(ey, ex) * RAD_TO_DEG;     // 90° からのずれ
  pocketH = wrap360(90.0 + constrain(t, -PK_TILT_MAX, PK_TILT_MAX));
}
// 推定位置が往復の線から横にどれだけずれているか（cm）。線より y が大きい側（内側）を正とする。
//   地図どおりなら py − 11.5 になる
float pocketLat() { return (px - pkRx) * (-pkDy) + (py - pkRy) * pkDx; }
// 【2026.12.17 缶基準】前後2つの距離から、2つの缶（pk[0]・pk[1]）に対する車体の位置を出す（2円の交点）。
//   センサは今の向き ph の前後（S_F = P + aF·u、S_R = P − aB·u、u = (sin ph, −cos ph)）にあるので、
//   交点の式は「中心 w1 = pk1 − aF·u、半径 dF＋R」と「中心 w0 = pk0 + aB·u、半径 dR＋R」の2円で解ける。
//   2解のうち推定に近いほうを使い、8cm 以上飛ぶなら使わない（旧 pocketFixXY と同じ考えを缶基準にした）
bool pocketFix2() {
  float ux = sin(ph * DEG_TO_RAD), uy = -cos(ph * DEG_TO_RAD);
  float w1x = pkX[1] - sonarOffset(+1) * ux, w1y = pkY[1] - sonarOffset(+1) * uy;
  float w0x = pkX[0] + sonarOffset(-1) * ux, w0y = pkY[0] + sonarOffset(-1) * uy;
  float r1 = pocketFixDF + CAN_R_CM, r0 = pocketFixDR + CAN_R_CM;
  float dx = w0x - w1x, dy = w0y - w1y;
  float d = sqrt(dx * dx + dy * dy);
  if (d < 1.0) return false;
  float a = (r1 * r1 - r0 * r0 + d * d) / (2 * d);
  float h2 = r1 * r1 - a * a;
  if (h2 < 0) return false;                       // 交わらない
  float h = sqrt(h2);
  float bx = w1x + a * dx / d, by = w1y + a * dy / d;
  float qx = -dy / d, qy = dx / d;
  float x1 = bx + h * qx, y1 = by + h * qy;
  float x2 = bx - h * qx, y2 = by - h * qy;
  float e1 = fabs(x1 - px) + fabs(y1 - py), e2 = fabs(x2 - px) + fabs(y2 - py);
  float nx = (e1 <= e2 ? x1 : x2), ny = (e1 <= e2 ? y1 : y2);
  if (fabs(nx - px) + fabs(ny - py) > 8) return false;   // 大きく飛ぶなら使わない
  px = nx; py = ny;
  Serial.print(F("# fix ")); Serial.print(px, 1); Serial.print(','); Serial.println(py, 1);
  return true;
}

//==================================================================
//  作戦の状態遷移
//==================================================================
// 【2026.12.16 作戦04】角の缶（2・6・8・12番＝添字 1,5,7,11）。12番はポケットで取るので
//   1周目に寄るのは 2・6・8番
bool isCornerCan(int i) { return (i == 1 || i == 5 || i == 7 || i == 11); }

// 【2026.12.16 ログ】T 行（定期の状態）
void logT() {
  logHead('T');
  logI(ms); logI(pocketPhase); logI(pocketLeg); logI(mv);
  logF1(px); logF1(py); logF1(ph);
  logI(cmdL); logI(cmdR); logI(curL); logI(curR); logF1(wheelL); logF1(wheelR);
  Serial.print(','); Serial.print(pf1); Serial.print(pf2); Serial.print(pb1); Serial.print(pb2);
  logI(pfCount); logI(pbCount); logF1(lastDF); logF1(lastDB);
  logI(servoLastTheta[0]); logI(servoLastTheta[1]); logF1(odoDist);
  logI(leadSide); logI(grabbing + 1); logI(apPulse); logI(apPulseN);
  logI(logLoopMax); logI(logAfwFull);
  Serial.println();
  logLoopMax = 0;
  logAfwFull = 0;
}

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
  LOGE(EV_APFAIL, apMiss);   // 【2026.12.16 ログ】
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
  Serial.print(F(" by ")); Serial.print(why);
  Serial.print(F(" [circle=")); Serial.print(nComplete[0]);
  Serial.print(F(" guard=")); Serial.print(nComplete[1]);
  Serial.print(F(" creep=")); Serial.print(nComplete[2]);
  Serial.print(F(" pocket=")); Serial.println(nComplete[3]);
  setState(M_COMPLETE, now);
}

// 境界の判定（最優先）。true を返したら境界を踏んだので戻る動きに入った
bool checkBoundary(unsigned long now) {
  // 【2026.12.16 ポケット往復】ポケットの中では、先頭側の黒は「缶の円」なので境界にしない。
  //   テープ側（先頭でない側）のフォトセンサが黒になったら、はみ出しとみなして止まり、
  //   測り直し（M_POCKET_CHECK）に入る
  if (ms == M_POCKET_ENTRY || ms == M_POCKET_MOVE) {
    // ポケットでは、反対側のフォトセンサも自分の缶の円に乗る（前で取るときの後ろの組）。
    //   円と見分けられないので、テープとみなすのは「黒が続き、かつ推定位置が往復の線より
    //   テープ側に寄った」ときだけにする（実機のテープは y≈4 で黒になる）。線から外れたときは
    //   M_POCKET_MOVE の位置の判定（PK_LAT_MIN/MAX）で止まる
    //   【2026.12.17 缶基準】旧 py >= 11.0 を、線からの横のずれ（PK_LAT_TAPE）に置き換えた
    if (blackCount(-leadSide) < BOUNDARY_CONFIRM * 4) return false;
    if (pocketLat() > PK_LAT_TAPE) return false;
    Serial.println(F("# pocket boundary"));
    motionAbort(now);
    setState(M_POCKET_CHECK, now);
    return true;
  }
  int side = 0;
  if ((ms == M_GOTO_DRIVE || ms == M_BACKOFF || ms == M_ESCAPE) && mv == MV_DRIVE) side = mvDir;
  else if (ms == M_APPROACH) side = leadSide;
  if (side == 0 || ms == M_ESCAPE) return false;   // 戻っている最中は見ない
  if (blackCount(side) < BOUNDARY_CONFIRM) return false;
  // 【2026.12.16 ログ】円とみなした出来事は、黒が確定した最初の1回だけ出す（毎ループ出さない）
  bool firstBlack = blackCount(side) == BOUNDARY_CONFIRM;
  // 黒が円かもしれないとき（缶の近く）は境界にしない
  if (ms == M_APPROACH && (apClose || (apLastD > 0 && apLastD <= SLOW_ZONE_CM))) {
    if (firstBlack) LOGE(EV_BCIRC, 1);   // 【2026.12.16 ログ】
    return false;
  }
  // 【Rev.0.2】推定位置で円とみなすのは接近中だけにした。推定がずれていると、移動中に本物の境界を見逃して場外へ出るため
  if (ms == M_APPROACH && photoNearCircle(side)) {
    if (firstBlack) LOGE(EV_BCIRC, 2);   // 【2026.12.16 ログ】
    return false;
  }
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
    LOGE(EV_BNONE, d);     // 【2026.12.16 ログ】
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
        // 【2026.12.17 缶基準】目標は地図の座標（完了のたびに推定位置を地図へ置き直している）
        tgtX = CAN_X[target]; tgtY = CAN_Y[target];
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
        // 【2026.12.17 缶基準】狙うのは予定の位置（地図。首振りで測った位置に置き換わっている）
        motionTurnTo(bearingTo(tgtX, tgtY), now);
      } else if (motionDone()) {
        if (ENABLE_REAR_GRAB && lastCan >= 0 && !rearSkip) setState(M_REAR_SCAN, now);
        else setState(M_FRONT_SCAN, now);
      }
      break;

    case M_REAR_SCAN:                // 【2026.12.17 缶基準】後ろで取る動きは使っていない（ENABLE_REAR_GRAB=false）。
      setState(M_FRONT_SCAN, now);   //   地図で選ぶ matchCan を消したので、前の首振りへ進むだけにした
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
      // 【2026.12.17 缶基準】予定の位置（tgt）から win 以内の物だけを候補にし、いちばん近いものを選ぶ。
      //   直前に取った缶（lastM）のまわりは候補にしない（後ろにあるはずの缶を首振りの端で拾わないため）
      float win = wide ? WIN_WIDE_CM : WIN_CM;
      int iFound = -1;
      float eBest = win * win, dFound = 0;
      for (int i = 0; i < scN; i++) {
        float d = scD[i];
        if (d <= 0 || d > FRONT_MAX_CM) continue;
        float cx, cy;
        canPosFromScan(+1, scanAngle(i), d, cx, cy);
        float ex = cx - tgtX, ey = cy - tgtY;
        float e = ex * ex + ey * ey;
        if (e > eBest) continue;                       // 窓の外
        if (lastCan >= 0) {
          float sx = cx - lastMX, sy = cy - lastMY;
          if (sx * sx + sy * sy < SAME_CAN_CM * SAME_CAN_CM) continue;
        }
        eBest = e; iFound = i; dFound = d;
      }
      if (iFound >= 0) {
        bestTheta = scanCenter(iFound);
        bestD = dFound;
        canPosFromScan(+1, bestTheta, bestD, tgtX, tgtY);   // 選んだ位置を新しい目標にする
        grabbing = target;                                  // 取った缶は狙っていた target で決める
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
        motionTurnTo(ph + alignAngle(leadSide, bestTheta, bestD), now);   // 【Rev.0.7】side を渡す
      } else if (motionDone()) {
        setState(M_APPROACH, now);
      }
      break;

    case M_APPROACH: {               // 先頭側の距離センサだけを見ながら寄る
      if (entry) {
        apMiss = 0;
        apLastD = bestD;
        apClose = (bestD <= CLOSE_CM);
        apCloseSince = now;
        apLastPing = 0;
        apByCircle = false;            // 【Rev.0.2】
        apFar = (bestD > FAR_CM) && !apRescanned;  // 【Rev.0.2】【Rev.0.5】測り直しは缶ごとに1回まで
        apPulse = 0;                   // 【2026.12.16】小刻み押しは連続走行から始める
        apPulseN = 0;
        apFine = 0;                    // 角の缶の細かい測り直しもまだ
        apPulse = 0;                    // 【2026.12.16】小刻み押しは連続走行から始める
        apPulseN = 0;
      }
      unsigned long limit = (leadSide > 0) ? APPROACH_TIMEOUT_MS : REAR_TIMEOUT_MS;
      if (now - msEnter > limit) { Serial.println(F("# approach timeout")); approachFailed(now); break; }

      bool circle = blackCount(leadSide) >= CIRCLE_CONFIRM;
      // 完了: 先頭側のフォトセンサが円 かつ 距離が DONE_CM 以内（班共有資料）
      if (circle && (apClose || (apLastD > 0 && apLastD <= DONE_CM))) {
        stopMotors(now); apByCircle = true; nComplete[0]++; enterComplete(now, F("circle")); break;
      }
      // 【2026.12.16 作戦04】角の缶だけ、近くで1回だけ細かく測り直して向きを直す
      if (isCornerCan(grabbing) && apFine != 3) {
        if (apFine == 0) {
          if (apLastD > 0 && apLastD <= CORNER_RESCAN_CM) {
            stopMotors(now);
            LOGE(EV_CORNER_ST, 0);   // 【2026.12.16 ログ】
            scanStart(+1, CORNER_SCAN_DEG, CORNER_SCAN_STEP, now);
            apFine = 1;
            break;
          }
        } else if (apFine == 1) {                 // 首振りの結果から缶の向きを出す
          if (sc != SC_DONE) break;
          sc = SC_IDLE;
          int iB = -1;
          float dB = 999;
          for (int i = 0; i < scN; i++) if (scD[i] > 0 && scD[i] < dB) { dB = scD[i]; iB = i; }
          if (iB >= 0) {
            float th = scanCenter(iB);
            Serial.print(F("# corner rescan d=")); Serial.println(dB, 1);
            motionTurnTo(ph + alignAngle(+1, th, dB), now);
            apFine = 2;
          } else {
            apFine = 3;
          }
          break;
        } else if (apFine == 2) {                 // 向き直しが終わったら寄りを続ける
          if (!motionDone()) break;
          apFine = 3;
          break;
        }
      }
      // 【2026.12.16】小刻み押し: 押している / 止まるのを待っている
      if (apPulse == 1) {
        if (now - apPulseT >= PULSE_PUSH_MS) { apPulse = 2; apPulseT = now; stopMotors(now); }
        else setMotors(leadSide * PWM_MIN, leadSide * PWM_MIN);
        break;
      }
      if (apPulse == 2) {
        if (now - apPulseT < PULSE_SETTLE_MS) break;      // 止まるまで待つ
        if (now - lastPingMs < SONAR_GAP_MS) break;
        {
          float d2 = ping(leadSide);                       // 押す前に測り直す
          if (d2 > 0 && d2 <= apLastD + JUMP_CM) apLastD = d2;
          LOGE(EV_PULSE, d2);    // 【2026.12.16 ログ】
        }
        if (++apPulseN > PULSE_MAX) { Serial.println(F("# pulse max")); approachFailed(now); break; }
        apPulseT = now;
        apPulse = 1;                                       // もう一度押す
        break;
      }
      if (now - apLastPing < SONAR_APPROACH_MS || now - lastPingMs < SONAR_GAP_MS) break;
      apLastPing = now;
      float d = ping(leadSide);
      if (d < 0) break;   // 【Rev.0.5】センサが前の測定中。見失いには数えず、次の周期で測る
      bool valid = (d > 0) && (d <= apLastD + JUMP_CM);

      if (valid && d <= GUARD_CM) {           // 円が見えないまま缶に当たりそうなとき
        apLastD = d; stopMotors(now); nComplete[1]++; enterComplete(now, F("guard")); break;
      }
      if (apClose && !valid) {                // 近すぎて測れない。遅い速さで少しだけ寄る
        if (now - apCloseSince > CLOSE_CREEP_MS) { stopMotors(now); nComplete[2]++; enterComplete(now, F("creep")); break; }
        setMotors(leadSide * PWM_MIN, leadSide * PWM_MIN);
        break;
      }
      if (!valid) {
        if (++apMiss >= APPROACH_MISS_MAX) {
          Serial.println(F("# lost"));
          approachFailed(now);
        }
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
      // 【2026.12.16】缶の面まで PULSE_NEAR_CM まで来たら、連続で走らず小刻みに押す
      if (d <= PULSE_NEAR_CM) {
        LOGE(EV_PULSE_ST, d);   // 【2026.12.16 ログ】
        apPulseN = 0;
        apPulse = 2;                     // いったん止まって写真を見てから押す
        apPulseT = now;
        stopMotors(now);
        break;
      }
      int far = (leadSide > 0) ? PWM_CRUISE : PWM_BACK;
      // 【2026.12.16】最後の 12cm は PWM_MIN（18.3cm/s）で寄る
      int p = (d - DONE_CM > SLOW_ZONE_CM) ? far : ((d - DONE_CM > 12.0) ? PWM_SLOW : PWM_MIN);
      setMotors(leadSide * p, leadSide * p);
      break;
    }

    case M_COMPLETE:                 // 止まって LED とブザーを 2.2 秒
      if (entry) {
        stopMotors(now);
        digitalWrite(ALARM_pin, HIGH);
        // 【2026.12.17 缶基準】缶基準の基準合わせ。取った缶（数えで決めた grabbing）が地図の座標に
        //   来るように推定位置を置き直す。これは「地図を、測った缶に合わせて局所的に
        //   (測った位置−地図の位置) だけ平行移動する」のと同じなので、以後の目標は地図の座標
        //   （CAN_X/Y[target]、WP_X/Y[target]）のままでよい。
        //   円で止めたときは、先頭側のフォトセンサ（中心線から 3.03cm）が円の縁にあるとして r を出す
        //   （PF1 だけを見るので 13.3＋√(7²−3.03²)＝19.6cm）
        float hs = wrap360(ph + (leadSide > 0 ? 0 : 180));                // 先頭側が向いている向き
        float r = apByCircle ? PHOTO_OFFSET_CM + sqrt(CIRCLE_R_CM * CIRCLE_R_CM
                                                    - 3.03 * 3.03)
                             : sonarOffset(leadSide) + ((apLastD > 0) ? apLastD : DONE_CM) + CAN_R_CM;   // 【Rev.0.7】前後別
        float mx = px + r * sin(hs * DEG_TO_RAD), my = py - r * cos(hs * DEG_TO_RAD);
        float dh = 0;                 // 向きの直し（度）
        if (lastCan >= 0) {
          // 【2026.12.17 缶基準】前の缶（前の完了で地図の缶に置いた）から今の缶への向きを今の枠で見たものと、
          //   地図の同じ2缶の向きの差が、前の完了から積もった向きのずれ。その HEAD_FIX_GAIN 倍を戻す
          float bx = mx - lastMX, by = my - lastMY;
          if (bx * bx + by * by > 100) {          // 2缶が10cm以上離れているときだけ使う
            float e = wrap180((atan2(bx, -by) - atan2(CAN_X[grabbing] - CAN_X[lastCan],
                                                      -(CAN_Y[grabbing] - CAN_Y[lastCan]))) * RAD_TO_DEG);
            if (fabs(e) <= HEAD_FIX_MAX) dh = -HEAD_FIX_GAIN * e;
          }
        } else {
          // 前に取った缶が無い1番だけ、地図の缶への方向へ半分寄せる（今までの方式）
          dh = 0.5 * wrap180(bearingTo(CAN_X[grabbing], CAN_Y[grabbing]) - hs);
        }
        float hNew = wrap360(hs + dh);
        ph = wrap360(hNew - (leadSide > 0 ? 0 : 180));
        px = CAN_X[grabbing] - r * sin(hNew * DEG_TO_RAD);
        py = CAN_Y[grabbing] + r * cos(hNew * DEG_TO_RAD);
        lastMX = CAN_X[grabbing]; lastMY = CAN_Y[grabbing];   // 置き直したあとの枠での、取った缶の位置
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
        // 【2026.12.16 作戦04】1周目は 11番まで。11個そろったら、この BACKOFF のあとポケットへ入り、
        //   前で12番（まだ取っていないので10点）、そのあと後ろで11番…と交互に取る
        if (visitedMask == 0x07FF) {
          Serial.println(F("# all 12 -> pocket"));
          setState(M_POCKET_ENTRY, now);
          break;
        }
        if (leadSide > 0) {          // 前で取った: 次の番号の缶へ（1周目は 1〜11番の11個）
          target = (grabbing + 1) % 11;
          retries = 0;
          escapes = 0;               // 【Rev.0.2】
          rearSkip = false;
        }                            // 後ろで取った: 同じ経由点に戻って前の缶を取る
        apRescanned = false;         // 【Rev.0.5】
        leadSide = +1;
        setState(M_GOTO_TURN, now);
      }
      break;

    //--------------------------------------------------------------
    //  【2026.12.16 ポケット往復】12個そろったあとの往復
    //--------------------------------------------------------------
    case M_POCKET_ENTRY: {           // 12番を取った位置から、ポケットの姿勢へ移る（下の表の順に動く）
      const PocketLeg* plan = POCKET_ENTRY;
      if (entry) {
        pocketLeg = 0; pocketPhase = 0;
        // 【2026.12.17 缶基準】完了で推定位置を地図へ置き直しているので、11番・12番の予定の位置は
        //   地図の座標そのもの（11番は1周目の最後に取った缶で、地図の 11番に来ている）
        pkX[0] = CAN_X[POCKET_REAR_CAN];  pkY[0] = CAN_Y[POCKET_REAR_CAN];
        pkX[1] = CAN_X[POCKET_FRONT_CAN]; pkY[1] = CAN_Y[POCKET_FRONT_CAN];
        pocketLineUpdate();
      }
      switch (pocketPhase) {
        case 0: {                    // その区間の向きへ
          LOGE(EV_P_LEG, pocketLeg);   // 【2026.12.16 ログ】
          logLegOdo = odoDist;       // 【2026.12.16 ログ】区間で進んだ距離を出すため
          float dh = fabs(wrap180(plan[pocketLeg].h - ph));
          if (dh <= TURN_TOL_DEG) { pocketPhase = 2; break; }
          motionTurnTo(plan[pocketLeg].h, now);
          pocketPhase = 1;
          break;
        }
        case 1:
          if (motionDone()) pocketPhase = 2;
          break;
        case 2: {                    // 直進（向きだけの区間は進まない）
          const PocketLeg& L = plan[pocketLeg];
          if (L.axis == 0 && L.stopAt < 0.5) { pocketPhase = 4; break; }
          if (L.axis == 0) motionDrive(L.stopAt, L.dir, L.pwm, now);
          else motionDriveAxis(L.axis, L.stopAt, L.below != 0, L.dir, L.pwm, now);
          pocketPhase = 3;
          break;
        }
        case 3:
          if (motionDone()) pocketPhase = 4;
          break;
        default: {                   // 次の区間へ
          {                          // 【2026.12.16 ログ】区間の終わり（座標の軸は stopAt との差、距離は予定の残り）
            const PocketLeg& L = plan[pocketLeg];
            LOGE(EV_P_LEND, L.axis == 0 ? L.stopAt - (odoDist - logLegOdo)
                                        : (L.axis == 1 ? px - L.stopAt : py - L.stopAt));
          }
          pocketLeg++;
          if (pocketLeg >= POCKET_LEG_MAX) {
            leadSide = +1;           // 【2026.12.16 作戦04】前で12番から（まだ取っていない缶）
            grabbing = POCKET_FRONT_CAN;
            pocketFails = 0;
            pocketAlignPending = true;   // 入り口の x/y は道の誤差でずれるので、測ってから合わせる
            pocketPhase = 0;
            setState(M_POCKET_FIXD, now);
            break;
          }
          pocketPhase = 0;
          break;
        }
      }
      break;
    }

    case M_POCKET_FIXD: {            // 入ったときに、前後の距離から2円の交点で位置を出し、線を引き直す
      // 【2026.12.17 缶基準】前の首を12番・後ろの首を11番へ向けて1回ずつ測り（サーボは1個ずつ。
      //   片方を動かしたら 角度×SERVO_MS_PER_DEG＋余裕 だけ待つ）、2つの距離が取れたら pocketFix2 で
      //   位置を出す。取れない・交わらないときは今の推定のまま（線と推定で動く）
      switch (pocketPhase) {
        case 0: {                    // 前の首を12番へ（回せる範囲の端に丸める）
          int lim = SERVO_CENTER_F - SERVO_MIN_F;
          pocketAimTh = constrain((int)pocketServoTheta(+1), -lim, lim);
          int dh = abs(pocketAimTh - servoLastTheta[0]);
          pocketAimUntil = now;
          if (dh > 0) {
            servoWrite(+1, pocketAimTh);
            pocketAimUntil = now + (unsigned long)dh * SERVO_MS_PER_DEG + 120;
          }
          LOGE(EV_P_SERVO, pocketAimTh);   // 【2026.12.16 ログ】
          pocketPhase = 1;
          break;
        }
        case 1:
          if (!timeUp(now, pocketAimUntil) || now - lastPingMs < SONAR_GAP_MS) break;
          pocketFixDF = ping(+1);
          pocketPhase = 2;
          break;
        case 2: {                    // 後ろの首を11番へ（±60°に丸める）
          int lim = SERVO_CENTER_B - SERVO_MIN_B;
          pocketAimTh = constrain((int)pocketServoTheta(-1), -lim, lim);
          int dhh = abs(pocketAimTh - servoLastTheta[1]);
          pocketAimUntil = now;
          if (dhh > 0) {
            servoWrite(-1, pocketAimTh);
            pocketAimUntil = now + (unsigned long)dhh * SERVO_MS_PER_DEG + 120;
          }
          LOGE(EV_P_SERVO, pocketAimTh);   // 【2026.12.16 ログ】
          pocketPhase = 3;
          break;
        }
        case 3:                      // 後ろを1回だけ測り、2つの距離が取れたら2円の交点で位置を出す
          if (!timeUp(now, pocketAimUntil) || now - lastPingMs < SONAR_GAP_MS) break;
          pocketFixDR = ping(-1);
          if (!(pocketFixDF > 0 && pocketFixDR > 0)) pocketFixDF = pocketFixDR = 0;
          if (pocketFixDF > 0 && pocketFixDR > 0) pocketFix2();
          pocketPhase = 5;
          break;
        case 5: {
          pocketLineUpdate();
          float dy = -pocketLat();            // 今の dy（POCKET_Y − py）に合わせる。線より内側（y が大きい側）なら負
          LOGE(EV_P_FIXY, dy);   // 【2026.12.16 ログ】
          float xBack = pkX[0] + PK_S_BACK;
          if (fabs(dy) > POCKET_TRIM_TOL_CM) {
            pocketTrimDy = constrain(dy, -POCKET_TRIM_MAX_CM, POCKET_TRIM_MAX_CM);
            if (px > xBack + POCKET_ALIGN_CM) {   // まず pocketH のまま後ろ側（PK_S_BACK）へ戻る
              motionDriveAxis(1, xBack, true, -1, PWM_MIN, now);
              pocketPhase = 6;
            } else {
              pocketPhase = 7;
            }
          } else if (fabs(wrap180(pocketH - ph)) > TURN_TOL_DEG) {
            motionTurnTo(pocketH, now);         // 線の傾きに車体を合わせる
            pocketPhase = 11;
          } else {
            pocketPhase = 9;
          }
          break;
        }
        case 6:
          if (motionDone()) pocketPhase = 7;
          break;
        case 7:                      // 前へ進みながら線へ寄る向き（pocketH−15°: テープ側へ、+15°: 内側へ）
          if (!motionDone()) break;
          pocketTrimCm = fabs(pocketTrimDy) / sin(POCKET_TRIM_DEG * DEG_TO_RAD);
          LOGE(EV_P_TRIM, pocketTrimCm);   // 【2026.12.16 ログ】
          motionTurnTo(pocketH + (pocketTrimDy < 0 ? -POCKET_TRIM_DEG : POCKET_TRIM_DEG), now);
          pocketPhase = 8;
          break;
        case 8:
          if (motionDone()) { motionDrive(pocketTrimCm, +1, PWM_MIN, now); pocketPhase = 10; }
          break;
        case 10:
          if (motionDone()) { motionTurnTo(pocketH, now); pocketPhase = 11; }
          break;
        case 11:
          if (motionDone()) pocketPhase = 9;
          break;
        default:                     // 測り直しが終わった（向きは pocketH か、元のまま）
          leadSide = +1;               // 【2026.12.16 作戦04】前で12番から
          grabbing = POCKET_FRONT_CAN;
          setState(M_POCKET_ALIGNX, now);
          break;
      }
      break;
    }

    case M_POCKET_AIM:               // 先頭側の首を缶へ向ける（1個ずつ。向きが同じなら動かさない）
      if (entry) {
        float th = pocketServoTheta(leadSide);
        float dh = fabs(th - servoLastTheta[leadSide > 0 ? 0 : 1]);
        pocketAimUntil = now;
        if (dh > 1) {
          servoWrite(leadSide, (int)th);
          pocketAimUntil = now + (unsigned long)(dh * SERVO_MS_PER_DEG) + 120;
        }
        LOGE(EV_P_SERVO, th);   // 【2026.12.16 ログ】
        break;
      }
      if (!timeUp(now, pocketAimUntil) || now - lastPingMs < SONAR_GAP_MS) break;
      setState(M_POCKET_MEAS, now);
      break;

    case M_POCKET_MEAS:              // 缶までの距離を1回測り、推定位置を直してから動く
      if (now - lastPingMs < SONAR_GAP_MS) break;
      {
        float d = ping(leadSide);
        float px0 = px;              // 【2026.12.16 ログ】
        if (d > 0) { pocketLastD = d; pocketCorrectBySonar(leadSide, d); }
        LOGE(EV_P_MEAS, px0);
      }
      // 【2026.12.16】入った直後だけ、x を後ろ側の止まる位置へ合わせる。入り口の x は道の誤差で
      //   数cmずれるので、合わせないと12番の缶に近づきすぎる（12/16 の走行で衝突した）
      //   【2026.12.17 缶基準】合わせる先は、測った11番から PK_S_BACK の位置
      {
        float xBack = pkX[0] + PK_S_BACK;
        if (pocketAlignPending && fabs(px - xBack) > POCKET_ALIGN_CM) {
          bool below = (px > xBack);
          motionDriveAxis(1, xBack, below, below ? -1 : +1, PWM_MIN, now);
          pocketAlignPending = false;
          setState(M_POCKET_ALIGNX, now);
          break;
        }
      }
      pocketAlignPending = false;
      pocketStartOdo = odoDist;
      pocketSeenMs = 0;
      apPulse = 0;
      apPulseN = 0;
      setState(M_POCKET_MOVE, now);
      break;

    case M_POCKET_ALIGNX:            // x を、測った11番から PK_S_BACK の位置に合わせる（向きは pocketH のまま）
      if (entry) {
        float xBack = pkX[0] + PK_S_BACK;   // 【2026.12.17 缶基準】地図の座標ではなく測った11番から
        if (fabs(px - xBack) > POCKET_ALIGN_CM) {
          bool below = (px > xBack);
          motionDriveAxis(1, xBack, below, below ? -1 : +1, PWM_MIN, now);
        }
        break;
      }
      if (motionDone()) {              // 合わせ終わったら、首を向けて測ってから動く
        setState(M_POCKET_AIM, now);
      }
      break;

    case M_POCKET_MOVE: {            // PWM_MIN で前後に動き、写真の黒と距離の両方で完了にする
      if (entry) {                   // 【2026.12.16 ログ】往復の1回の始まり
        logSeenFirst = true;
        logStaleOnce = true;
      }
      bool photo = blackCount(leadSide) >= CIRCLE_CONFIRM;
      if (photo && pocketSeenMs != 0 && (now - pocketSeenMs) <= POCKET_SEEN_MS) {
        stopMotors(now);
        LOGE(EV_P_DONE, now - pocketSeenMs);   // 【2026.12.16 ログ】
        apLastD = pocketLastD;
        nComplete[3]++;
        apByCircle = true;           // 円で止めた（完了時の位置の直しは M_POCKET_COMPLETE では行わない）
        pocketFails = 0;
        setState(M_POCKET_COMPLETE, now);
        break;
      }
      if (photo && logStaleOnce) {   // 【2026.12.16 ログ】黒なのに近い読みが古くて完了にしなかった（1回目だけ）
        logStaleOnce = false;
        LOGE(EV_P_STALE, pocketSeenMs ? (float)(now - pocketSeenMs) : -1);
      }
      // 【仮】進み過ぎ、または位置がポケットから外れたら止めて測り直す（場外と缶への衝突を防ぐ）
      //   【2026.12.17 缶基準】判定は、測った缶からの差（線に沿った x の差と、線からの横のずれ）で行う
      bool over = (odoDist - pocketStartOdo > POCKET_MAX_CM);
      bool out = (leadSide > 0) ? ((px - pkX[1]) >= PK_S_FMAX) : ((px - pkX[0]) <= PK_S_BMIN);
      uint8_t why = (over ? 1 : 0) + (out ? 2 : 0);   // 【2026.12.16 ログ】
      float lat = pocketLat();
      if (lat < PK_LAT_MIN || lat > PK_LAT_MAX) { out = true; why += 4; }
      if (over || out) {
        stopMotors(now);
        LOGE(EV_P_OVER, why);   // 【2026.12.16 ログ】
        Serial.println(F("# pocket over -> check"));
        setState(M_POCKET_CHECK, now);
        break;
      }
      // 【2026.12.16 作戦04】小刻み押し（1周目の寄りと同じ仕組み）
      if (apPulse == 1) {
        if (now - apPulseT >= PULSE_PUSH_MS) { apPulse = 2; apPulseT = now; stopMotors(now); }
        else setMotors(leadSide * PWM_MIN, leadSide * PWM_MIN);
        break;
      }
      if (apPulse == 2) {
        if (now - apPulseT < PULSE_SETTLE_MS) break;
        if (now - lastPingMs < SONAR_GAP_MS) break;
        {
          float d2 = ping(leadSide);
          if (d2 > 0) { pocketLastD = d2; if (d2 <= POCKET_NEAR_CM) pocketSeenMs = now; }
          LOGE(EV_P_PULSE, d2);   // 【2026.12.16 ログ】
        }
        if (++apPulseN > PULSE_MAX) { Serial.println(F("# pocket pulse max")); setState(M_POCKET_CHECK, now); break; }
        apPulseT = now;
        apPulse = 1;
        break;
      }
      if (entry) break;              // 入った回は止まったまま（次のループから動く）
      if (now - lastPingMs >= SONAR_APPROACH_MS) {
        float d = ping(leadSide);
        if (d > 0) {
          pocketLastD = d;
          if (d <= POCKET_NEAR_CM) {
            pocketSeenMs = now;
            if (logSeenFirst) { logSeenFirst = false; LOGE(EV_P_SEEN, d); }   // 【2026.12.16 ログ】初めて近くに見た
          }
          if (d <= PULSE_NEAR_CM) {          // 近い: 押しに切り替える
            apPulseN = 0;
            apPulse = 2;
            apPulseT = now;
            stopMotors(now);
            break;
          }
        }
      }
      setMotors(leadSide * PWM_MIN, leadSide * PWM_MIN);
      break;
    }

    case M_POCKET_CHECK:             // 円が来なかった: 前後の距離で位置を測り直し、y を直してからもう一度
      if (entry) {
        pocketFails++;
        Serial.print(F("# pocket check ")); Serial.println(pocketFails);
        if (pocketFails > 200) pocketFails = 0;   // 飽和させるだけ（回数は記録用）
        pocketAlignPending = true;
        pocketPhase = 0;
        setState(M_POCKET_FIXD, now);
      }
      break;

    case M_POCKET_COMPLETE:          // 2.2秒＋余裕。そのあと下がらずに反対側へ
      if (entry) {
        stopMotors(now);
        digitalWrite(ALARM_pin, HIGH);
        pocketFails = 0;
        // 位置の直しはしない。【2026.12.17 缶基準】pkX/pkY が測った缶の位置なので、
        //   地図から選び直す必要がない。x は次の M_POCKET_AIM で測る距離から直す
        nDone++;
        if (grabbing != lastCan) {
          if (!(visitedMask & (1 << grabbing))) { score += 10; visitedMask |= (1 << grabbing); }
          else score += 2;
        }
        lastCan = grabbing;
        Serial.print(F("# pocket can ")); Serial.print(grabbing + 1);
        Serial.print(F(" side=")); Serial.print(leadSide);
        Serial.print(F(" d=")); Serial.print(apLastD, 1);
        Serial.print(F(" [circle=")); Serial.print(nComplete[0]);
        Serial.print(F(" guard=")); Serial.print(nComplete[1]);
        Serial.print(F(" creep=")); Serial.print(nComplete[2]);
        Serial.print(F(" pocket=")); Serial.print(nComplete[3]);
        Serial.print(F("] pose=")); Serial.print(px, 1); Serial.print(',');
        Serial.print(py, 1); Serial.print(','); Serial.println(ph, 0);
        Serial.print(F("# score=")); Serial.print(score);
        Serial.print(F(" n=")); Serial.println(nDone);
      } else if (now - msEnter >= STOP_SETTLE_MS + STOP_MS) {
        digitalWrite(ALARM_pin, LOW);
        leadSide = -leadSide;        // 反対側の缶へ
        grabbing = pocketCanOf(leadSide);
        setState(M_POCKET_AIM, now);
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
  Serial.begin(SERIAL_BAUD);   // 【2026.12.16 ログ】ログを出すときは 500000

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
  servoWrite(+1, 0);
  delay(400);
  servoB.attach(SERVO_B_pin, 800, 2200);
  servoWrite(-1, 0);
  delay(400);

  // 【Rev.0.5】版と MODE を出す。文字が化けるときはシリアルモニタの速度が SERIAL_BAUD になっていない
  Serial.print(F("strategy_04_pocket Rev.0.2 start MODE="));   // 【2026.12.16 Rev.0.2（作戦04）ログ】
  Serial.print(MODE);
  Serial.println(F(" (0=RUN 1=SENSOR 2=CAL_STRAIGHT 3=CAL_TURN)"));
  if (LOG_ON) {                // 【2026.12.16 ログ】H 行（どのビルドか。定数はこのビルドのソースを見る）
    Serial.print(F("H,strategy_04_canrel,0.3,"));   // 【2026.12.17 缶基準】ログで版を見分けるため
    Serial.print(MODE); Serial.print(','); Serial.print(SERIAL_BAUD);
    Serial.println(F("," __DATE__ " " __TIME__));
  }

  // if (MODE != MODE_SENSOR) digitalWrite(STBY, HIGH);   // 【Rev.0.3】JP1 短絡のため不要

  unsigned long now = millis();
  lastOdoMs = lastMotorMs = lastLoopMs = calT = logTNext = now;   // 【2026.12.16 ログ】logTNext
  setState(M_WAIT_START, now);
}

void loop() {
  unsigned long now = millis();

  // 1ループが長すぎたら、止めて状態をやり直す（止まったままだと打ち切られる）
  unsigned long loopDt = now - lastLoopMs;
  lastLoopMs = now;
  if (loopDt > logLoopMax) logLoopMax = loopDt > 255 ? 255 : loopDt;   // 【2026.12.16 ログ】T 行の窓の最大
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
      if (!LOG_ON && now - lastPrintMs >= PRINT_MS) {   // 【2026.12.16 ログ】ログを出すときは下の T 行が代わり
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
  // 【2026.12.16 ログ】T 行。ポケット往復の間は 20ms、それ以外は 50ms
  if (LOG_ON && MODE == MODE_RUN && timeUp(now, logTNext)) {
    logTNext = now + (ms >= M_POCKET_ENTRY ? LOG_T_POCKET_MS : LOG_T_MS);
    logT();
  }
}
