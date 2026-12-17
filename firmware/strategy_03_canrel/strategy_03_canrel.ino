#include "Arduino.h"
#include "Servo.h"
#include "plan.h"     // 手順表（sim/plan_to_fw.py が作る。作戦ごとに差し替える）
#include "config.h"   // 作戦設定（作戦ごとのフラグと定数。作戦のスケッチの先頭に置く）
//==================================================================
//  探索ロボット F3班 手順表実行エンジン（統合版・缶基準版）
//  Arduino UNO
//
//  2026.12.16  Rev.0.1  作戦07 用に新規。robot_main Rev.0.6 のハード回り（モータ・オドメトリ・
//              サーボ・首振り・接近・円の検知・境界の扱い・完了動作）を土台にし、作戦の部分だけを
//              「計画の手順表（plan.h）を順に実行する」形に置き換えた。
//  2026.12.16  Rev.1.0  作戦03・05・06・08 の作業者がそれぞれ写して直したエンジンを 1 本に統合した。
//              直しはすべてこのファイルに入れ、作戦ごとの違いは config.h（フラグと定数）と
//              plan.h（手順表）だけにした。統合で 1 つにしたもの:
//              ・旋回の前に動く向き（nudge）… 03 は無し、05 は「回るあいだの余裕」、06 は
//                「テープと缶の余裕」、08 は「余裕＋動いた先からの走路」。1 つの判定にまとめた
//              ・当たり判定 … 08 のタイヤ込み（bodyClearance）、06 の缶との距離（canDist2）を両方入れた
//              ・直進中の向き保持 … 05 と 08 で別々だった（PWM の係数が 4.0/0.3）。1 つにした
//              ・姿勢の寄り直し … 03 の「向いたあとのやり直し」と 05 の「走ったあとの寄り直し」を
//                1 つの回数（poseFix）でまとめた
//              ・「テープのそばでは回さない」… 05 の ALIGN の見送りと寄り直しの見送りを入れた
//              ・そのほか 03 の停止中の測定（PREMEASURE_DURING_STOP）、06 の缶から離れる動き、
//                08 の手前で向きを合わせる動き（FACE_BACK）をフラグ付きで入れた
//  2026.12.16  Rev.1.1  完了を「先頭側のフォトセンサが円（CIRCLE_CONFIRM 回連続の黒）AND 先頭側の
//              距離センサが缶を近くに見ている」だけにした（実施要項 p1、docs/RULES.md 1.4）。
//              距離だけ・計画の距離だけ・時間切れで完了する分岐（旧 plan / noecho / far read /
//              guard / creep）をやめ、計画の止まる位置を「小刻み押しを始める位置」に使って、
//              写真が黒になるまで PWM_MIN で押す→ブレーキ→待つ→写真と距離を見る、をくり返す
//              （作戦04 の手本）。押しても写真が来なければ測り直す。旋回を止めたあと、推定の向きが
//              目標から外れていたら回り直す（作戦04 の mvWasTurn）。完了理由ごとの回数をシリアルに出す
//  2026.12.17  Rev.1.2  缶基準版（strategy_06_canrel として新規）。元は strategy_07_alternate Rev.1.1。
//              「缶基準」を足した。地図（CAN_X/CAN_Y と plan.h の姿勢）は「次の缶はだいたいこの辺」の
//              目安にし、向かう先は毎回、首振りで測った缶の位置で決める。測った缶の位置と地図の位置の
//              差（缶ごとのずれ）を覚え、缶の予想位置を canEX/canEY（地図＋ずれ）にし、手順の姿勢も
//              そのずれだけずらす（向きは変えない）。首振りの読みは、予想位置のいちばん近い缶に
//              割り当てる（CANREL_WIN_CM・CANREL_WIN_DEG）。完了時は測った位置のずれを記録し、推定位置を
//              地図へ寄せる直し（POS_FIX_ON）はしない。境界は、先に先頭側の距離センサで物（円）を見る。
//              ずれは完了時の測り（先頭側の向き×最小の読み）から取り、CANREL_DEADBAND_CM 未満は 0 とみなす。
//              缶基準と別に、場外を防ぐ直しを 2 つ入れた（フラグなし）: 動いた先がテープに近すぎる向きへは
//              回る前に動かない（nudgeDirForTurn）、飛ばし続けても車体の角が場外に出る旋回はしない（M_POSE_TURN）。
//              このスケッチは缶基準専用（CAN_RELATIVE_ON の既定 true）。false でも上の 2 つの直しが入るので、
//              Rev.1.1 と同じ動きにはならない
//  2026.12.17  Rev.1.3  缶基準 v2【2026.12.17 缶基準 v2】。完了時に測った「缶の位置 − 地図」のずれを、
//              推定位置の誤差（共通分）と缶の置き方のずれ（残り）に分けた。直近 CANREL_FIX_N 個の
//              （ずれ − その缶の置き方のずれ）の中央値を共通分とし、px,py をその分だけ直す
//              （CANREL_FIX_MAX_CM で上限、CANREL_FIX_DEAD_CM 未満は直さない）。残りは canOffX/Y に
//              記録し、canEX/canEY は測った缶だけ地図＋残り。手順の姿勢をずらすとき、テープとの余裕が
//              計画の姿勢より小さくなる姿勢では、ずらす量を半分ずつ減らす（場外防止を優先）。
//              CANREL_FIELD_SHIFT は廃止（テープの判定はずらさない）
//  2026.12.17  Rev.1.4  缶基準 v3【2026.12.17 缶基準 v3】。v2 の「完了時の測りで推定位置を直す」を弱めた。
//              (1) 候補が CANREL_FIX_NMIN 個たまるまで推定位置も缶の置き方のずれも直さない（1 個目の測りは
//              推定の誤差と缶のずれが区別できず、±1〜2cm の往復になる）。(2) 直す量は共通分の
//              CANREL_FIX_GAIN 割だけ、CANREL_FIX_DEAD_CM 未満は直さない。2 つの缶の測った位置のベクトルで
//              向きを直す方法も試したが、sim で良くならず（(a) 156→60）、フラッシュにも入らない（MODE_RUN 33028
//              バイト）ので入れていない。シリアルの「# canrel mismatch」は消した（取り違えは sim の
//              events.jsonl で数える）。「# canrel」の表示も短くした（フラッシュの余裕）
//  2026.12.17  Rev.1.5  缶基準 v4【2026.12.17 缶基準 v4】。(1) 旋回中も境界を見る。姿勢に着いた直後の
//              POSE_FACE の旋回で場外に出ていた（t10 j2_s1 の 26.5 秒）。POSE_TURN・POSE_FACE の旋回中は、
//              推定の車体の角の余裕が回り始めたとき（mvClear0）より減って WALL_GUARD_CM を切ったら止め、
//              回り始めた向きへ回し戻す（TURN_GUARD_ON）。旋回中のフォトセンサの黒は使わない（sim で 221 回
//              すべて円の上だった）。nudge・逃げの直進はフォトセンサも見る。飛ばし続けたあとでも、回ると角が
//              場外に出る向き直し（POSE_FACE）はしない（POSE_TURN と同じ「turn out」）。
//              (2) テープ際で回れないときの逃げ。回ると角がテープの外に出る（turnMarginAt < 0）のが続けて
//              TURN_BLOCK_FOR_ESCAPE 回になったら、awayDir（壁から遠ざかる前後）へ 6cm 走る（走った先の車体の
//              余裕が TAPE_ESCAPE_GAIN_CM 以上増えるときだけ、TAPE_ESCAPE_TRIES 回まで）。だめなら ESCAPE と同じく
//              awayDir 側へ ESCAPE_CM 戻る。これが無いと NUDGE 6cm の往復と飛ばしを 180 秒続けた
//              （t10 j4_s1 で 473 回・j2_s6 で 488 回）。向きを ±10〜30° 変えてから走る逃げはフラッシュに入らない。
//              (3) WALL_GUARD_CM を config.h から上書きできるようにした（WALL_GUARD_CM_V）。
//              (4) 細かいシリアル表示は LOG_DETAIL_ON（既定 false）のときだけ出す（08 のフラッシュの余裕）
//
//  ■ 何をするか
//    plan.h の手順を先頭から順に実行する。1 手順は次のとおり。
//      1) その手順の姿勢（経由点があれば経由点から）へ「向く→走る→向く」で動く
//      2) 着いたら、取る側（前 F / 後ろ B）のサーボで缶を ±PLAN_SCAN_HALF_DEG 測り直す
//      3) 測った向きへ向きを合わせ（alignAngle）、その側を先頭に缶へ寄る
//      4) その側のフォトセンサが円に入り（CIRCLE_CONFIRM 回連続の黒）、距離センサも缶を近くに
//         見ているときだけ止まる。計画の止まる位置では足りないので、そこから PWM_MIN で小刻みに
//         押して写真を確かめる（缶に当てずに写真で止まるため）
//      5) 2.2 秒 LED・ブザー。測った缶の位置で推定位置を直す（robot_main の方法）
//      6) 次の手順へ。表の最後まで来たら PLAN_LOOP_FROM の手順に戻る
//    移動は毎回、そのときの推定位置から目標姿勢までの「向く→走る→向く」を計算し直す。
//    1 手順ごとに缶を測って位置を直すので、ズレを持ち越さない。
//
//  ■ 作戦ごとに変えるもの（このファイルは変えない）
//    ・plan.h      … 手順表。sim/plan_to_fw.py が results.json から作る（手で直さない）
//    ・config.h    … 作戦設定（フラグと定数）。手で書く。作戦のスケッチのフォルダに置く
//    このエンジン（strategy_06_canrel）を写して、缶基準の作戦のスケッチを作る（エンジンは 1 バイトも
//    変えない）:
//      cd sim
//      python plan_to_fw.py --strategy <作戦キー> --results <results.json> ^
//          --config config/measured_20261216.yaml --loop-from <N> ^
//          --sketch-dir ../firmware/<作戦のフォルダ> ^
//          --engine ../firmware/strategy_06_canrel/strategy_06_canrel.ino
//    写し先の例: strategy_06_canrel（このファイル）・strategy_03_canrel・strategy_08_canrel。
//    作戦ごとのキー・--loop-from・--title・--name は 作戦/NN_.../README.md の
//    「ファームウェア」節に書いてある（そのまま写して使う）。
//    同じ手順表でも、このファイルのコピーが 1 バイトでも違うと plan_to_fw.py は写し直すので、
//    エンジンを直したら缶基準の作戦すべてで上のコマンドを流し直すこと。
//
//  ■ config.h の設定（名前はこのファイルの同じ名前の宣言を見ること）
//    機能のフラグ（0/1 ではなく bool）:
//      PREMEASURE_DURING_STOP  停止中に次の缶を測る（作戦12s）
//      POS_FIX_ON              完了時に缶までの距離で推定位置を直す
//      POSE_CREEP_ON           近い目標へは向きを変えずに前後で寄る
//      POSE_FIX_ON             走ったあと、計画の姿勢から離れていたら寄り直す
//      POSE_RETRY_ON           向いたあと、計画の姿勢から離れていたら「向く→走る→向く」をやり直す
//      FACE_BACK_ON            最後に大きく回す所は、先に軸へ下がってから向きを合わせる
//      BACKOFF_ON              取ったあと缶から離れてから次の手順へ
//      CAN_CLEAR_ON            旋回・寄りで缶との距離も見る
//      CLEAR_TIRES             場外・缶までの余裕にタイヤの外側の角も入れる
//      STEER_ON                直進中に向きを戻す
//      ALIGN_KEEP_ON           向き合わせ・寄り直しがテープに近づくときは計画の向きを使う
//      APPROACH_COAST_ON       寄りは滑る分を引いて手前で止める
//      NUDGE_ON_FACE           向きを合わせる前にも 6cm 動いて回りやすくする（走った先の姿勢がずれる）
//      NUDGE_ALWAYS            回りにくいときは、余裕が良くならなくても 6cm 動いてから回る
//      NUDGE_PATH_CHECK        動いた先から目標までの道も、テープから離れていることを確かめる
//      NUDGE_BY_CENTER         回る前に動く向きを「フィールドの中心へ」で決める（最初のエンジンの決め方）
//      PATH_STEP_ASIDE_ON      走る道がテープに近いとき、飛ばす前に 6cm 動いてやり直す
//      SKIP_IF_TURN_BLOCKED    2 回動いても回れないとき、回らずにその手順を飛ばす
//      SCAN_BY_MAP_ON          首振りの中心を、地図の缶の予想方向にする
//      SCAN_NEED_RANK0         首振りは「狙う缶」の読みだけを使う（別の缶で寄らない）
//      CAN_RELATIVE_ON         【缶基準】地図は目安にし、測った缶の位置で向かう先を決める（既定 true）
//      SETTLE_STOP_CMS         止まったあと車輪の速さがこれ以下になるまで待つ（0 で待たない）
//    数値: TURN_PRESTOP_RATIO / TURN_TOL_DEG / TURN_MARGIN_CM / PATH_MARGIN_CM / NUDGE_GAIN_CM /
//      TURN_MARGIN_LOOP_CM / PATH_MARGIN_LOOP_CM（往復の区間だけ別の余裕にする。作戦06 用）/
//      NUDGE_MAX / TURN_CAN_MIN_CM / STEER_GAIN / STEER_PWM_MAX / POSE_FIX_TOL_CM / POSE_TOL_CM /
//      POSE_TOL_DEG / POSE_FIX_MAX / POSE_CREEP_CM /
//      BACKOFF_CM / BACKOFF_NEAR_CM / FACE_BACK_MIN_DEG / FACE_BACK_CM / PRE_MATCH_CM /
//      ALIGN_MIN_AP_CM / SETTLE_MAX_MS /
//      CANREL_WIN_CM / CANREL_WIN_DEG / CANREL_OFF_MAX_CM / CANREL_DONE_EXCL_CM /
//      CANREL_FIX_N / CANREL_FIX_MAX_CM / CANREL_FIX_DEAD_CM / CANREL_DEADBAND_CM（缶基準のときだけ）/
//      CANREL_FIX_GAIN_V / CANREL_FIX_NMIN_V（v3）/
//      WALL_GUARD_CM_V / TURN_BLOCK_FOR_ESCAPE / TAPE_ESCAPE_TRIES / TAPE_ESCAPE_GAIN_CM / LOG_DETAIL_ON（v4）
//    小刻み押し（このファイルで既定値を決め、config.h に同じ名前を書けば作戦ごとに変えられる）:
//      PULSE_NEAR_CM（この読み以下で押しに切り替える）/ PULSE_PUSH_MS（1回に押す時間）/
//      PULSE_SETTLE_MS（ブレーキ後に止まるのを待つ時間）/ PULSE_MAX（押す回数の上限）
//    値を決めた理由（sim の走行の数字）は config.h と 作戦/NN_.../README.md に書いてある。
//
//  ■ 使う値の出どころ（AGENTS.md の印）
//    【実測 12-16】2026-12-16 に実機で測った値（docs/ROBOT.md・docs/FIELD.md）
//    【計算】実測値から計算した値
//    【資料】班共有資料・配布資料・手引きの値
//    【仮】実測していない仮の値（実機で測って置き換える）
//    【要確認】TA やスタッフに確認が必要な点
//
//  ■ もとにした資料
//    ・firmware/robot_main/robot_main.ino Rev.0.6（ピン・モータ・センサ・状態遷移の書き方）
//    ・配布サンプル sketch1(超音波) / sketch2(フォトセンサ) / sketch5(モータ) / sketch6(サーボ Rev.4)
//
//  ■ 配布サンプルから変えたところ（robot_main と同じ）
//    ・delay() で待たず、millis() で時間を見て状態を進める（setup() の中だけ delay を使う）
//    ・超音波は while 待ちではなく pulseIn にタイムアウトを付けた（100cm 打ち切り）
//    ・AVR のポート直接書き込みではなく digitalWrite を使う
//    ・シリアルは 115200bps。シリアルモニタの速度を合わせること
//
//  ■ 使い方
//    下の MODE を切り替えて書き込む。最初は MODE_SENSOR（モータは回らない）。
//      MODE_RUN           本番（plan.h の手順で走る）
//      MODE_SENSOR        センサの値を表示するだけ。モータは止めたまま
//      MODE_CAL_STRAIGHT  CAL_DIST_CM だけ前進→後退。実際の距離と曲がり方を測る
//      MODE_CAL_TURN      その場で 360° 回る（推定）。実際の角度を測る
//    サーボ 2 個は同時に動かさない（5V が下がって Arduino がリセットするおそれ）。
//    前進と後退の切り替えにはブレーキ 50ms を挟む（stepToward）。PWM の変化は 10ms あたり 20 以下。
//==================================================================

//------------------------------------------------------------------
//  動作モード
//------------------------------------------------------------------
#define MODE_RUN           0  // 本番（手順表で走る）
#define MODE_SENSOR        1  // センサの値を表示するだけ。モータは止めたまま
#define MODE_CAL_STRAIGHT  2  // CAL_DIST_CM だけ前進→後退。実際の距離と曲がり方を測る
#define MODE_CAL_TURN      3  // その場で 360° 回る（推定）。実際の角度を測る

const uint8_t MODE = MODE_SENSOR;

//------------------------------------------------------------------
//  ピン割り当て（【実測 12-16】robot_main Rev.0.6 と同じ。docs/ROBOT.md の表から変えない）
//------------------------------------------------------------------
#define M1_PWM      5   // 右モータ 速度
#define M1_IN1     14   // 右モータ 方向（A0）
#define M1_IN2     15   // 右モータ 方向（A1）
#define M2_PWM      6   // 左モータ 速度
#define M2_IN1     16   // 左モータ 方向（A2）
#define M2_IN2     17   // 左モータ 方向（A3）
// #define STBY     3   // Rev.0.3: JP1 短絡で STBY は常に High。Arduino にはつながない（D3 は空き）
#define SERVO_F_pin 10  // 前のサーボ
#define SERVO_B_pin  9  // 後ろのサーボ
#define Trig_F     12   // 前の距離センサ
#define Echo_F     13
#define Trig_B     19   // 後ろの距離センサ（A5）
#define Echo_B     11
// 【2026.12.16 前後入れ替え】MODE_SENSOR で1個ずつ黒を当てて確かめた。前の距離センサ側で D8・D7、
//   後ろで D4・D2 が反応したので、配線はそのままでピンを入れ替えた（前左 D8、前右 D7、後左 D4、後右 D2）
#define PF1_pin     8   // 前の左のフォトセンサ【2026.12.16 2→8】
#define PF2_pin     7   // 前の右のフォトセンサ【2026.12.16 4→7】
#define PB1_pin     4   // 後ろの左のフォトセンサ【2026.12.16 7→4】
#define PB2_pin     2   // 後ろの右のフォトセンサ【2026.12.16 8→2】
#define ALARM_pin  18   // ブザーとLED（A4, DA1, 2SK4150 のゲート）

//------------------------------------------------------------------
//  定数。全作戦で同じ値。作戦で変える値は config.h にある
//  【実測】は実機で測った値、【資料】は班共有資料・手引き、【仮】は実測で置き換える値
//------------------------------------------------------------------
// --- モータ ---
const int PWM_MAX       = 230;  // 【手引き】VM3.3V、FA-130定格3V なので約90%から
const int PWM_MIN       = 100;  // 【手引き】これ未満は止まりやすい
const int PWM_CRUISE    = 200;  // 【仮】巡航
const int PWM_SLOW      = 130;  // 【仮】缶の手前、移動の終わり
const int PWM_BACK      = 150;  // 【仮】後退
const int PWM_TURN      = 150;  // 【仮】その場旋回（MODE_CAL_TURN で使う）
const int PWM_TURN_SLOW = 110;  // 【仮】手順の移動の旋回。いつも遅いほうで回る（下の説明）
const int PWM_RAMP      = 20;   // 【資料】10msあたりの PWM の変化の上限
const unsigned long MOTOR_TICK_MS    = 10;  // 【資料】モータ指令の更新周期
const float MOTOR_TAU_MS = 40.0;   // 【仮】車輪が指令の速さになるまでの時定数（加速）
const float COAST_TAU_MS = 60.0;   // 【仮】指令を切ってから止まるまでの時定数（推定の積算に使う）
const unsigned long REVERSE_BRAKE_MS = 50;  // 【資料】前進と後退の切り替えに挟むブレーキ

// 左右の補正（%）。【資料】1mまっすぐ走らせて前進・後退それぞれで決める
const int TRIM_L_FWD = 100, TRIM_R_FWD = 100;
const int TRIM_L_BACK = 100, TRIM_R_BACK = 100;
// 前進の指令で逆に回るモータを true にする（配線とギアボックスの向きしだい）
const bool INVERT_L = true;   // 【実測 12-16】IN1=High（前進の指令）で左右とも後ろに回った（test_pulse 8a）
const bool INVERT_R = true;   // 【実測 12-16】同上

// 速さの表（PWM → cm/s）。【実測 12-16】8b（PWM150 で 28.3cm/s）。230 は 150→200 の傾きで伸ばした【計算】
const int   SPEED_PWM[] = {90, 100, 150, 200, 230};
const float SPEED_CMS[] = {0.0, 18.3, 28.3, 36.7, 41.7};
const int   N_SPEED = sizeof(SPEED_PWM) / sizeof(SPEED_PWM[0]);
// 実効トレッド（cm）【計算 12-16】その場で回る 約300°/s（p150）と直進 28.3cm/s（p150）から
//   TRACK_CM = 2 × 28.3 ÷ (300°/s を rad/s にした値) = 10.8。MODE_CAL_TURN で測って直す
const float TRACK_CM = 10.8;

// --- 車体と缶の形 ---
const float SONAR_OFFSET_F_CM = 11.5;  // 【実測 12-16】回転中心から前の距離センサの面まで
const float SONAR_OFFSET_B_CM = 10.3;  // 【実測 12-16】回転中心から後ろの距離センサの面まで
const float PHOTO_OFFSET_CM = 13.3;    // 【実測 12-16】回転中心からフォトセンサまで（前後とも）
const float HL_F_CM         = 15.0;    // 【実測 12-16】回転中心から前の端まで
const float HL_R_CM         = 14.5;    // 【実測 12-16】回転中心から後ろの端まで
const float HW_CM           = 4.6;     // 【実測 12-16】板の半幅（全幅 9.2）
// タイヤ（【実測 12-16】中心どうし 9.45・長さ 5.6・幅 2.25）。板の幅より外に出るので、
//   場外までの余裕を見るときは板だけでなくタイヤの外側の角も見る（シミュレーターと計画も同じ）
const float TIRE_C_CM        = 4.725;  // 【実測 12-16】回転中心からタイヤの中心まで
const float TIRE_HALF_LEN_CM = 2.8;    // 【実測 12-16】タイヤの長さの半分
const float TIRE_HALF_WID_CM = 1.125;  // 【実測 12-16】タイヤの幅の半分
const float CAN_R_CM        = 3.25;    // 【資料】缶の直径6.5cm
const float CIRCLE_R_CM     = 7.0;     // 【資料】円形シートの半径
const float CAN_NEAR_CM     = 25.0;    // 【計算】缶との距離を見る範囲（車体の最長 15.19 + 缶 3.25 + 余裕）

// --- 判定のしきい値（全作戦で同じ）---
const float DONE_CM        = 8.0;   // 【資料】完了の距離（約8cm、要実測）
const float GUARD_CM       = 3.0;   // 【仮】円が見えなくてもこれより近ければ止まる（缶に当てない保険）
const float CLOSE_CM       = 10.0;  // 【仮】これより近いと超音波が不安定になるので惰性で寄る
const float SLOW_ZONE_CM   = 20.0;  // 【資料】残り20cm以下は寄りの速さ
const float FRONT_MAX_CM   = 80.0;  // 【資料は25〜70cm】缶を探す距離の上限
const float JUMP_CM        = 15.0;  // 【仮】接近中に前回より急に遠くなったら見失ったとみなす
const float MATCH_CM       = 12.0;  // 【仮】測った缶の位置と地図の缶の位置のずれの許容
const float CIRCLE_IGNORE_CM = CIRCLE_R_CM + 6.0;  // 【仮】フォトセンサが缶の中心からこれ以内なら黒は円とみなす
const float BOUNDARY_SONAR_CM = 15.0; // 【仮】黒を踏んだとき先頭側でこれより近くに物があれば円とみなす
const float WIDE_NEAR_CM   = 20.0;  // 【仮】広い首振りで、地図と合わなくてもこれより近ければ缶とみなす
const float SCAN_SAME_CM   = 1.5;   // 【仮】首振りでいちばん近い距離からこの差以内なら同じ缶とみなす
const float CORR_MAX_CM    = 20.0;  // 【仮】完了時に、測った缶の位置から地図の缶を選び直す範囲
const float ESCAPE_CM      = 8.0;   // 【仮】境界を踏んだときに戻る距離
const float POSE_NEAR_CM   = 1.0;   // 【仮】目標姿勢までこれより近ければ、走らずに向きだけ合わせる
const float APPROACH_MARGIN_CM = 6.0; // 【仮】計画の寄る距離に足してよい余裕（これより走ったら測り直す）
const float POS_FIX_CM         = 1.5;  // 【仮】完了時に推定位置を直す量の上限
const float POS_FIX_TRIGGER_CM = 2.0;  // 【仮】缶までの距離がこれ以上ずれていたら推定を寄せる（POS_FIX_ON）

// --- 缶へ寄る最後の小刻み押し（作戦04 の手本）---
// 【2026.12.16 Rev.1.1】完了は「先頭側のフォトセンサが円（CIRCLE_CONFIRM 回連続の黒）」AND
//   「先頭側の距離センサが缶を近くに見ている」のときだけにする（実施要項 p1、docs/RULES.md 1.4）。
//   フォトセンサは前端から 1.7cm しか内側にないので、写真が黒になった所で止めても前端と缶の面は
//   最大 1.36cm しかない（docs/COMMON.md 第3節）。連続で寄ると止まり際の惰性（PWM_MIN で約1cm）で
//   缶に当たるため、計画の止まる位置から先は、押す→ブレーキ→待つ→写真と距離を見る、をくり返す。
//   押しながらは距離を測れない（ping が 6.5ms 待つ）ので、必ず止めてから測る。
//   値は config.h に同じ名前を書けば作戦ごとに変えられる（書かなければ下の既定値）。
#ifndef PULSE_NEAR_CM
#define PULSE_NEAR_CM 7.0f        // 【仮】この読み以下になったら連続で走らず押しに切り替える
#endif
#ifndef PULSE_PUSH_MS
#define PULSE_PUSH_MS 40          // 【仮】1回に押す時間（PWM_MIN で約0.7cm＋ブレーキで約1.1cm）
#endif
#ifndef PULSE_SETTLE_MS
#define PULSE_SETTLE_MS 200       // 【仮】ブレーキをかけてから写真と距離を読むまで（車体が止まるのを待つ）
#endif
#ifndef PULSE_MAX
#define PULSE_MAX 15              // 【仮】押す回数の上限。超えても写真が来なければ完了せず測り直す
#endif

// --- 缶基準（【2026.12.17 缶基準】缶基準のときだけ使う）---
// 地図（CAN_X/CAN_Y と plan.h の姿勢）は「次の缶はだいたいこの辺」の目安にし、向かう先は毎回、
//   首振りで測った缶の位置で決める。地図と実物が 12〜20cm ずれても取り違えないため。
//   12cm では地図と実物のずれ 12〜20cm で取り違えるので、窓を CANREL_WIN_CM まで広げ、その代わり
//   読みを「いちばん近い予想位置の缶」に割り当てて隣の缶（41cm 間隔）と取り違えないようにする
#ifndef CAN_RELATIVE_ON
#define CAN_RELATIVE_ON true         // 【仮】缶基準で走る（このスケッチは缶基準専用。false で今までと同じ動き）
#endif
#ifndef CANREL_WIN_CM
#define CANREL_WIN_CM 20.0f          // 【仮】測った缶を、予想位置がこれ以内の缶に割り当てる（今の MATCH_CM 12 の代わり）
#endif
#ifndef CANREL_WIN_DEG
#define CANREL_WIN_DEG 30.0f         // 【仮】読みの向きが予想の向きからこれ以内なら狙う缶とみなす
#endif
#ifndef CANREL_OFF_MAX_CM
#define CANREL_OFF_MAX_CM 25.0f      // 【仮】地図のずれとして受け入れる上限。超えた測りは取り違えとみなして記録しない
#endif
#ifndef CANREL_DONE_EXCL_CM
#define CANREL_DONE_EXCL_CM 8.0f     // 【仮】いま取った缶の測った位置からこれ以内の読みは、次の缶の候補にしない
#endif
// シミュレーター（sim/simlib/build.py）がこの const の右辺をシナリオごとに置き換える。
//   この名前の const 宣言はこの 1 か所だけにする（2 か所あるとビルドが止まる）
const bool CAN_REL_ON = CAN_RELATIVE_ON;
// 【2026.12.17 缶基準 v2】測った缶の位置 − 地図の位置（ずれ）には 2 種類の誤差が混ざっている。
//   (1) 推定位置の誤差（速さの表・トレッド・左右差の積算）… 缶もテープも同じだけずれて見える
//   (2) 缶の置き方のずれ … その缶だけがずれる
//   直近 CANREL_FIX_N 個の缶の「ずれ − その缶の置き方のずれ（覚えていれば）」の中央値を共通分＝(1) とみなし、
//   推定位置 (px,py) を直す（テープの判定も自動で合う）。残りをその缶の置き方のずれ (2) として覚える。
//   1 個だけ大きく外れた缶は中央値に効かないので、その缶の残りに回る。
#ifndef CANREL_FIX_N
#define CANREL_FIX_N 3               // 【仮】共通分を決めるのに使う直近の缶の数（中央値。1〜3）
#endif
#ifndef CANREL_FIX_MAX_CM
#define CANREL_FIX_MAX_CM 3.0f       // 【仮】1 回に推定位置を直す量の上限
#endif
#ifndef CANREL_FIX_DEAD_CM
#define CANREL_FIX_DEAD_CM 2.0f      // 【仮】共通分がこれ未満なら推定位置を直さない（完了時の測りは ±1〜2cm ばらつく。v3 で 1.0→2.0）
#endif
#ifndef CANREL_DEADBAND_CM
#define CANREL_DEADBAND_CM 2.5f      // 【仮】缶の置き方のずれ（残り）がこれ未満なら 0 とみなす（sim の 06 で 0 より (a) 138→146）
#endif
// 【2026.12.17 缶基準 v3】v2 は 1 個目の候補でいきなり px,py を動かしたので、完了時の測りの ±1〜2cm が
//   そのまま推定位置の往復になった（sim の (a) 146→98）。候補が CANREL_FIX_NMIN 個たまるまでは直さない。
#ifndef CANREL_FIX_GAIN_V
#define CANREL_FIX_GAIN_V 0.5f       // 【仮】共通分のうち 1 回で直す割合（上限 CANREL_FIX_MAX の前に掛ける）
#endif
#ifndef CANREL_FIX_NMIN_V
#define CANREL_FIX_NMIN_V 2          // 【仮】候補がこれだけたまるまで推定位置を直さない（候補には入れる）
#endif
// 既定値（DEAD 2.0・GAIN 0.5・NMIN 2）は sim の 06 の 13 条件で決めた: (a) 108→156、合計点 570→656、
//   場外 11→9 本（v2 の DEAD 1.0・GAIN 1.0・NMIN 1 との比較。2026-12-17 のレポート「追記: v3」）
const float CANREL_DEAD_CM = CANREL_DEADBAND_CM;
const float CANREL_FIX_MAX = CANREL_FIX_MAX_CM;   // シミュレーターで置き換える（0 で推定位置を直さない）
const float CANREL_FIX_DEAD = CANREL_FIX_DEAD_CM;         // シミュレーターで置き換える
const float CANREL_FIX_GAIN = CANREL_FIX_GAIN_V;          // シミュレーターで置き換える
const uint8_t CANREL_FIX_NMIN = CANREL_FIX_NMIN_V;        // シミュレーターで置き換える
// フィールド（【実測 12-16】白い面 170.5×80cm）。旋回するときに車体の角が場外に出ないかの判定に使う
const float FIELD_W_CM     = 170.5;
const float FIELD_H_CM     = 80.0;
// 【2026.12.17 缶基準 v4】config.h から上書きできるようにした（作戦03 は 1.5 で場外 16→13 本／40 本）。
//   sim は const の WALL_GUARD_CM を置換するので、const の名前はそのまま
#ifndef WALL_GUARD_CM_V
#define WALL_GUARD_CM_V 0.5f
#endif
const float WALL_GUARD_CM  = WALL_GUARD_CM_V;   // 【仮】車体の角がテープからこれ未満になったら、境界を踏んだのと同じ扱いにする
const float NUDGE_CM       = 6.0;   // 【仮】回ると場外に出そうなとき、先に動く距離
const float MAX_SONAR_CM   = 100.0; // 【手引き】100cmで打ち切り
const unsigned long SONAR_TIMEOUT_US = 6500;  // 100cm×58.5us + 送信までの遅れ分

const int SCAN_STEP_DEG  = 10;  // 【資料】±20° を 5 方向（測り直し）
const int WIDE_STEP_DEG  = 20;  // 【資料】広い首振りは 20° 刻み
const int WIDE_F_DEG     = 80;  // 【実測 12-16】前の首は正面±80°まで当たらない（2*80/20+1 = 9方向）
const int WIDE_B_DEG     = 60;  // 【実測 12-16】後ろの首は正面±60°まで（2*60/20+1 = 7方向）

const uint8_t BOUNDARY_CONFIRM = 2;  // 【資料】境界は2回連続の黒
const uint8_t CIRCLE_CONFIRM   = 3;  // 【資料】円は3回連続の黒
const uint8_t APPROACH_MISS_MAX = 4; // 【仮】接近中に続けて見失ったら測り直す
const uint8_t MAX_RETRIES = 2;       // 【仮】同じ手順で測り直し・寄り直しをやり直す回数。超えたら次の手順へ
const uint8_t ESCAPE_MAX  = 1;       // 【仮】同じ手順で境界をこの回数踏んだら、その手順は飛ばす（同じ道をくり返さない）
// 【仮】続けてこの回数だけ手順を飛ばしたら、飛ばすのをやめて計画どおり走る。
//   推定位置が大きくずれたとき（缶を押して車輪が空回りした等）は、どの手順も「道がテープに近い」
//   になり、飛ばし続けて動かないまま時間切れになる（sim の 06 の走行で 15000 回飛ばした）。
//   壁に近くても走ったほうが、止まったまま 3 分を使うよりよい
const uint8_t SKIP_STREAK_FORCE = 4;
// 【2026.12.17 缶基準 v4】テープ際で回れないときの逃げ。
//   推定位置がテープ際だと、どの手順の旋回も turnMarginAt < 0 の「turn out」になり、NUDGE 6cm の往復と
//   手順の飛ばしを 180 秒続けて止まってしまう（sim の t10 j4_s1 で 473 回・j2_s6 で 488 回）。
//   逃げが無いのが原因なので、awayDir（壁から遠ざかる前後）へ 6cm 走る。良くならないときは ESCAPE と
//   同じく awayDir 側へ ESCAPE_CM 戻る
#ifndef TURN_BLOCK_FOR_ESCAPE
#define TURN_BLOCK_FOR_ESCAPE 2   // 【仮】回れない（turnMarginAt < 0）のが続けてこの回数になったら逃げる
#endif
#ifndef TAPE_ESCAPE_TRIES
#define TAPE_ESCAPE_TRIES 3       // 【仮】続けて試す逃げの回数（回れたら 0 に戻す）
#endif
#ifndef TAPE_ESCAPE_GAIN_CM
#define TAPE_ESCAPE_GAIN_CM 0.5f  // 【仮】逃げた先の余裕がこれ以上良くならなければ、次は離れる逃げにする
#endif
// 【2026.12.17 缶基準 v4】細かいシリアル表示（測った距離・寄りの途中・逃げの理由など）を出すか。
//   08 の MODE_RUN はフラッシュの残りが 100 バイト未満なので、既定は出さない（false なら表示の文字列も
//   呼び出しもコンパイラが消す）。sim が数える表示（状態遷移・# next step・# skip step・# score=・
//   # BOUNDARY・# body near tape・# watchdog）はいつも出す。フラッシュに余裕のある作戦や、
//   sim でログを見たいとき（overrides: {LOG_DETAIL: true}）は true にする
// 【2026.12.17 缶基準 v4】旋回中・nudge 中の境界の判定と、テープ際の逃げを入れるか（sim で切り替えて比べる）
#ifndef TURN_GUARD_ON
#define TURN_GUARD_ON true        // 【仮】POSE_TURN・POSE_FACE の旋回中と nudge の直進中も境界を見る
#endif
#ifndef TAPE_ESCAPE_ON
#define TAPE_ESCAPE_ON true       // 【仮】テープ際で回れないのが続いたら逃げる
#endif
const bool TURN_GUARD = TURN_GUARD_ON;
const bool TAPE_ESCAPE = TAPE_ESCAPE_ON;
#ifndef LOG_DETAIL_ON
#define LOG_DETAIL_ON false
#endif
const bool LOG_DETAIL = LOG_DETAIL_ON;

// --- 時間 ---
const unsigned long START_DELAY_MS  = 1000;  // 【仮】電源を入れてから走り出すまで（スタートの合図は要確認）
const unsigned long STOP_MS         = 2200;  // 【資料】停止とLED・ブザー（規定2秒以上）
const unsigned long STOP_SETTLE_MS  = 200;   // 【仮】ブレーキをかけてから車輪が止まるまでの余裕
const unsigned long APPROACH_TIMEOUT_MS = 4000;  // 【資料】接近4秒
const unsigned long REAR_TIMEOUT_MS     = 2000;  // 【資料は1秒】114.7:1で遅くなる見込みなので仮に2秒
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

// --- サーボ（配布 sketch6 のコメント: 正面90度、一番右180度）---
// 【実測 12-16】範囲は前後別。どちらも車体で振って当たらないことを確かめた（_diag/servo_swing_*）
const int SERVO_MIN_F = 20;     // 【実測 12-16】前 100−80
const int SERVO_MAX_F = 180;    // 【実測 12-16】前 100+80（サーボの端）
const int SERVO_MIN_B = 22;     // 【実測 12-16】後ろ 82−60
const int SERVO_MAX_B = 142;    // 【実測 12-16】後ろ 82+60
const int SERVO_CENTER_F = 100; // 【実測 12-16】前の首が正面を向く角度
const int SERVO_CENTER_B = 82;  // 【実測 12-16】後ろの首が正面を向く角度
const int SERVO_DIR_F = +1;     // 【実測 12-16】正面+20 で上から見て時計回り
const int SERVO_DIR_B = +1;     // 【実測 12-16】同上

// --- フォトセンサ ---
const int PHOTO_BLACK = HIGH;   // 【sketch2のコメント】缶エリア(黒)に近づくと HIGH

// --- スタート位置（シミュレーターは設定ファイルで上書きする）---
// 【実測 12-16】白い面（170.5×80）の中央。当日のスタートは競技開始前に指定される【要確認】
const float START_X = 85.3, START_Y = 40.0, START_H = 90;

const float CAL_DIST_CM = 100.0;  // 【資料】1mまっすぐ走らせる
const int   CAL_PWM     = 200;

//------------------------------------------------------------------
//  config.h から来る値のうち、シミュレーターが上書きするもの
//  sim/config/strategy_03.yaml の m03_beam13_preoff は「停止中に測るのをやめた回」を走らせるため、
//  PREMEASURE_DURING_STOP を false に差し替える。plan_to_fw の apply_overrides は .ino の
//  const 宣言を書き換えるので、ここで宣言しておく（config.h に直接置くと上書きできない）。
//------------------------------------------------------------------
const bool PREMEASURE_DURING_STOP = CFG_PREMEASURE_DURING_STOP;

//------------------------------------------------------------------
//  地図（【実測 12-16】docs/FIELD.md「実測から求めた缶の座標」。添字 0〜11 が缶の番号 1〜12）
//------------------------------------------------------------------
const float CAN_X[12] = {169.0, 167.5, 126.4, 85.3,  44.1,   3.0,   1.5,   3.0,  44.1,  85.3, 126.4, 167.5};
const float CAN_Y[12] = { 40.0,  77.0,  78.5, 78.5,  78.5,  77.0,  40.0,   3.0,   1.5,   1.5,   1.5,   3.0};

//==================================================================
//  手順表（plan.h）を読む道具
//  AVR では PROGMEM（フラッシュ）から読む。sim/harness には pgm_read_* が無いので同じ意味の式を用意する
//==================================================================
#ifndef pgm_read_float
#define pgm_read_float(a) (*(const float *)(a))
#endif
#ifndef pgm_read_byte
#define pgm_read_byte(a) (*(const uint8_t *)(a))
#endif
#ifndef pgm_read_word
#define pgm_read_word(a) (*(const uint16_t *)(a))
#endif

PlanPose poseAt(uint16_t i) {
  PlanPose p;
  p.x = pgm_read_float(&PLAN_POSE[i].x);
  p.y = pgm_read_float(&PLAN_POSE[i].y);
  p.h = pgm_read_float(&PLAN_POSE[i].h);
  return p;
}
PlanStep stepAt(uint16_t i) {
  PlanStep s;
  s.first = pgm_read_word(&PLAN_STEP[i].first);
  s.n = pgm_read_byte(&PLAN_STEP[i].n);
  s.lead = (int8_t)pgm_read_byte(&PLAN_STEP[i].lead);
  s.can = (int8_t)pgm_read_byte(&PLAN_STEP[i].can);
  s.approach_cm = pgm_read_float(&PLAN_STEP[i].approach_cm);
  s.stop_cm = pgm_read_float(&PLAN_STEP[i].stop_cm);
  s.stop_x = pgm_read_float(&PLAN_STEP[i].stop_x);
  s.stop_y = pgm_read_float(&PLAN_STEP[i].stop_y);
  s.stop_h = pgm_read_float(&PLAN_STEP[i].stop_h);
  return s;
}

//==================================================================
//  変数
//==================================================================
Servo servoF, servoB;

// 推定した位置と向き（車輪の指令から積算する）
float px = 85.3, py = 40.0, ph = 90;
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
float mvHoldH = -1;      // 直進中に保つ向き（-1 なら補正しない）
int mvDir = 1, mvPwm = 0;
unsigned long mvStartMs = 0, mvSettleUntil = 0;
bool mvWasTurn = false;  // 【2026.12.16 Rev.1.1】いまの動きが旋回か（止まったあとの回り直しに使う）
uint8_t mvRetry = 0;     // 【2026.12.16 Rev.1.1】その旋回で回り直した回数（多いと1手順の時間を食う）
float mvClear0 = 0;      // 【2026.12.17 缶基準 v4】旋回を始めたときの車体の余裕（旋回中の境界の判定に使う）
float mvFromH = 0;       // 【2026.12.17 缶基準 v4】旋回を始めたときの向き（旋回中に境界を踏んだら、ここへ回し戻す）
float escTurnH = -1;     // 【2026.12.17 缶基準 v4】ESCAPE で回し戻す向き（-1 なら今までどおり直進で戻る）

// 首振り
enum { SC_IDLE, SC_MOVE_WAIT, SC_RETURN_WAIT, SC_DONE };
uint8_t sc = SC_IDLE;
int scSide = 1, scFrom = 0, scStep = 10, scN = 0, scIdx = 0;
float scD[9];
unsigned long scUntil = 0;

// 作戦の状態
enum {
  M_WAIT_START, M_POSE_TURN, M_POSE_CREEP, M_POSE_DRIVE, M_POSE_FACE, M_POSE_FINAL,
  M_POSE_TURN_NUDGE, M_SCAN, M_SCAN_WIDE, M_ALIGN, M_APPROACH,
  M_COMPLETE, M_BACKOFF, M_ESCAPE, M_RECOVER
};
const char* const STATE_NAME[] = {
  "WAIT", "POSE_TURN", "CREEP", "POSE_DRIVE", "POSE_FACE", "POSE_FINAL",
  "NUDGE", "SCAN", "SCAN_WIDE", "ALIGN", "APPROACH",
  "COMPLETE", "BACKOFF", "ESCAPE", "RECOVER"
};
uint8_t ms = M_WAIT_START;
bool msEntry = true;
unsigned long msEnter = 0;

// 手順表の実行
uint16_t planStep = 0;     // いまの手順（0〜PLAN_N-1）
uint8_t  planPose = 0;     // その手順の何番目の姿勢へ向かっているか
uint8_t  planPoseN = 1;    // その手順の姿勢の数
int8_t   planLead = +1;    // その手順で取る側（+1 前 / -1 後ろ）
float goalX = 0, goalY = 0, goalH = 0;   // いま向かっている姿勢
float goalTh = 0;          // 目標姿勢へ走るときの向き（姿勢が変わると決め直す）
int goalDir = +1;          // 目標姿勢へ走るときの向き（+1 前進 / -1 後退）
uint8_t nudgeBack = M_POSE_TURN;  // 回る前に動いたあと、戻る状態（POSE_TURN / POSE_FACE）
int8_t  nudgeDir = 0;      // いまの姿勢で最初に動いた向き（同じ姿勢で往復しないため）
// 最後に大きく向きを変える所で、先に軸へ下がってから向きを合わせたか（FACE_BACK_ON）
bool  faceBack = false;
float faceBackCm = 0;

int target = 0;        // いま狙っている缶（0〜11。シリアルの表示とシミュレーターの記録用）
int grabbing = -1;     // いま取ろうとしている缶
int lastCan = -1;      // 直前に取った缶（続けて取ると0点）
int lastDoneCan = -1;  // 直前に完了した缶（その円の上を走る間は境界とみなさない）
int leadSide = +1;     // +1: 前が先頭、-1: 後ろが先頭
int escapeDir = -1;
uint8_t retries = 0;   // この手順で測り直し・寄り直しをやり直した回数
uint8_t escapes = 0;   // この手順で境界を踏んだ回数
uint8_t poseFix = 0;   // この姿勢で「向く→走る→向く」をやり直した回数
uint8_t nudgeCount = 0;  // この手順で、回る前に動いた回数
uint8_t skipStreak = 0;  // 続けて手順を飛ばした回数（立て続けに飛ばすときは、動いて位置を直す）
// 【2026.12.17 缶基準 v4】テープ際で回れないときの逃げ（tapeEscape）に使う
uint8_t turnBlockStreak = 0;  // 回れない（turnMarginAt < 0）のが続けて何回になったか
uint8_t tapeEscapes = 0;      // 続けて試した逃げの回数（回れたら 0 に戻す）
uint8_t apPhase = 0;     // 0: 連続で寄る / 1: 押したあと止まって写真と距離を見る / 2: 押している
float bestTheta = 0, bestD = 0;
int8_t bestRank = 0;     // scanPickCan が選んだ読みの順位（0: 狙う缶 / 1: 地図の別の缶 / 2: 近くの物）
float apStartOdo = 0;    // 寄り始めたときの走行距離（寄りすぎの歯止め）
// 【2026.12.17 缶基準】缶基準の状態。CAN_REL_ON が false のときは中身を使わない
float canOffX[12], canOffY[12];  // 【2026.12.17 缶基準 v2】缶の置き方のずれ（測った缶の位置 − 地図 − 推定位置の誤差）
uint16_t canSeenMask = 0;        // 測った缶（bit i が立っていれば canOffX/Y[i] が有効）
float fixEX[3], fixEY[3];        // 【2026.12.17 缶基準 v2】直近の缶の「推定位置の誤差」の候補（共通分の中央値に使う）
uint8_t fixN = 0, fixHead = 0;   // 入っている数と、次に書く位置

// 停止中に測った次の缶（PREMEASURE_DURING_STOP）
bool preValid = false;     // 次の手順に使える測り方ができたか
bool preRunning = false;   // いま停止中に測っている最中か
bool preStarted = false;   // この停止で測り始めたか
uint16_t preForStep = 0;   // どの手順のために測ったか
int8_t preCan = -1;        // 測った缶（0〜11）
float preX = 0, preY = 0;  // 測った缶の中心の位置（地図座標。推定位置とサーボ角から出したもの）
uint16_t preNextStep = 0;
int8_t preNextCan = -1, preNextLead = +1;

// 接近（【2026.12.16 Rev.1.1】最後は小刻みに押して、写真と距離の両方で止める）
const uint8_t AP_CRUISE = 0, AP_PULSE_CHECK = 1, AP_PULSE_PUSH = 2;  // apPhase の値
unsigned long apLastPing = 0;
float apLastD = 0;           // 直近の使える読み（急に遠い読みは捨てる）
float apMinD = 0;            // この寄りで測った最小の読み。缶までの距離の見込み（押しすぎの歯止め）
float apMinOdo = 0;          // apMinD を測ったときの走行距離
uint8_t apPulseN = 0;        // この寄りで押した回数
unsigned long apPulseT = 0;  // 押し始めた時刻・ブレーキをかけた時刻
uint8_t apMiss = 0;
bool apClose = false;        // 10cm 以内の読みがあった（近すぎて測れなくなった）

// 完了理由ごとの回数（【2026.12.16 Rev.1.1】シリアルに出して報告する）
uint16_t nCmpPhotoSonar = 0;  // 写真 AND 距離で完了した回数（完了はこの理由だけ）
uint16_t nPulsePress = 0;     // 小刻みに押した回数（全手順の合計）
uint16_t nPulseGiveUp = 0;    // 押しても写真が来ず、測り直した回数（旧 plan / noecho / far read / creep）
uint16_t nNearCanStop = 0;    // 缶が近すぎて押すのをやめ、測り直した回数（旧 guard）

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
float sonarOffset(int side) {   // 【実測 12-16】前後で違う
  return side > 0 ? SONAR_OFFSET_F_CM : SONAR_OFFSET_B_CM;
}
// その側のサーボが振れる角度（前 ±80°・後ろ ±60°。【実測 12-16】）
int scanLimit(int side) { return side > 0 ? WIDE_F_DEG : WIDE_B_DEG; }

//------------------------------------------------------------------
//  【2026.12.17 缶基準】缶の予想位置（地図＋その缶の置き方のずれ）
//   【v2】canOffX/Y は「その缶の置き方のずれ」だけになった（推定位置の誤差は px,py を直して取る）。
//   置き方のずれは缶ごとに別なので、測っていない缶へは広げない（地図のまま）。
//   CAN_REL_ON が false のときは地図そのものを返す（値も式も今までと同じ）
//------------------------------------------------------------------
float canEX(int i) {
  if (!CAN_REL_ON || !(canSeenMask & ((uint16_t)1 << i))) return CAN_X[i];
  return CAN_X[i] + canOffX[i];
}
float canEY(int i) {
  if (!CAN_REL_ON || !(canSeenMask & ((uint16_t)1 << i))) return CAN_Y[i];
  return CAN_Y[i] + canOffY[i];
}
// 3 個までの中央値（1 個ならその値、2 個なら平均）
float median3(const float *v, uint8_t n) {
  if (n == 1) return v[0];
  if (n == 2) return 0.5f * (v[0] + v[1]);
  return max(min(v[0], v[1]), min(max(v[0], v[1]), v[2]));
}

// 地図上の点 (tx,ty) が、推定位置から見てサーボのどの向き・距離にあるか（缶の表面まで）
bool aimAt(float tx, float ty, int side, float &thetaDeg, float &d) {
  float a = sonarOffset(side);
  float sx = px + side * a * sin(ph * DEG_TO_RAD);
  float sy = py - side * a * cos(ph * DEG_TO_RAD);
  float dx = tx - sx, dy = ty - sy;
  float r = sqrt(dx * dx + dy * dy);
  float bear = atan2(dx, -dy) * RAD_TO_DEG;
  thetaDeg = wrap180(bear - (ph + (side > 0 ? 0 : 180)));
  d = r - CAN_R_CM;
  return (d > 0 && d <= FRONT_MAX_CM);
}
// 地図の缶 idx の向きと距離（缶の表面まで）
bool canAim(int side, int idx, float &thetaDeg, float &d) {
  if (idx < 0 || idx > 11) return false;
  return aimAt(canEX(idx), canEY(idx), side, thetaDeg, d);   // 【2026.12.17 缶基準】予想位置（地図＋ずれ）
}
// 首振りの中心角。サーボの可動範囲に収まるように丸める（窓が範囲からはみ出さないように）
int scanCenterDeg(int side, float thetaDeg, int halfDeg) {
  int lim = scanLimit(side) - halfDeg;
  if (lim < 0) lim = 0;
  int c = (int)(thetaDeg + (thetaDeg >= 0 ? 0.5 : -0.5));
  if (c > lim) c = lim;
  if (c < -lim) c = -lim;
  return c;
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

// 前回からの時間ぶん、車輪の速さから位置と向きを積算する。
// 【2026.12.16 作戦07】指令の PWM ではなく、車輪の応答（1次遅れ）でならした速さを使う。
//   指令をそのまま使うと、動き出しは実際より速く、止まり際は実際より早く止まったと数えてしまい、
//   旋回のたびに 5〜15° ずれる（sim の走行で測定）。時定数は加速と減速で別の値にする
//   （モーターは止まるときのほうがゆっくり止まる）。実機では MODE_CAL_STRAIGHT / MODE_CAL_TURN で測る
float vLf = 0, vRf = 0;
void integrateOdometry(unsigned long now) {
  float dt = (now - lastOdoMs) / 1000.0;
  lastOdoMs = now;
  if (dt <= 0) return;
  float tL = (curL >= 0 ? 1 : -1) * speedOf(curL);
  float tR = (curR >= 0 ? 1 : -1) * speedOf(curR);
  float aL = 1 - exp(-dt * 1000.0 / (fabs(tL) >= fabs(vLf) ? MOTOR_TAU_MS : COAST_TAU_MS));
  float aR = 1 - exp(-dt * 1000.0 / (fabs(tR) >= fabs(vRf) ? MOTOR_TAU_MS : COAST_TAU_MS));
  vLf += (tL - vLf) * aL;
  vRf += (tR - vRf) * aR;
  float vL = vLf, vR = vRf;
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
// 前の測定の Echo がまだ High なら -1（センサが測定中で、いま Trig を出しても受け付けない）
float ping(int side) {
  uint8_t trig = side > 0 ? Trig_F : Trig_B;
  uint8_t echo = side > 0 ? Echo_F : Echo_B;
  if (digitalRead(echo) == HIGH) {   // sketch1 も Echo が Low に戻ってから次を測る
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
  if (t == 0) return 0;
  float d = t / 58.5;
  return (d > MAX_SONAR_CM) ? 0 : d;
}

// サーボの角度。theta は正面からの角度（上から見て時計回りが正）
void servoWrite(int side, int theta) {
  int a = (side > 0) ? SERVO_CENTER_F + SERVO_DIR_F * theta
                     : SERVO_CENTER_B + SERVO_DIR_B * theta;
  a = (side > 0) ? constrain(a, SERVO_MIN_F, SERVO_MAX_F)    // 【実測 12-16】前後別の範囲
                 : constrain(a, SERVO_MIN_B, SERVO_MAX_B);
  if (side > 0) servoF.write(a); else servoB.write(a);
}

//==================================================================
//  当たり判定（テープ・缶）
//==================================================================
// 推定位置・向きで、車体（板とタイヤ）の角が場外まで何cm あるか。
//   板は前 15.0・後ろ 14.5・幅 9.2【実測 12-16】。タイヤの外側（左右 5.85cm）は板の半幅（4.6cm）より
//   外に出るので、タイヤの外側の角も見る（シミュレーターの場外判定と計画の当たり判定も入れている）。
float bodyClearance(float x, float y, float h) {
  float s = sin(h * DEG_TO_RAD), c = cos(h * DEG_TO_RAD);
  float m = 1e9;
  int nCorner = CLEAR_TIRES ? 8 : 4;      // タイヤを入れるかは作戦の設定（CLEAR_TIRES）
  for (int i = 0; i < nCorner; i++) {
    float u, r;
    if (i < 4) {                    // 板の4角
      u = (i & 1) ? HL_F_CM : -HL_R_CM;
      r = (i & 2) ? HW_CM : -HW_CM;
    } else {                        // タイヤの外側の4角（左右2個。外側の角だけ見れば足りる）
      u = (i & 1) ? TIRE_HALF_LEN_CM : -TIRE_HALF_LEN_CM;
      float rr = TIRE_C_CM + TIRE_HALF_WID_CM;
      r = (i & 2) ? rr : -rr;
    }
    float wx = x + u * s + r * c;
    float wy = y - u * c + r * s;
    m = min(m, min(min(wx, FIELD_W_CM - wx), min(wy, FIELD_H_CM - wy)));
  }
  return m;
}
// 壁から遠ざかる向き（前 +1 / 後ろ -1）。前に出たときと下がったときの車体の余裕を比べる
int awayDir() {
  float f = bodyClearance(px + 3.0 * sin(ph * DEG_TO_RAD), py - 3.0 * cos(ph * DEG_TO_RAD), ph);
  float b = bodyClearance(px - 3.0 * sin(ph * DEG_TO_RAD), py + 3.0 * cos(ph * DEG_TO_RAD), ph);
  return (f >= b) ? +1 : -1;
}
// 車体の1つの長方形（車体の前後 u・左右 r の座標）と点の距離の2乗
float rectDist2(float u, float r, float u0, float u1, float r0, float r1) {
  float du = (u < u0) ? (u0 - u) : ((u > u1) ? (u - u1) : 0.0);
  float dr = (r < r0) ? (r0 - r) : ((r > r1) ? (r - r1) : 0.0);
  return du * du + dr * dr;
}
// 推定位置・向きで、いちばん近い缶の中心までの「車体（板とタイヤ）からの距離」の2乗 [cm^2]。
//   缶が CAN_NEAR_CM より遠いときは見ない（1ループを短くするため）。
//   角だけで見ると余裕を大きく見積もるので、辺までの距離も入れる（シミュレーターの当たり判定と同じ形）。
float canDist2(float x, float y, float h) {
  float s = sin(h * DEG_TO_RAD), c = cos(h * DEG_TO_RAD);
  float m = 1e9;
  for (int i = 0; i < 12; i++) {
    float dx = canEX(i) - x, dy = canEY(i) - y;   // 【2026.12.17 缶基準】予想位置で見る
    if (dx * dx + dy * dy > CAN_NEAR_CM * CAN_NEAR_CM) continue;
    float u = dx * s - dy * c;
    float r = dx * c + dy * s;
    float d = rectDist2(u, r, -HL_R_CM, HL_F_CM, -HW_CM, HW_CM);
    if (CLEAR_TIRES) {
      float rt = TIRE_C_CM + TIRE_HALF_WID_CM;
      d = min(d, rectDist2(u, r, -TIRE_HALF_LEN_CM, TIRE_HALF_LEN_CM,
                           TIRE_C_CM - TIRE_HALF_WID_CM, rt));
      d = min(d, rectDist2(u, r, -TIRE_HALF_LEN_CM, TIRE_HALF_LEN_CM,
                           -rt, -(TIRE_C_CM - TIRE_HALF_WID_CM)));
    }
    m = min(d, m);
  }
  return m;
}
// 缶の表面までの余裕 [cm]（bodyCanClearance と同じ。表示にだけ使う）
float canClearance(float x, float y, float h) {
  return sqrt(canDist2(x, y, h)) - CAN_R_CM;
}
// 姿勢 (x0,y0) から (x1,y1) まで向き h でまっすぐ走るとき、車体の角が場外に残す余裕の最小（5cm きざみ）
//   いま立っている姿勢（i = 0）は見ない。壁際に立っているときに自分の姿勢で判定すると、
//   どの手順も「道がテープに近い」になって全部飛ばし、動けないまま時間切れになる
float legMinClear(float x0, float y0, float x1, float y1, float h) {
  float dx = x1 - x0, dy = y1 - y0;
  float d = sqrt(dx * dx + dy * dy);
  int n = (int)(d / 5.0) + 1;
  float m = 1e9;
  for (int i = 1; i <= n; i++) {
    m = min(m, bodyClearance(x0 + (x1 - x0) * (float)i / n, y0 + (y1 - y0) * (float)i / n, h));
  }
  return m;
}
// 往復（計画の 1 周目のあとの繰り返し）が始まる手順。config.h が ROUND_TRIP_FROM を決めて
//   いなければ、表の繰り返しの先頭（PLAN_LOOP_FROM）を使う。
#ifndef ROUND_TRIP_FROM
#define ROUND_TRIP_FROM PLAN_LOOP_FROM
#endif
// 作戦06 は 1 周目（2.0cm のすき間）と斜めの往復（1.3cm のすき間）で計画の余裕が違う。
//   計画に合わせて、往復の区間だけ余裕を別の値にできるようにする（config.h の
//   TURN_MARGIN_LOOP_CM / PATH_MARGIN_LOOP_CM。ほかの作戦は同じ値を入れる＝動きは変わらない）。
//   切り替えは PLAN_LOOP_FROM ではなく ROUND_TRIP_FROM で見る。作戦06 は継ぎ目の都合で
//   PLAN_LOOP_FROM = 14 だが往復は 12 番目から始まるので、12 を config.h で指定する
bool inLoopSection() { return planStep >= ROUND_TRIP_FROM; }
float turnMarginNow() { return inLoopSection() ? TURN_MARGIN_LOOP_CM : TURN_MARGIN_CM; }
float pathMarginNow() { return inLoopSection() ? PATH_MARGIN_LOOP_CM : PATH_MARGIN_CM; }

// いまの位置から (gx,gy) へ向き h でまっすぐ走るとき、車体の角が場外に近づきすぎないか
bool pathFits(float gx, float gy, float h) {
  return legMinClear(px, py, gx, gy, h) >= pathMarginNow();
}
// 姿勢 (x,y) で、向き h0 から h1 まで回るあいだの、車体の角が場外に残す余裕の最小（6°きざみ）
float turnMinClearAt(float x, float y, float h0, float h1) {
  float e = wrap180(h1 - h0);
  int n = (int)(fabs(e) / 6.0) + 1;
  float m = 1e9;
  for (int i = 0; i <= n; i++) m = min(m, bodyClearance(x, y, h0 + e * i / n));
  return m;
}
// 姿勢 (x,y) で向き h0 から h1 まで回るあいだ、車体が缶に近づきすぎないか（6°きざみ）
//   距離は2乗のまま比べる（sqrt を使わない。1ループを短くするため）
bool turnCansFitAt(float x, float y, float h0, float h1) {
  float e = wrap180(h1 - h0);
  int n = (int)(fabs(e) / 6.0) + 1;
  float lim = TURN_CAN_MIN_CM + CAN_R_CM;
  float lim2 = lim * lim;
  for (int i = 0; i <= n; i++) {
    if (canDist2(x, y, h0 + e * i / n) < lim2) return false;
  }
  return true;
}
// その姿勢で回るときの余裕 [cm]。缶に近すぎるときは -1（動かす候補から外す）
float turnMarginAt(float x, float y, float th) {
  float c = turnMinClearAt(x, y, ph, th);                 // テープとの余裕
  if (CAN_CLEAR_ON && !turnCansFitAt(x, y, ph, th)) c = -1;   // 缶に当たる
  return c;
}
// いまの向きから targetH まで回ってよいか（テープと缶の両方）
bool turnFits(float targetH) { return turnMarginAt(px, py, targetH) >= turnMarginNow(); }

// 向き h で寄りきったときの位置でも、車体の角がテープから TURN_MARGIN_CM あるか。
//   寄る向きを測った缶の向きにすると、その線がテープに近づくことがある（作戦16 の 3番の後ろ取りで
//   18° それ、止まったあとに角がテープを越えた）
bool approachFits(float h, int side) {
  float ap = stepAt(planStep).approach_cm;
  float nx = px + side * ap * sin(h * DEG_TO_RAD);
  float ny = py - side * ap * cos(h * DEG_TO_RAD);
  return bodyClearance(nx, ny, h) >= turnMarginNow();
}

// 先頭側のフォトセンサの推定位置が、その缶の円の上にあるか（取った直後に円を踏んだまま動くため）
bool photoOnCan(int side, int idx) {
  if (idx < 0) return false;
  float sx = px + side * PHOTO_OFFSET_CM * sin(ph * DEG_TO_RAD);
  float sy = py - side * PHOTO_OFFSET_CM * cos(ph * DEG_TO_RAD);
  float dx = sx - canEX(idx), dy = sy - canEY(idx);   // 【2026.12.17 缶基準】予想位置で見る
  return dx * dx + dy * dy < CIRCLE_R_CM * CIRCLE_R_CM;
}

// 先頭側のフォトセンサの推定位置が、どれかの缶の円の上にあるか（半径 CIRCLE_R + 2cm で見る）
bool photoOnAnyCircle(int side) {
  float sx = px + side * PHOTO_OFFSET_CM * sin(ph * DEG_TO_RAD);
  float sy = py - side * PHOTO_OFFSET_CM * cos(ph * DEG_TO_RAD);
  float lim = CIRCLE_R_CM + 2.0;
  for (int i = 0; i < 12; i++) {
    float dx = sx - canEX(i), dy = sy - canEY(i);   // 【2026.12.17 缶基準】予想位置で見る
    if (dx * dx + dy * dy < lim * lim) return true;
  }
  return false;
}

// 【2026.12.17 缶基準】黒を踏んだとき、推定位置の予想で「円かもしれない」と分かるか（境界の判定の保険）。
//   床に描いた円（半径7cm）は缶のまわりに広がっていて、計画の走路でも先頭のフォトセンサが円の上を
//   通る。円とテープはどちらも黒いので、円の上か、これから取る缶の近く（25cm 以内。推定位置が
//   数cmずれていても効く）なら、黒はその缶の円とみなす
bool circleByMap(int side) {
  if (photoOnAnyCircle(side)) return true;    // 推定位置でも円の上（距離センサのビームは狭く、斜めの缶は見えない）
  return distTo(canEX(target), canEY(target)) < 25.0;
}

//==================================================================
//  動きの実行（旋回と直進）。距離と角度は推定値で見る
//==================================================================
void motionTurnTo(float h, unsigned long now) {
  mvTargetH = wrap360(h);
  mv = MV_TURN;
  mvWasTurn = true;
  mvRetry = 0;
  mvClear0 = bodyClearance(px, py, ph);   // 【2026.12.17 缶基準 v4】旋回を始めたときの余裕
  mvFromH = ph;
  mvStartMs = now;
}
// holdH: 走っているあいだに保つ向き（-1 なら補正しない）。-1 以外なら少しずつ向きを戻す
void motionDrive(float cm, int dir, int pwm, unsigned long now, float holdH = -1) {
  mvWasTurn = false;
  mvDist = cm;
  mvStartOdo = odoDist;
  mvDir = dir;
  mvPwm = pwm;
  mvHoldH = holdH;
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
      // 【2026.12.16 作戦07】いまブレーキをかけたとき、惰性でさらに回る角度を見込んで手前で止める。
      //   見込まないと、指令どおりに止めたつもりでも 5〜10° 回りすぎて、向きがその分ずれる
      float coast = TURN_PRESTOP_RATIO * fabs(vLf - vRf) / TRACK_CM * (COAST_TAU_MS / 1000.0) * RAD_TO_DEG;
      if (fabs(e) <= coast + TURN_TOL_DEG || now - mvStartMs > TURN_TIMEOUT_MS) { motionFinish(now); break; }
      // 【2026.12.16 作戦07】旋回はいつも遅いほうで回る。速い旋回は、動き出しの車輪の遅れが
      //   角度の推定に大きく効いて、1回で 5〜9° ずれる（sim の走行で確認）。遅い旋回なら
      //   0.5〜3° に収まり、長い直進で走路が横にそれない。時間は1手順あたり 0.1〜0.2 秒増える
      int p = PWM_TURN_SLOW;
      if (e > 0) setMotors(p, -p);   // 時計回り
      else       setMotors(-p, p);
      break;
    }
    case MV_DRIVE: {
      float rem = mvDist - (odoDist - mvStartOdo);
      // 直進も同じく、止まったあとに滑る距離を見込んで手前で止める
      float coast_cm = (fabs(vLf) + fabs(vRf)) / 2 * (COAST_TAU_MS / 1000.0);
      if (rem <= coast_cm + 0.3 || now - mvStartMs > DRIVE_TIMEOUT_MS) { motionFinish(now); break; }
      int p = (rem < 6) ? min(mvPwm, PWM_SLOW) : mvPwm;
      // 走っている間も、旋回の惰性で向きが数度ずれる。そのまま直進すると 40cm で横に 2cm それ、
      //   計画の姿勢（テープから 2cm）から外れて場外に出る。向きのずれに比例して左右の PWM を
      //   少し変え、走りながら狙った向きに戻す（後退では左右の効きが逆になるので mvDir を掛ける）
      int d = 0;
      if (STEER_ON && mvHoldH >= 0) {
        float e = wrap180(mvHoldH - ph);
        if (fabs(e) < 45.0) {
          d = (int)constrain(e * STEER_GAIN, -(float)STEER_PWM_MAX, (float)STEER_PWM_MAX);
        }
      }
      setMotors(mvDir * p + mvDir * d, mvDir * p - mvDir * d);
      break;
    }
    case MV_SETTLE: {
      // 時間だけでなく、車輪の速さ（推定）が止まるまで待つ（SETTLE_STOP_CMS、作戦12s）。旋回の
      //   直後は車輪がまだ ±5cm/s で、左右で向きが逆なので、そのまま直進を始めると車体が 2° よれる。
      //   実機はもっと滑るので、時間で決め打ちにせず車輪が止まるのを待つ。待ちすぎないよう上限も置く
      bool stopped = (SETTLE_STOP_CMS <= 0) ||
                     (fabs(vLf) <= SETTLE_STOP_CMS && fabs(vRf) <= SETTLE_STOP_CMS);
      if (!timeUp(now, mvSettleUntil)) break;                                  // まだ待つ時間
      if (!stopped && !timeUp(now, mvSettleUntil + SETTLE_MAX_MS)) break;      // 止まるのを上限まで待つ
      // 【2026.12.16 Rev.1.1】旋回を止めたあと、惰性を見込んだ推定の向きが目標から外れていたら
      //   回り直す（作戦04 の mvWasTurn）。見込みが足りなかった分をそのままにすると、そのあとの
      //   直進で走路が横にそれる。旋回に使った時間の上限（TURN_TIMEOUT_MS）を過ぎたら回り直さない
      //   （推定がおかしいときに回り続けない）
      if (mvWasTurn && mvRetry < 2 && fabs(wrap180(mvTargetH - ph)) > 2 * TURN_TOL_DEG &&
          now - mvStartMs <= TURN_TIMEOUT_MS) {
        if (LOG_DETAIL) { Serial.print(F("# turn again e=")); Serial.println(wrap180(mvTargetH - ph), 1); }
        mvRetry++;
        mvClear0 = bodyClearance(px, py, ph);   // 【2026.12.17 缶基準 v4】回り直す前の余裕
        mv = MV_TURN;
        break;
      }
      mv = MV_IDLE;
      break;
    }
  }
}

//==================================================================
//  首振り（サーボを振りながら距離を測る）。サーボは1個ずつ動かす
//==================================================================
// centerDeg: 振る中心の角度（0 で正面中心）。地図の缶の予想方向を中心に振るために足した
void scanStart(int side, int halfDeg, int step, int centerDeg, unsigned long now) {
  scSide = side;
  scFrom = centerDeg - halfDeg;
  scStep = step;
  scN = 2 * halfDeg / step + 1;
  if (scN > 9) scN = 9;
  scIdx = 0;
  servoWrite(side, scFrom);
  scUntil = now + abs(scFrom) * SERVO_MS_PER_DEG + 40;   // 正面（0°）から端まで動く時間
  sc = SC_MOVE_WAIT;
}
int scanAngle(int i) { return scFrom + i * scStep; }
// i 番目の向きと距離がほぼ同じ（SCAN_SAME_CM 以内）向きが続く範囲の真ん中の角度。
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
  float a = sonarOffset(side);
  float sx = px + side * a * sin(ph * DEG_TO_RAD);
  float sy = py - side * a * cos(ph * DEG_TO_RAD);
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
// 【2026.12.17 缶基準】予想位置（canEX/canEY）でいちばん近い缶。CANREL_WIN_CM より遠ければ -1。
//   窓を広げても、隣の缶（41cm 間隔）より近い予想位置があればそちらに割り当たるので取り違えない
int matchCanRel(float cx, float cy) {
  int best = -1;
  float bestD2 = CANREL_WIN_CM * CANREL_WIN_CM;
  for (int i = 0; i < 12; i++) {
    float dx = cx - canEX(i), dy = cy - canEY(i);
    float d2 = dx * dx + dy * dy;
    if (d2 < bestD2) { bestD2 = d2; best = i; }
  }
  return best;
}
// 缶へ向くために回る角度。班共有資料の式 φ = atan2(d·sinθ, a + d·cosθ)。
// d は缶の表面までの距離なので、缶の半径を足して中心までにした。a は前後で違う【実測 12-16】
float alignAngle(int side, float thetaDeg, float d) {
  float r = d + CAN_R_CM, t = thetaDeg * DEG_TO_RAD;
  return atan2(r * sin(t), sonarOffset(side) + r * cos(t)) * RAD_TO_DEG;
}

//==================================================================
//  作戦の状態遷移（手順表の実行）
//==================================================================
void setState(uint8_t s, unsigned long now) {
  ms = s;
  msEntry = true;
  msEnter = now;
  Serial.print(F("# "));
  Serial.print(now);
  Serial.print(F(" -> "));
  Serial.print(STATE_NAME[s]);
  Serial.print(F(" step="));
  Serial.print(planStep);
  Serial.print(F(" pose="));
  Serial.print(px, 1); Serial.print(','); Serial.print(py, 1); Serial.print(','); Serial.println(ph, 0);
}

// いまの手順の planPose 番目の姿勢を目標にして、向く→走る→向く を始める
void poseStart(unsigned long now) {
  PlanStep s = stepAt(planStep);
  PlanPose p = poseAt(s.first + planPose);
  goalX = p.x;
  goalY = p.y;
  goalH = p.h;
  goalDir = +1;
  // 【2026.12.17 缶基準】plan.h の姿勢は目安。缶基準では、この手順で取る缶の「測ったずれ」だけ姿勢を
  //   ずらす（向き goalH は変えない）。移動だけの手順（缶の番号が 0）は、次に缶のある手順の缶のずれを使う。
  //   【v2】ずらすとテープとの余裕が計画の姿勢より小さくなるときは、ずらす量を半分・0 と減らす
  //   （缶とのすき間より場外を防ぐほうを優先する。06 はテープまで 1.3cm の計画がある）。
  //   缶に寄り切れない分は、首振り→向き合わせ→寄り（写真で止まる）が受け持つ
  if (CAN_REL_ON) {
    int8_t ci = s.can - 1;
    for (uint16_t k = planStep + 1; ci < 0 && k < PLAN_N; k++) ci = stepAt(k).can - 1;
    if (ci >= 0) {
      float ox = canEX(ci) - CAN_X[ci], oy = canEY(ci) - CAN_Y[ci];
      float c0 = bodyClearance(goalX, goalY, goalH);
      float t = 1.0f;
      while (t > 0.1f && bodyClearance(goalX + t * ox, goalY + t * oy, goalH) < c0) t *= 0.5f;
      if (t <= 0.1f) t = 0;
      goalX += t * ox;
      goalY += t * oy;
    }
  }
  faceBack = false;
  faceBackCm = 0;
  float b = bearingTo(goalX, goalY);
  float e = wrap180(b - ph);
  float th = (fabs(e) <= 90) ? b : b + 180;
  goalTh = th;
  // 【作戦08】測り直す位置に着いてから大きく向きを変えると、車体かタイヤの角がテープに載る計画が
  //   ある（ポケットへ入るときの 150〜160°。余裕は 0.6cm しかない）。そういうときは、先頭側
  //   （缶の側）の軸に沿って FACE_BACK_CM 手前の点までいったん下がり、そこで向きを合わせてから、
  //   軸に沿って測り直す位置へ寄る。下がる向きは缶から遠ざかる向きなので、回す余裕が増える。
  //   計画の止まる位置は変えない（最後に軸に沿って戻るので、測り直す位置も寄る距離も計画のまま）。
  //   直に行ったときの最後の向き直しと、下がってから戻る道の「いちばん少ない余裕」を比べ、
  //   下がるほうが NUDGE_GAIN_CM 以上よいときだけ下がる（いまの位置から目標までの直進はどちらの道にもある）
  if (FACE_BACK_ON && planPose + 1 == planPoseN && fabs(wrap180(goalH - th)) > FACE_BACK_MIN_DEG) {
    float direct = turnMinClearAt(goalX, goalY, th, goalH);
    float lx = planLead * sin(goalH * DEG_TO_RAD);      // 缶の側（先頭側）の向き
    float ly = -planLead * cos(goalH * DEG_TO_RAD);
    float cx = goalX - FACE_BACK_CM * lx, cy = goalY - FACE_BACK_CM * ly;
    float back = min(turnMinClearAt(cx, cy, th, goalH), legMinClear(cx, cy, goalX, goalY, goalH));
    if (back > direct + NUDGE_GAIN_CM) {
      if (LOG_DETAIL) {
        Serial.print(F("# face near tape "));
        Serial.print(direct, 2);
        Serial.print(F(" -> back "));
        Serial.print(cx, 1); Serial.print(','); Serial.print(cy, 1);
        Serial.print(F(" ("));
        Serial.print(back, 2);
        Serial.println(F(" cm)"));
      }
      goalX = cx;
      goalY = cy;
      faceBack = true;
      faceBackCm = FACE_BACK_CM;
    }
  }
  setState(M_POSE_TURN, now);
}

// いまの planStep の手順に入る（姿勢 0 から）
void enterStep(unsigned long now) {
  PlanStep s = stepAt(planStep);
  planPoseN = s.n;
  planLead = s.lead;
  target = s.can - 1;
  leadSide = s.lead;
  planPose = 0;
  retries = 0;
  escapes = 0;
  poseFix = 0;
  nudgeCount = 0;
  nudgeDir = 0;
  preStarted = false;   // 停止中の測定は、止まるたびにやり直す
  Serial.print(F("# next step=")); Serial.print(planStep);
  Serial.print(F(" can=")); Serial.println(s.can);
  poseStart(now);
}

// 次の手順へ（表の最後まで来たら繰り返し区間の先頭へ）
void nextStep(unsigned long now) {
  planStep++;
  if (planStep >= PLAN_N) planStep = PLAN_LOOP_FROM;
  enterStep(now);
}

// この手順を諦めて次へ（缶を見失った・境界を何度も踏んだ）
void skipStep(unsigned long now, const __FlashStringHelper* why) {
  Serial.print(F("# skip step=")); Serial.print(planStep);
  Serial.print(F(" can=")); Serial.print(stepAt(planStep).can);
  Serial.print(F(" ")); Serial.println(why);
  if (skipStreak < 255) skipStreak++;
  nextStep(now);
}

// この手順をやり直す（測り直しから）
void retryStep(unsigned long now, const __FlashStringHelper* why) {
  if (LOG_DETAIL) { Serial.print(F("# retry step=")); Serial.print(planStep); Serial.print(F(" ")); Serial.println(why); }
  preValid = false;            // やり直すときは、測り直しから（停止中に測った値は使わない）
  if (++retries > MAX_RETRIES) { skipStep(now, F("retry over")); return; }
  planPose = planPoseN - 1;
  poseStart(now);
}

bool scanPickCan(bool wide, int side, int tgt);   // 下で定義する（停止中の測定から呼ぶ）

//==================================================================
//  停止中に次の缶を測る（PREMEASURE_DURING_STOP、作戦12s）
//    止まって LED・ブザーを鳴らしている 2.2 秒の間に、次の手順で取る缶を、その手順で先頭になる
//    側のサーボで ±PLAN_SCAN_HALF_DEG 測っておく。次の手順では、測った缶の位置から向きと距離を
//    出して首振りを省く。測れなかったとき・地図と合わないときは、次の手順で普通に首振りする
//    （動きは変わらない。時間だけ余分にかかる）。動かすサーボは 1 個だけ。
//==================================================================
void premeasureStart(unsigned long now) {
  preRunning = false;
  preValid = false;
  if (!PREMEASURE_DURING_STOP) return;
  uint16_t nxt = planStep + 1;
  if (nxt >= PLAN_N) nxt = PLAN_LOOP_FROM;
  PlanStep s = stepAt(nxt);
  int8_t lead = s.lead;
  int8_t can = s.can - 1;
  preNextStep = nxt;
  preNextCan = can;
  preNextLead = lead;
  float th = 0, dd = 0;
  if (!canAim(lead, can, th, dd)) return;     // 100cm より遠い（次の手順は移動だけ）
  if (fabs(th) > scanLimit(lead)) return;     // サーボを振っても届かない向き
  scanStart(lead, PLAN_SCAN_HALF_DEG, SCAN_STEP_DEG,
            scanCenterDeg(lead, th, PLAN_SCAN_HALF_DEG), now);
  preRunning = true;
  if (LOG_DETAIL) {
    Serial.print(F("# premeasure step=")); Serial.print(nxt);
    Serial.print(F(" can=")); Serial.print(can + 1);
    Serial.print(F(" th=")); Serial.println(th, 1);
  }
}
void premeasureFinish() {
  preRunning = false;
  if (sc != SC_DONE) return;
  sc = SC_IDLE;                                // サーボは SC_RETURN_WAIT で正面に戻っている
  float th = 0, dd = 0;
  bool expect = canAim(preNextLead, preNextCan, th, dd);
  if (scanPickCan(false, preNextLead, preNextCan) && bestRank == 0) {
    float cx, cy;
    canPosFromScan(preNextLead, bestTheta, bestD, cx, cy);
    // 測った距離・向きが地図の予想から大きくずれていたら、缶と取り違えた可能性があるので使わない
    if (expect && fabs(bestD - dd) <= PRE_MATCH_CM && fabs(bestTheta - th) <= 30.0) {
      preValid = true;
      preForStep = preNextStep;
      preCan = preNextCan;
      preX = cx;
      preY = cy;
      if (LOG_DETAIL) {
        Serial.print(F("# premeasured d=")); Serial.print(bestD, 1);
        Serial.print(F(" th=")); Serial.print(bestTheta, 1);
        Serial.print(F(" at ")); Serial.print(cx, 1); Serial.print(','); Serial.println(cy, 1);
      }
      return;
    }
  }
  preValid = false;
  if (LOG_DETAIL) Serial.println(F("# premeasure failed"));
}

// 首振りの結果から、狙う缶の向きを選ぶ（戻り値: 見つかったか）
//   計画は缶の番号を持っているので、まずその缶の位置と合う読みを探す。
//   狭い首振りで合わなければ広い首振りへ回す（壁や別の缶を缶と取り違えて寄らないため）。
//   広い首振りでも合わないときだけ、すぐ近く（WIDE_NEAR_CM 以内）の物を缶とみなす。
// side: 測った側（+1 前 / -1 後ろ）、tgt: 狙う缶（0〜11）。停止中に測るときは、止まった手順の
//   planLead/target ではなく次の手順の側と缶を渡すので、引数にした。
bool scanPickCan(bool wide, int side, int tgt) {
  int bi = -1, brank = 99;
  float bd = 1e9;
  for (int i = 0; i < scN; i++) {
    float d = scD[i];
    if (d <= 0 || d > FRONT_MAX_CM) continue;
    float cx, cy;
    canPosFromScan(side, scanAngle(i), d, cx, cy);
    int idx;
    if (CAN_REL_ON) idx = matchCanRel(cx, cy);        // 【2026.12.17 缶基準】予想位置でいちばん近い缶
    else idx = matchCan(cx, cy);
    int rank;
    if (idx == tgt) {
      rank = 0;                                      // 狙う缶
      if (CAN_REL_ON) {
        // 窓を広げたぶんの取り違えを防ぐ: 向きが予想から外れた読みと、いま取った缶のすぐ近くの読みは
        //   狙う缶とみなさない（rank 1 に落とす。隣の缶 41cm の中間で取り違えないため）
        float th = 0, dd = 0;
        if (!canAim(side, tgt, th, dd) || fabs(wrap180(scanAngle(i) - th)) > CANREL_WIN_DEG) rank = 1;
        else if (lastDoneCan >= 0) {
          float ex = cx - canEX(lastDoneCan), ey = cy - canEY(lastDoneCan);
          if (ex * ex + ey * ey <= CANREL_DONE_EXCL_CM * CANREL_DONE_EXCL_CM) rank = 1;
        }
      }
    }
    else if (idx >= 0) rank = 1;                     // 地図の別の缶
    else if (wide && d <= WIDE_NEAR_CM) rank = 2;     // すぐ近くの物だけ缶とみなす
    else continue;
    if (rank < brank || (rank == brank && d < bd)) { bi = i; brank = rank; bd = d; }
  }
  if (bi < 0) return false;
  bestRank = (int8_t)brank;
  bestTheta = scanCenter(bi);
  bestD = scD[bi];
  return true;
}

// 【2026.12.16 Rev.1.1】完了の条件（実施要項 p1）。写真と距離の両方がそろっているときだけ true。
//   写真: 先頭側のフォトセンサが CIRCLE_CONFIRM 回連続で黒（円）。
//   距離: この寄りで測った最小の読みが DONE_CM 以内（缶の面まで近い）、または近すぎて測れなくなった
//   （apClose: 10cm 以内の読みがあったのに、いまは反射が返らない）。
//   距離を「最小の読み」で見るのは、缶が先頭側の軸から 25〜30° それると、止まった所では距離センサの
//   ビーム（±13〜22°）から外れて壁を測ることがあるため（壁の読みは大きいので最小をとれば混ざらない）。
bool apPhotoSeen() { return blackCount(leadSide) >= CIRCLE_CONFIRM; }
bool apSonarNear() { return (apMinD > 0 && apMinD <= DONE_CM) || apClose; }

// 取りに行けなかったときの扱い
void approachFailed(unsigned long now) {
  motionAbort(now);
  retryStep(now, F("approach failed"));
}

void enterComplete(unsigned long now, const __FlashStringHelper* why) {
  nCmpPhotoSonar++;
  if (LOG_DETAIL) {
    Serial.print(F("# complete can ")); Serial.print(grabbing + 1);
    Serial.print(F(" d=")); Serial.print(apLastD, 1);
    Serial.print(F(" by ")); Serial.print(why);
    // 完了理由ごとの回数（Rev.1.1 では写真 AND 距離の1通りだけ。ほかは測り直しの回数）
    Serial.print(F(" photo+sonar=")); Serial.print(nCmpPhotoSonar);
    Serial.print(F(" giveup=")); Serial.print(nPulseGiveUp);
    Serial.print(F(" nearcan=")); Serial.print(nNearCanStop);
    Serial.print(F(" pulse=")); Serial.println(nPulsePress);
  }
  setState(M_COMPLETE, now);
}

// 回る前に動く向きを選ぶ（+1 前 / -1 後ろ / 0 動かない）。作戦05・06・08 の 3 つを 1 つにした。
//   動いた先で「その旋回ができるか」（テープ・缶）と「動いた先から目標まで走れるか」を見る。
//   いまの余裕より NUDGE_GAIN_CM 以上よくならないときは動かない（動くと余計に危ない）。
int nudgeDirForTurn(float th) {
  float here = turnMarginAt(px, py, th);        // 缶に当たるなら -1
  float best = -1e9;
  int dir = 0;
  if (NUDGE_BY_CENTER) {
    // 最初のエンジンの決め方: フィールドの中心へ近づく側（前 +1 / 後ろ -1）
    float fwd = (FIELD_W_CM / 2 - px) * sin(ph * DEG_TO_RAD) - (FIELD_H_CM / 2 - py) * cos(ph * DEG_TO_RAD);
    return (fwd >= 0) ? +1 : -1;
  }
  float fx = sin(ph * DEG_TO_RAD), fy = -cos(ph * DEG_TO_RAD);
  for (int k = -1; k <= 1; k += 2) {
    float x = px + k * NUDGE_CM * fx, y = py + k * NUDGE_CM * fy;
    if (NUDGE_PATH_CHECK && legMinClear(x, y, goalX, goalY, th) < PATH_MARGIN_CM) continue;
    // 【2026.12.17 缶基準】動いた先で車体の角がテープに近すぎる向きへは動かない。NUDGE_ALWAYS では
    //   「良くならなくても動く」ので、手順を飛ばすたびに 6cm ずつテープへ寄り、動いている最中に場外へ
    //   出ていた（sim の 06、缶のずれ 2cm の 5 本中 3 本・地図基準でも同じ。左上の角 x≈15〜25・y≈66）。
    //   動いている間は境界の判定（checkBoundary）が効かないので、動く前に止める
    if (bodyClearance(x, y, ph) < WALL_GUARD_CM + pathMarginNow()) continue;
    float c = turnMarginAt(x, y, th);
    if (c > best) { best = c; dir = k; }
  }
  if (dir == 0) return 0;
  // 同じ姿勢で 2 回目に動くときは、1 回目と同じ向きのときだけ動く。逆向きに動くと、
  //   行って戻る動きをくり返して同じ場所から動けなくなる（sim の 06 の走行で 154 秒）。
  //   1 回目と逆向きがよいときは、動かずに「回る／飛ばす」に任せる
  if (nudgeDir != 0 && dir != nudgeDir) return 0;
  // 回りにくい（余裕が足りない）ときは、良くならなくても動く（NUDGE_ALWAYS）。
  //   余裕がまだあるときは、NUDGE_GAIN_CM 以上良くならないと動かない
  if (!NUDGE_ALWAYS && best <= here + NUDGE_GAIN_CM) return 0;
  nudgeDir = (int8_t)dir;
  return dir;
}

// 回る前に動いてから、状態 back へ戻る（作戦05・06・08 の nudge を 1 つにした）
bool nudgeBeforeTurn(float th, uint8_t back, unsigned long now) {
  if (nudgeCount >= NUDGE_MAX) return false;
  int d = nudgeDirForTurn(th);
  if (d == 0) return false;
  nudgeCount++;
  nudgeBack = back;
  if (LOG_DETAIL) { Serial.print(F("# nudge ")); Serial.println(d > 0 ? F("fwd") : F("back")); }
  motionDrive(NUDGE_CM, d, PWM_SLOW, now);
  setState(M_POSE_TURN_NUDGE, now);
  return true;
}

// 走る道がテープに近いとき、飛ばす前に NUDGE_CM 動いてやり直す（作戦08）
bool stepAside(unsigned long now) {
  if (!PATH_STEP_ASIDE_ON || nudgeCount >= NUDGE_MAX) return false;
  float fx = sin(ph * DEG_TO_RAD), fy = -cos(ph * DEG_TO_RAD);
  float here = bodyClearance(px, py, ph);
  float cf = bodyClearance(px + NUDGE_CM * fx, py + NUDGE_CM * fy, ph);
  float cb = bodyClearance(px - NUDGE_CM * fx, py - NUDGE_CM * fy, ph);
  float need = (skipStreak >= 2) ? 0.0 : NUDGE_GAIN_CM;   // 続けて飛ばすときは少しでも良い方へ
  if (max(cf, cb) <= here + need) return false;
  bool fwd = (cf >= cb);
  nudgeCount++;
  nudgeBack = M_POSE_TURN;
  if (LOG_DETAIL) {
    Serial.print(F("# path near tape: aside "));
    Serial.print(here, 2);
    Serial.print(F(" -> "));
    Serial.println(fwd ? cf : cb, 2);
  }
  motionDrive(NUDGE_CM, fwd ? +1 : -1, PWM_SLOW, now);
  setState(M_POSE_TURN_NUDGE, now);
  return true;
}

// 境界を踏んだ: 止めて、壁から遠ざかる向きへ戻る動きに入る
void startEscape(unsigned long now) {
  motionAbort(now);
  escapeDir = awayDir();
  setState(M_ESCAPE, now);
}

// その側のフォトセンサの黒が境界か（1: 境界 / 0: 円・黒でない / -1: 距離センサが測定中）
//   【2026.12.17 缶基準 v4】checkBoundary から分けた（中身は今までの判定のまま）
int8_t blackIsBoundary(int side) {
  if (blackCount(side) < BOUNDARY_CONFIRM) return 0;
  // いま完了した缶の円の上を走っている間は境界にしない（円は黒く、テープとつながって見える）
  if (photoOnCan(side, lastDoneCan)) return 0;
  // 黒が円かもしれないとき（缶の近く）は境界にしない
  if (ms == M_APPROACH && (apClose || (apLastD > 0 && apLastD <= SLOW_ZONE_CM))) return 0;
  // 【2026.12.17 缶基準】缶基準では、地図の予想位置より「いま先頭側に物（缶）が見えるか」を先に信じる。
  //   物が見えなければ、予想位置（canEX/EY）での円の判定を保険に使い、それでも当たらなければ境界にする
  if (!CAN_REL_ON && circleByMap(side)) return 0;
  float d = ping(side);
  if (d < 0) return -1;                        // 測定中: この周期は何もせず、次の周期で決める
  if (d > 0 && d <= BOUNDARY_SONAR_CM) {
    if (LOG_DETAIL) Serial.println(F("# black on a circle (can ahead)"));
    return 0;                                  // 円の上。境界ではないので、そのまま続ける
  }
  if (CAN_REL_ON && circleByMap(side)) return 0;
  return 1;
}

// 境界の判定（最優先）。true を返したら境界を踏んだので戻る動きに入った
//   【2026.12.17 缶基準 v4】POSE_TURN・POSE_FACE の旋回中も、推定の車体の角の余裕を見る。姿勢に着いた
//   直後の POSE_FACE の旋回で場外に出ていた（sim の t10 j2_s1、26.5 秒）
bool checkBoundary(unsigned long now) {
  if (ms == M_ESCAPE) return false;                // 戻っている最中は見ない
  // 手順の姿勢へ向く旋回（POSE_TURN・POSE_FACE）だけ。ALIGN（缶へ向く小さな旋回）は円の上で回るので見ない
  bool turning = TURN_GUARD && mv == MV_TURN && (ms == M_POSE_TURN || ms == M_POSE_FACE);
  int side = 0;
  if (!turning) {
    if (ms == M_POSE_DRIVE && mv == MV_DRIVE) side = goalDir;
    else if (ms == M_POSE_CREEP && mv == MV_DRIVE) side = goalDir;
    else if (ms == M_POSE_FINAL && mv == MV_DRIVE) side = planLead;
    else if (TURN_GUARD && ms == M_POSE_TURN_NUDGE && mv == MV_DRIVE) side = mvDir;   // 【v4】逃げ・nudge の直進
    else if (ms == M_APPROACH) side = leadSide;
    if (side == 0) return false;
  }
  // フォトセンサは車体の角より 2cm 内側にあるので、車体が先にテープを越えることがある。
  //   推定位置で車体の角がテープに近すぎる（WALL_GUARD_CM 未満）ときも、境界と同じ扱いにする。
  //   【v4】旋回中は、回り始めたとき（mvClear0）より余裕が減って WALL_GUARD_CM を切ったときだけ止める
  //   （テープ際の姿勢から回り始めた瞬間に止まり続けないように）
  float clr = bodyClearance(px, py, ph);
  bool nearTape = turning ? (clr < WALL_GUARD_CM && mvClear0 >= WALL_GUARD_CM)
                          : ((ms == M_POSE_DRIVE || ms == M_POSE_CREEP || ms == M_POSE_FINAL ||
                              ms == M_APPROACH) && clr < WALL_GUARD_CM);
  // 【v4】旋回中に踏んだときは、前後に走って戻るのではなく、回り始めた向きへ回し戻す（角が振り出した
  //   のを逆にたどるので、確実にテープから離れる。前後に走ると斜めの姿勢では角がさらに出ることがある）
  if (nearTape) {
    Serial.println(F("# body near tape"));
    if (turning) escTurnH = mvFromH;
    startEscape(now);
    return true;
  }
  // 【v4】旋回中はフォトセンサの黒では止めない。前後両方を見る形を sim の 06 で試したところ、旋回中の
  //   「# BOUNDARY」221 回はすべて円の上（真の位置でフォトセンサがテープから 2.5cm 以上内側）で、
  //   テープを踏んだのは 0 回だった（取った缶の円の上で回るため）。旋回中は推定の車体の角だけで見る
  if (turning) return false;
  int8_t r = blackIsBoundary(side);
  if (r < 0) return true;                          // センサが測定中: この周期は何もせず次で決める
  if (r > 0) {
    Serial.println(F("# BOUNDARY"));
    startEscape(now);
    return true;
  }
  return false;
}

void updateMission(unsigned long now) {
  bool entry = msEntry;
  msEntry = false;

  if (checkBoundary(now)) return;

  switch (ms) {
    case M_WAIT_START:
      if (now - msEnter >= START_DELAY_MS) {
        px = START_X; py = START_Y; ph = START_H;   // スタート位置（【実測 12-16】中央）
        planStep = 0;
        enterStep(now);                            // 手順 0 から
      }
      break;

    case M_POSE_TURN: {              // 目標姿勢のほうへ向く（前進と後退で回る角度が小さいほう）
      if (entry) {
        float dGoal = distTo(goalX, goalY);
        if (dGoal < POSE_NEAR_CM) { goalDir = +1; setState(M_POSE_FACE, now); break; }
        // 残りが近ければ、向きを変えずに前後だけで寄る（作戦12s）。近い目標へ向き直そうとすると
        //   60° 以上回ることがあり、テープ際では回れないので「回る前に動く」に入って缶に当たった
        if (POSE_CREEP_ON && dGoal < POSE_CREEP_CM) {
          float proj = dGoal * cos(wrap180(bearingTo(goalX, goalY) - ph) * DEG_TO_RAD);
          if (fabs(proj) < 0.4) { setState(M_POSE_FACE, now); break; }
          goalDir = (proj >= 0) ? +1 : -1;
          motionDrive(fabs(proj), goalDir, PWM_SLOW, now);
          setState(M_POSE_CREEP, now);
          break;
        }
        float b = bearingTo(goalX, goalY);
        float e = wrap180(b - ph);
        float th = (fabs(e) <= 90) ? b : b + 180;
        goalDir = (fabs(e) <= 90) ? +1 : -1;
        goalTh = th;
        // 走る道がテープに近すぎる手順は飛ばす（推定が 1〜2cm ずれても場外に出ないように）
        if (!pathFits(goalX, goalY, th) && dGoal > 5.0) {
          if (stepAside(now)) break;
          if (skipStreak < SKIP_STREAK_FORCE) {   // 飛ばし続けたら、飛ばすのをやめて走る（下の定数）
            if (LOG_DETAIL) { Serial.print(F("# path near tape ")); Serial.println(legMinClear(px, py, goalX, goalY, th), 2); }
            skipStep(now, F("path near tape"));
            break;
          }
          if (LOG_DETAIL) Serial.println(F("# path near tape: go anyway"));
        }
        // 回ると車体の角が場外に出る・缶に当たるときは、先に余裕の増える側へ動いてから回る
        if (!turnFits(th)) {
          if (nudgeBeforeTurn(th, M_POSE_TURN, now)) break;
          // 【2026.12.17 缶基準 v4】回ると車体の角がテープの外に出る（余裕が 0 未満）のが続いたら、
          //   テープから離れる逃げをする。逃げが無いと、テープ際の姿勢で NUDGE 6cm の往復と手順の
          //   飛ばしを 180 秒続けて止まる（sim の t10 j4_s1 で 473 回・j2_s6 で 488 回）
          bool outTurn = (turnMarginAt(px, py, th) < 0);
          if (TAPE_ESCAPE && outTurn && ++turnBlockStreak >= TURN_BLOCK_FOR_ESCAPE) {
            int ed = awayDir();                  // 壁から遠ざかる向き（+1 前 / -1 後ろ）
            float sc = bodyClearance(px + ed * NUDGE_CM * sin(ph * DEG_TO_RAD),
                                     py - ed * NUDGE_CM * cos(ph * DEG_TO_RAD), ph);
            // 動いた先の車体の角の余裕が増えるときだけ逃げる。増えない・回数を超えたときは、
            //   その場で往復し続けずに ESCAPE と同じく awayDir 側へ ESCAPE_CM 戻る
            if (++tapeEscapes <= TAPE_ESCAPE_TRIES &&
                sc > bodyClearance(px, py, ph) + TAPE_ESCAPE_GAIN_CM) {
              turnBlockStreak = TURN_BLOCK_FOR_ESCAPE - 1;   // まだ回れないときは、続けて逃げる
              nudgeBack = M_POSE_TURN;
              if (LOG_DETAIL) Serial.println(F("# tape escape"));
              motionDrive(NUDGE_CM, ed, PWM_SLOW, now);
              setState(M_POSE_TURN_NUDGE, now);
              break;
            }
            startEscape(now);
            break;
          }
          if (!outTurn) turnBlockStreak = 0;
          // 飛ばし続けたら回る（回らずに飛ばし続けると、動かないまま時間切れになる）
          if (SKIP_IF_TURN_BLOCKED && skipStreak < SKIP_STREAK_FORCE) {
            skipStep(now, F("turn near tape"));
            break;
          }
          // 【2026.12.17 缶基準】飛ばし続けても、回ると車体の角がテープの外に出る（余裕が 0 未満）ときは
          //   回らずに飛ばす。sim の 06 では、左上の角（x≈24・y≈67）で手順を 4 回飛ばしたあと回って、
          //   後ろの角が上のテープを越えて場外になっていた（缶のずれ 2〜4cm・間隔 39cm の走行の大半）
          if (outTurn) {
            skipStep(now, F("turn out"));
            break;
          }
        }
        turnBlockStreak = 0;   // 【2026.12.17 缶基準 v4】回れたので、回れない回数の数えを戻す
        tapeEscapes = 0;
        motionTurnTo(th, now);
      } else if (motionDone()) {
        setState(M_POSE_DRIVE, now);
      }
      break;
    }

    case M_POSE_CREEP:               // 向きを変えずに前後だけで寄った。動き終わったら向きを合わせる
      if (!entry && motionDone()) setState(M_POSE_FACE, now);
      break;

    case M_POSE_DRIVE:
      if (entry) {
        motionDrive(distTo(goalX, goalY), goalDir,
                    goalDir > 0 ? PWM_CRUISE : PWM_BACK, now, STEER_ON ? goalTh : -1);
      } else if (motionDone()) {
        // 着いたつもりでも計画の姿勢から離れていたら、向きを合わせる前に寄り直す（作戦16）。
        //   先に向きを合わせると、ずれた位置のまま回すことになり、角がテープを越える
        if (POSE_FIX_ON && distTo(goalX, goalY) > POSE_FIX_TOL_CM && poseFix < POSE_FIX_MAX) {
          poseFix++;
          if (LOG_DETAIL) { Serial.print(F("# pose fix d=")); Serial.println(distTo(goalX, goalY), 1); }
          setState(M_POSE_TURN, now);
          break;
        }
        setState(M_POSE_FACE, now);
      }
      break;

    case M_POSE_FACE:                // 目標姿勢の向きに合わせる
      if (entry) {
        // 最後の向き直しでも、回るあいだに車体の角が場外に出る・缶に当たることがある。
        //   回せないときは、余裕の増える側へ動いてから回す（NUDGE_ON_FACE）
        if (NUDGE_ON_FACE && !turnFits(goalH)) {
          if (nudgeBeforeTurn(goalH, M_POSE_FACE, now)) break;
          if (SKIP_IF_TURN_BLOCKED && skipStreak < SKIP_STREAK_FORCE) {
            skipStep(now, F("face near tape"));
            break;
          }
          // 【2026.12.17 缶基準 v4】飛ばし続けても、回ると車体の角がテープの外に出る（余裕が 0 未満）向き直しは
          //   しない（POSE_TURN と同じ）。sim の t10 j2_s1 で、手順を続けて飛ばしたあと（SKIP_STREAK_FORCE 回）の
          //   向き直しで車体の角がテープを越えていた
          if (turnMarginAt(px, py, goalH) < 0) {
            skipStep(now, F("face out"));
            break;
          }
        }
        motionTurnTo(goalH, now);
      } else if (motionDone()) {
        // 目標姿勢から大きくずれていたら、もう一度やり直す（作戦12s）
        float perr = distTo(goalX, goalY);
        float herr = fabs(wrap180(goalH - ph));
        if (POSE_RETRY_ON && (perr > POSE_TOL_CM || herr > POSE_TOL_DEG) && poseFix < POSE_FIX_MAX) {
          poseFix++;
          nudgeDir = 0;
          if (LOG_DETAIL) { Serial.print(F("# pose retry d=")); Serial.print(perr, 1); Serial.print(F(" h=")); Serial.println(herr, 1); }
          poseStart(now);
          break;
        }
        planPose++;
        poseFix = 0;
        nudgeDir = 0;
        if (planPose < planPoseN) {
          poseStart(now);
        } else if (faceBack) {         // 手前で向きを合わせた: 先頭側の軸に沿って測り直す位置へ
          faceBack = false;
          motionDrive(faceBackCm, planLead, (planLead > 0) ? PWM_SLOW : PWM_BACK, now, goalH);
          setState(M_POSE_FINAL, now);
        } else {
          setState(M_SCAN, now);       // 着いた: 先頭側のサーボで測り直す
        }
      }
      break;

    case M_POSE_FINAL:               // 測り直す位置への最後の一歩（軸に沿って寄る）
      if (!entry && motionDone()) setState(M_SCAN, now);
      break;

    case M_POSE_TURN_NUDGE:          // 回る前に動いた。動き終わったら、元の状態へ戻る
      if (!entry && motionDone()) setState(nudgeBack, now);
      break;

    case M_SCAN:                     // 取る側のサーボで ±PLAN_SCAN_HALF_DEG 測る
      if (entry) {
        // 止まっている間に測ってあれば、首振りを省いてその値を使う（PREMEASURE_DURING_STOP）
        if (PREMEASURE_DURING_STOP && preValid && preForStep == planStep && preCan == target) {
          preValid = false;
          float th = 0, dd = 0;
          if (aimAt(preX, preY, planLead, th, dd) && fabs(th) <= scanLimit(planLead)) {
            bestTheta = th;
            bestD = dd;
            if (LOG_DETAIL) { Serial.print(F("# use premeasured th=")); Serial.print(th, 1); Serial.print(F(" d=")); Serial.println(dd, 1); }
            setState(M_ALIGN, now);
            break;
          }
        }
        preValid = false;
        // 地図の缶の予想方向を中心に振る（作戦12s。缶が先頭側の軸から 43° になる止まり方をするため）
        float th = 0, dd = 0;
        int center = 0;
        if (SCAN_BY_MAP_ON && canAim(planLead, target, th, dd))
          center = scanCenterDeg(planLead, th, PLAN_SCAN_HALF_DEG);
        scanStart(planLead, PLAN_SCAN_HALF_DEG, SCAN_STEP_DEG, center, now);
        break;
      }
      if (sc != SC_DONE) break;
      sc = SC_IDLE;
      // 狙う缶でなければ、その読みは使わない（隣の缶を狙う缶と取り違えると、計画と違う所へ寄る）
      if (scanPickCan(false, planLead, target) && (!SCAN_NEED_RANK0 || bestRank == 0)) {
        if (LOG_DETAIL) { Serial.print(F("# scan d=")); Serial.print(bestD, 1); Serial.print(F(" th=")); Serial.println(bestTheta, 1); }
        setState(M_ALIGN, now);
      } else {
        setState(M_SCAN_WIDE, now);  // 見つからない: 広く振る（保険）
      }
      break;

    case M_SCAN_WIDE: {
      int wide = (planLead > 0) ? WIDE_F_DEG : WIDE_B_DEG;
      if (entry) { scanStart(planLead, wide, WIDE_STEP_DEG, 0, now); break; }
      if (sc != SC_DONE) break;
      sc = SC_IDLE;
      if (scanPickCan(true, planLead, target) && (!SCAN_NEED_RANK0 || bestRank == 0)) {
        if (LOG_DETAIL) { Serial.print(F("# wide scan d=")); Serial.print(bestD, 1); Serial.print(F(" th=")); Serial.println(bestTheta, 1); }
        setState(M_ALIGN, now);
      } else if (SCAN_BY_MAP_ON && canAim(planLead, target, bestTheta, bestD) && bestD <= 40.0) {
        // センサで狙う缶が見つからなくても、計画は止まる位置を決めてある。地図の缶の向き・距離で
        //   寄る（計画を信じる）。遠すぎるときだけ、やり直す
        if (LOG_DETAIL) { Serial.print(F("# scan by map th=")); Serial.print(bestTheta, 1); Serial.print(F(" d=")); Serial.println(bestD, 1); }
        setState(M_ALIGN, now);
      } else {
        retryStep(now, F("lost"));
      }
      break;
    }

    case M_ALIGN:                    // 測った方向へ向きを合わせる
      if (entry) {
        // ほとんど寄らない手順では向きを変えない（作戦12s）。缶の横 4.6cm に寄って止まる計画で、
        //   缶を向こうとすると 13° 余分に回り、テープとのすき間が 1cm ほどになって場外に出た。
        //   寄るのが 0.5cm なら、向きが 13° ずれていても止まる位置は 0.1cm しか変わらない
        float ap = stepAt(planStep).approach_cm;
        if (ALIGN_MIN_AP_CM > 0 && ap < ALIGN_MIN_AP_CM) {
          if (LOG_DETAIL) { Serial.print(F("# align skip ap=")); Serial.println(ap, 1); }
          setState(M_APPROACH, now);
          break;
        }
        float hA = wrap360(ph + alignAngle(planLead, bestTheta, bestD));
        // テープのそばでは、測った向きに回すと車体の角が場外に出る（作戦16）。計画の姿勢の向き
        //   （plan.h の stop_h）は、計画がすき間を確保して選んだ向きなので、回せないときはその向きを
        //   使う。それも回せないときは、いまの向きのまま寄る（寄る距離は 0.5〜8cm なので、
        //   向きが数度違っても止まる位置はほとんど変わらない）
        if (ALIGN_KEEP_ON && (!turnFits(hA) || !approachFits(hA, planLead))) {
          float hP = stepAt(planStep).stop_h;
          if (turnFits(hP) && approachFits(hP, planLead)) {
            hA = hP;
          } else {
            hA = wrap360(ph);
          }
          if (LOG_DETAIL) { Serial.print(F("# align kept h=")); Serial.println(hA, 1); }
        }
        motionTurnTo(hA, now);
      } else if (motionDone()) {
        setState(M_APPROACH, now);
      }
      break;

    case M_APPROACH: {               // 先頭側の距離センサで寄り、最後は小刻みに押して写真と距離で止まる
      if (entry) {
        apMiss = 0;
        apLastD = bestD;
        apMinD = bestD;
        apClose = (bestD > 0 && bestD <= CLOSE_CM);
        apLastPing = 0;
        apStartOdo = odoDist;
        apMinOdo = odoDist;
        apPhase = AP_CRUISE;
        apPulseN = 0;
      }
      // 時間の上限: 連続で寄る区間は今までどおり（前4秒・後ろ2秒）。押す区間は回数で区切るので、
      //   押し1回ぶんの時間×上限に余裕を足した値にする
      unsigned long limit = (apPhase == AP_CRUISE)
                            ? ((leadSide > 0) ? APPROACH_TIMEOUT_MS : REAR_TIMEOUT_MS)
                            : ((unsigned long)PULSE_MAX * (PULSE_PUSH_MS + PULSE_SETTLE_MS) + 3000UL);
      if (now - msEnter > limit) {
        if (LOG_DETAIL) { Serial.print(F("# approach timeout phase=")); Serial.println(apPhase); }
        nPulseGiveUp++;
        approachFailed(now);
        break;
      }
      // 押している最中: PWM_MIN で PULSE_PUSH_MS だけ押す（押しながらは距離を測れない）
      if (apPhase == AP_PULSE_PUSH) {
        if (now - apPulseT < PULSE_PUSH_MS) {
          setMotors(leadSide * PWM_MIN, leadSide * PWM_MIN);
          break;
        }
        stopMotors(now);              // ブレーキ
        apPulseT = now;
        apPhase = AP_PULSE_CHECK;
        break;
      }
      // 止まった: 写真と距離を読む。そろっていれば完了、そろわなければもう一度押す
      if (apPhase == AP_PULSE_CHECK) {
        if (now - apPulseT < PULSE_SETTLE_MS) break;   // ブレーキのあと車体が止まるまで待つ
        if (now - lastPingMs < SONAR_GAP_MS) break;
        float dp = ping(leadSide);
        if (dp < 0) break;                             // センサが測定中。次の周期に測り直す
        if (dp > 0 && dp <= apLastD + JUMP_CM) apLastD = dp;   // 急に遠い読みは壁（別の物）
        if (dp > 0 && (apMinD <= 0 || dp < apMinD)) { apMinD = dp; apMinOdo = odoDist; }
        if (apPhotoSeen() && apSonarNear()) {           // 完了: 写真 AND 距離（実施要項 p1）
          stopMotors(now);
          enterComplete(now, F("photo+sonar"));
          break;
        }
        // もう一度押してよいか。押すと缶に当たる見込みなら押さずに測り直す（缶に当てない方を優先）
        float travel = speedOf(PWM_MIN) * (PULSE_PUSH_MS + COAST_TAU_MS) / 1000.0;
        float room = apMinD - (odoDist - apMinOdo) - travel;
        if (apPulseN >= PULSE_MAX) {
          if (LOG_DETAIL) { Serial.print(F("# pulse max n=")); Serial.println(apPulseN); }
          nPulseGiveUp++;
          approachFailed(now);
          break;
        }
        if (!(apMinD > 0) || room < GUARD_CM) {
          if (LOG_DETAIL) { Serial.print(F("# pulse stop d=")); Serial.print(apMinD, 1); Serial.print(F(" room=")); Serial.println(room, 1); }
          if (apMinD > 0) nNearCanStop++; else nPulseGiveUp++;
          approachFailed(now);
          break;
        }
        apPulseN++;
        nPulsePress++;
        apPulseT = now;
        apPhase = AP_PULSE_PUSH;
        break;
      }
      // ここから連続で寄る区間（AP_CRUISE）。寄ってよい距離。滑る分を引いて計画より先へ行かせない
      float allow = stepAt(planStep).approach_cm;
      if (APPROACH_COAST_ON && allow > 0.5) {
        float coastApproach = (fabs(vLf) + fabs(vRf)) / 2 * (COAST_TAU_MS / 1000.0);
        allow = max(allow - coastApproach, 0.5);   // 寄り 0.5cm は残す
      }
      float driven = odoDist - apStartOdo;
      // 計画の止まる位置に着いた、または缶が近づいた: 止めて、ここから小刻みに押す
      //   （計画の止まる位置は「押し始める位置」に使う）
      if (driven >= allow || (apLastD > 0 && apLastD <= PULSE_NEAR_CM)) {
        stopMotors(now);
        apPulseT = now;
        apPulseN = 0;
        apPhase = AP_PULSE_CHECK;
        break;
      }
      if (driven > allow + APPROACH_MARGIN_CM) {   // 念のため（計画より大きく走った）
        approachFailed(now);
        break;
      }
      if (now - apLastPing < SONAR_APPROACH_MS || now - lastPingMs < SONAR_GAP_MS) break;
      apLastPing = now;
      float d = ping(leadSide);
      if (d < 0) break;   // センサが前の測定中。見失いには数えず、次の周期で測る
      bool valid = (d > 0) && (d <= apLastD + JUMP_CM);
      if (valid && d <= GUARD_CM) {     // 円が見えないまま缶に当たりそう: 押さずに写真を確かめる
        apLastD = d;
        if (apMinD <= 0 || d < apMinD) { apMinD = d; apMinOdo = odoDist; }
        if (LOG_DETAIL) Serial.println(F("# guard: check photo"));
        stopMotors(now);
        apPulseT = now;
        apPulseN = 0;
        apPhase = AP_PULSE_CHECK;
        break;
      }
      if (apClose && !valid) {          // 近すぎて測れない: 押しながら写真を見る（旧 creep の代わり）
        stopMotors(now);
        apPulseT = now;
        apPulseN = 0;
        apPhase = AP_PULSE_CHECK;
        break;
      }
      if (!valid) {
        if (++apMiss >= APPROACH_MISS_MAX) { if (LOG_DETAIL) Serial.println(F("# lost")); approachFailed(now); }
        break;
      }
      apMiss = 0;
      apLastD = d;
      if (apMinD <= 0 || d < apMinD) { apMinD = d; apMinOdo = odoDist; }
      if (d <= CLOSE_CM) apClose = true;
      int far = (leadSide > 0) ? PWM_CRUISE : PWM_BACK;
      int p = (d - DONE_CM > SLOW_ZONE_CM) ? far : PWM_SLOW;
      setMotors(leadSide * p, leadSide * p);
      break;
    }

    case M_COMPLETE:                 // 止まって LED とブザーを 2.2 秒
      if (entry) {
        skipStreak = 0;
        stopMotors(now);
        digitalWrite(ALARM_pin, HIGH);
        // 位置の直し方（robot_main Rev.0.2 と同じ）。
        //   測った距離から缶の中心の位置を出し、地図でいちばん近い缶を選び直す（CORR_MAX_CM より
        //   遠ければ直さない）。計画の止まる位置へ推定位置を戻すのは使わない（07 で試して、
        //   sim の走行では「位置 1〜2cm・向き 3〜5°」の誤差が積み上がる前に、毎回の距離で直すほうが
        //   よかった。計画の姿勢を信じると、計画と実機のずれをそのまま抱えることになる）
        float hs = wrap360(ph + (leadSide > 0 ? 0 : 180));                // 先頭側が向いている向き
        // 【2026.12.16 Rev.1.1】缶までの距離は、この寄りで測った最小の読み（apMinD）を使う。
        //   止まった所では缶が距離センサのビームの外に出て壁を測ることがあるので、最後の読みではなく
        //   最小の読みのほうが缶までの距離に近い。測れていなければ写真の位置（円の縁）から出す
        float r = (apMinD > 0) ? sonarOffset(leadSide) + apMinD + CAN_R_CM
                               : PHOTO_OFFSET_CM + CIRCLE_R_CM - 1.0;
        float mx = px + r * sin(hs * DEG_TO_RAD), my = py - r * cos(hs * DEG_TO_RAD);
        int ci = -1;
        float cbest = CORR_MAX_CM * CORR_MAX_CM;
        for (int i = 0; i < 12; i++) {
          float dx = mx - canEX(i), dy = my - canEY(i);   // 【2026.12.17 缶基準】予想位置で選ぶ
          if (dx * dx + dy * dy < cbest) { cbest = dx * dx + dy * dy; ci = i; }
        }
        if (ci >= 0) {
          grabbing = ci;
          // 【2026.12.17 缶基準】測った缶の位置と地図の位置の差を覚える。次にこの缶へ向かうときは、
          //   この差だけ地図の缶（と手順の姿勢）をずらして使う。缶の位置は (mx,my)（先頭側の向きに
          //   最小の読みの距離）。寄る前に測った向きへ向きを合わせてから寄るので、横の位置は先頭側の向きに
          //   入っている。寄る前の首振りの読みから横を取る方法は、sim の走行で 5〜10cm 外れた
          //   （ビーム ±13〜22° と 10° 刻みでは、20cm 先の横の位置が決まらない）ので使わない
          if (CAN_REL_ON) {
            if (apMinD > 0) {
              float ox = mx - CAN_X[ci], oy = my - CAN_Y[ci];
              if (ox * ox + oy * oy <= CANREL_OFF_MAX_CM * CANREL_OFF_MAX_CM) {
                // 【v2】ずれを「推定位置の誤差（共通分）」と「この缶の置き方のずれ（残り）」に分ける。
                //   この缶の置き方のずれを覚えていれば、それを引いた残りを推定位置の誤差の候補にする
                bool seen = canSeenMask & ((uint16_t)1 << ci);
                fixEX[fixHead] = ox - (seen ? canOffX[ci] : 0);
                fixEY[fixHead] = oy - (seen ? canOffY[ci] : 0);
                fixHead = (fixHead + 1) % 3;
                if (fixN < CANREL_FIX_N && fixN < 3) fixN++;
                // 【v3】候補が CANREL_FIX_NMIN 個たまるまでは、推定位置も缶の置き方のずれも直さない
                if (fixN >= CANREL_FIX_NMIN) {
                  float vx[3], vy[3];
                  for (uint8_t k = 0; k < fixN; k++) {      // 直近 fixN 個
                    uint8_t j = (fixHead + 3 - 1 - k) % 3;
                    vx[k] = fixEX[j]; vy[k] = fixEY[j];
                  }
                  float gx = median3(vx, fixN), gy = median3(vy, fixN);
                  // 【v3】共通分が CANREL_FIX_DEAD 以上なら、その CANREL_FIX_GAIN 割を直し、上限で切る
                  if (gx * gx + gy * gy >= CANREL_FIX_DEAD * CANREL_FIX_DEAD) {
                    gx *= CANREL_FIX_GAIN; gy *= CANREL_FIX_GAIN;
                    float gl = sqrt(gx * gx + gy * gy);
                    if (gl > CANREL_FIX_MAX) { gx *= CANREL_FIX_MAX / gl; gy *= CANREL_FIX_MAX / gl; }
                    // 缶が地図より (gx,gy) ずれて見えた = 推定位置が実物より (gx,gy) 逆にずれている
                    px -= gx; py -= gy;
                    ox -= gx; oy -= gy;
                    for (uint8_t k = 0; k < 3; k++) { fixEX[k] -= gx; fixEY[k] -= gy; }  // 候補も新しい推定位置の基準へ
                  }
                  // 残り（この缶の置き方のずれ）。2 回目からは半々の平均
                  if (seen) {
                    ox = 0.5f * (ox + canOffX[ci]);
                    oy = 0.5f * (oy + canOffY[ci]);
                  }
                  if (ox * ox + oy * oy < CANREL_DEAD_CM * CANREL_DEAD_CM) { ox = 0; oy = 0; }
                  canOffX[ci] = ox; canOffY[ci] = oy;
                  canSeenMask |= ((uint16_t)1 << ci);
                  // 【v3】直した量 (cx,cy) と残り (ox,oy) の表示は、フラッシュの余裕のため消した（08 で残り 34 バイト）
                }
              }
            }
          }
          // 直すのは「缶までの距離」だけ。向きも、缶の中心線に対する横のずれも直さない
          //   （向きを「地図の缶への向き」に半分寄せると、止まる位置が缶の中心線からずれている
          //   作戦では、かえって向きを壊す。横のずれは測れない）
          float dx = CAN_X[ci] - px, dy = CAN_Y[ci] - py;
          float din = sqrt(dx * dx + dy * dy);
          if (!CAN_REL_ON && POS_FIX_ON && din > 1.0) {   // 【2026.12.17 缶基準】缶基準では地図へ寄せない
            float corr = din - r;              // 缶までの距離を r にする分だけ、缶の向きに沿って動かす
            // 車輪の積算のほうが正確（sim では 0.2cm）なので、測った距離は補助に使う。
            //   1cm 以上ずれていたら 6 割だけ寄せる（測った距離は±1〜2cm ふつうにずれる）
            if (fabs(corr) > POS_FIX_TRIGGER_CM) {
              corr *= 0.6;
              if (corr > POS_FIX_CM) corr = POS_FIX_CM;
              if (corr < -POS_FIX_CM) corr = -POS_FIX_CM;
            } else {
              corr = 0;
            }
            px += dx / din * corr;
            py += dy / din * corr;
          }
        }
        nDone++;
        if (grabbing != lastCan) {
          if (!(visitedMask & (1 << grabbing))) { score += 10; visitedMask |= (1 << grabbing); }
          else score += 2;
        }
        lastCan = grabbing;
        lastDoneCan = grabbing;
        Serial.print(F("# score=")); Serial.print(score);
        Serial.print(F(" n=")); Serial.println(nDone);
      } else if (now - msEnter >= STOP_SETTLE_MS + STOP_MS) {   // 止まるまでの余裕を足した
        // 時間切れ: 停止中の測定が残っていたら、サーボを正面へ戻してから次の手順へ
        if (sc != SC_IDLE) { servoWrite(scSide, 0); sc = SC_IDLE; }
        preRunning = false;
        digitalWrite(ALARM_pin, LOW);
        // 取った缶に車体の角が近いまま向きを変えると、角が缶をかすめて倒す（作戦06）。
        //   缶から離れる側へ BACKOFF_CM 下がってから次の手順へ。下がると場外に近づくときは下がらない
        if (BACKOFF_ON) {
          float nowClr = canClearance(px, py, ph);
          float nx = px - leadSide * BACKOFF_CM * sin(ph * DEG_TO_RAD);
          float ny = py + leadSide * BACKOFF_CM * cos(ph * DEG_TO_RAD);
          if (nowClr < BACKOFF_NEAR_CM && bodyClearance(nx, ny, ph) >= bodyClearance(px, py, ph)) {
            if (LOG_DETAIL) { Serial.print(F("# backoff ")); Serial.print(nowClr, 1); Serial.println(F(" cm from can")); }
            motionDrive(BACKOFF_CM, -leadSide, PWM_SLOW, now);
            setState(M_BACKOFF, now);
            break;
          }
        }
        nextStep(now);
      } else if (PREMEASURE_DURING_STOP && !preStarted && now - msEnter >= STOP_SETTLE_MS) {
        preStarted = true;          // 車輪が止まってから測り始める（LED・ブザーはそのまま）
        premeasureStart(now);
      } else if (preRunning && sc == SC_DONE) {
        premeasureFinish();
      }
      break;

    case M_BACKOFF:                  // 止まったあと、缶から離れてから次の手順へ
      if (!entry && motionDone()) nextStep(now);
      break;

    case M_ESCAPE:                   // 境界を踏んだ: 反対へ戻ってから、もう一度その手順を試す
      if (entry) {
        if (escTurnH >= 0) {             // 【2026.12.17 缶基準 v4】旋回中に踏んだ: 回り始めた向きへ戻す
          motionTurnTo(escTurnH, now);
          escTurnH = -1;
        } else {
          motionDrive(ESCAPE_CM, escapeDir, PWM_SLOW, now);
        }
      } else if (motionDone()) {
        leadSide = planLead;
        escapes++;
        if (escapes >= ESCAPE_MAX) skipStep(now, F("boundary"));
        else poseStart(now);           // いまの姿勢から、同じ目標姿勢を計算し直す
      }
      break;

    case M_RECOVER:                  // 1ループが長すぎたとき: 止めてやり直す
      if (entry) motionAbort(now);
      else if (now - msEnter >= 100) poseStart(now);
      break;
  }
}


//==================================================================
//  試験モード
//==================================================================
uint8_t calStep = 0;
unsigned long calT = 0;

// 距離の表示。反射なし・100cm超は「--」、Echo が High のまま（センサが測定中）は「busy」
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
  Serial.begin(115200);

  // JP1 短絡のため STBY は操作しない。D3 を LOW にすると Vcc とぶつかる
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

  // 版と MODE を出す。文字が化けるときはシリアルモニタの速度が 115200 になっていない
  Serial.print(F("engine Rev.1.5 canrel "));
  Serial.print(PLAN_NAME);
  Serial.print(F(" MODE="));
  Serial.println(MODE);
  if (LOG_DETAIL) {
    Serial.print(F("# plan=")); Serial.print(PLAN_NAME);
    Serial.print(F(" steps=")); Serial.print(PLAN_N);
    Serial.print(F(" loop=")); Serial.print(PLAN_LOOP_FROM);
    Serial.print(F(" premeasure=")); Serial.println(PREMEASURE_DURING_STOP ? F("on") : F("off"));
  }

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
      if (LOG_DETAIL && now - lastPrintMs >= PRINT_MS) {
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
