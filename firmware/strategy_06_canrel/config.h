// config.h — 作戦設定（作戦06 斜めの往復）
//   改訂履歴: 2026.12.17 缶基準 — 直進中の向きの戻し（STEER_ON）を true にした（sim の比較で場外 10→7 本／12 条件）。
//   このファイルは手で書く（sim/plan_to_fw.py が作るのは plan.h とエンジンの写しだけ）。
//   エンジン（strategy_06_diagonal.ino）が先頭で #include "config.h" する。
//   名前と意味はエンジン（firmware/strategy_07_alternate/strategy_07_alternate.ino）の同じ名前の
//   宣言を見ること。値の理由（sim の走行の数字）と【仮】定数の一覧は
//   作戦/06_06_斜めの往復/README.md「ファームウェア」節にある。
//
//   エンジンを直したら、5 作戦すべてで plan_to_fw.py を流し直す（README のコマンド）。
#ifndef CONFIG_H
#define CONFIG_H

//------------------------------------------------------------------
//  機能のフラグ（この作戦で使うもの）
//------------------------------------------------------------------
#define CFG_PREMEASURE_DURING_STOP   false
#define POS_FIX_ON                   true   // 完了時に缶までの距離で推定位置を直す
#define POSE_CREEP_ON                false
#define POSE_FIX_ON                  false
#define POSE_RETRY_ON                false
#define FACE_BACK_ON                 false
#define BACKOFF_ON                   true   // 取ったあと缶から 4cm 離れてから次の手順へ（角で缶を倒さない）
#define CLEAR_TIRES                 false  // 場外・缶までの余裕にタイヤの外側の角も入れる
#define CAN_CLEAR_ON                 true   // 旋回するときに缶との距離も見る
#define STEER_ON                     true   // 【2026.12.17 缶基準】直進中の向きの戻しを入れる（下の理由）
#define ALIGN_KEEP_ON                false
#define APPROACH_COAST_ON            true   // 寄りは滑る分を引いて手前で止める（缶に当てない）
#define NUDGE_ALWAYS                true   // 回りにくいときは、良くならなくても 6cm 動く
#define NUDGE_PATH_CHECK            false   // 動いた先から目標までの道も確かめる
#define NUDGE_ON_FACE                true   // 向きを合わせる前にも 6cm 動く
#define NUDGE_BY_CENTER             false  // 回る前に動く向きを「フィールドの中心へ」で決める
#define APPROACH_JUMP_STOP          true   // 止まったあとの寄り直しで、読みが急に遠くなったら寄らない
#define PATH_STEP_ASIDE_ON           false
#define SKIP_IF_TURN_BLOCKED         true   // 2 回動いても回れないときは、回らずにその手順を飛ばす
#define SCAN_BY_MAP_ON               true 
#define SCAN_NEED_RANK0              false

//------------------------------------------------------------------
//  作戦ごとに変える数値
//------------------------------------------------------------------
#define TURN_PRESTOP_RATIO  0.5f   // 【仮】惰性で回る角度の何割を見込むか
#define TURN_TOL_DEG        2.0f   // 【仮】旋回をやめる角度の誤差
#define TURN_MARGIN_CM      2.5f   // 【仮】旋回してよいテープとの余裕
#define PATH_MARGIN_CM      0.5f   // 【仮】走る道がテープにこれ以上近ければ、その手順は飛ばす
// 繰り返し区間（PLAN_LOOP_FROM 以降）だけ別の余裕にするための値（エンジンの turnMarginNow）。
//   この作戦の計画は **1 周目 2.0cm・斜めの往復 1.3cm** の 2 種類のすき間でできている（2026-12-16 決定）。
//   往復の 2 手順は缶の正面で止まるので、前端と缶の表面のすき間は
//   19.61 − 15.0 − 3.25 = 1.36cm が上限（2.0cm にはできない）。1 周目と同じ 2.5cm の判定で見ると
//   往復の手順が「道がテープに近い／回れない」で飛ぶので、往復だけ計画のすき間に合わせる。
//   場外は checkBoundary（WALL_GUARD_CM 0.5cm）と ESCAPE で守る（判定が甘くなる分の保険）。
//   ほかの作戦は TURN_MARGIN_CM と同じ値を入れる（動きは変わらない）。
// 往復は 12 番目（0 始まり）の手順から始まる。PLAN_LOOP_FROM は継ぎ目の都合で 14 なので、
//   往復の最初の 2 手順（12・13）が 1 周目の判定にならないよう、ここで 12 を指定する
#define ROUND_TRIP_FROM     12
#define TURN_MARGIN_LOOP_CM 1.0f   // 【仮】繰り返し区間（斜めの往復）の旋回の余裕
#define PATH_MARGIN_LOOP_CM 0.2f   // 【仮】繰り返し区間（斜めの往復）の走る道の余裕
// 【2026.12.17 缶基準】STEER_ON を true にした理由（sim の 12 条件、シードは各 yaml のとおり）
//   06 の計画は止まる姿勢がテープから 2.0〜3.0cm しかない。旋回のあとの向きのずれが 2〜3° 残ると、
//   40cm の直進で横に 2cm それ、そのまま車体の角がテープを越えて場外になる（v3 の場外は 36 本中 25 本）。
//   直進中に向きを戻すと、12 条件で場外 10→7 本・成立 97→132 回・得点 570→610 になった。
//   強くすると（STEER_GAIN 0.6・STEER_PWM_MAX 12）場外は同じ 7 本だが缶に当たる回数が 10→14 に増えた。
//   ゲインを上げるより、まず向きを戻すだけで足りる。
#define NUDGE_GAIN_CM       0.5f   // 【仮】動いて回る余裕がこれだけ良くならなければ動かない
#define NUDGE_MAX           4      // 【仮】1 手順で、回る前に動く回数
// 止まる位置が缶の表面から 1.36cm（前）・1.86cm（後ろ）しかない計画なので、缶とのすき間を 1cm 見る
#define TURN_CAN_MIN_CM     1.0f   // 【仮】向きを変えるあいだ、缶とのすき間をこれ以上にする
#define STEER_GAIN          0.3f   // 【仮】（STEER_ON のときだけ。0.6 にすると缶に当たる回数が増えた）【2026.12.17 缶基準】
#define STEER_PWM_MAX       6      // 【仮】
#define POSE_FIX_TOL_CM     1.0f   // 【仮】
#define POSE_TOL_CM         1.2f   // 【仮】
#define POSE_TOL_DEG        1.5f   // 【仮】
#define POSE_FIX_MAX        2      // 【仮】
#define POSE_CREEP_CM       3.5f   // 【仮】
#define STOP_FIX_MAX_TRIES  2      // 【仮】寄り直す回数
#define STOP_FIX_MAX_DIFF_CM 0.0f  // 【仮】読みが計画とこれ以上違うときは寄らない（0 で見ない）
// 止まったあと、缶までのすき間が 2.5cm 未満なら 4cm 下がってから向きを変える
#define BACKOFF_CM          4.0f   // 【仮】缶から離れる距離
#define BACKOFF_NEAR_CM     2.5f   // 【仮】缶までのすき間がこれ未満のときだけ下がる
#define FACE_BACK_MIN_DEG   90.0f  // 【仮】（FACE_BACK_ON のときだけ）
#define FACE_BACK_CM        10.0f  // 【仮】
#define PRE_MATCH_CM        4.0f   // 【仮】
#define ALIGN_MIN_AP_CM     0.0f   // 【仮】
#define SETTLE_STOP_CMS     0.0f   // 【仮】
#define SETTLE_MAX_MS       400    // 【仮】
#endif  // CONFIG_H
