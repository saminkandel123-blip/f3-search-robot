// config.h — 作戦設定（作戦08 外周前後交互→ポケット往復、缶基準版）
//   改訂履歴: 2026.12.17 缶基準 — NUDGE_ON_FACE を true、TURN_MARGIN_CM を 2.0、TURN_MARGIN_LOOP_CM を
//   2.5 にした（sim の 40 条件で場外 30→20 本、(a) 30/30 場外→160/160。理由は下の各定数のコメント）。
//   このファイルは手で書く（sim/plan_to_fw.py が作るのは plan.h とエンジンの写しだけ）。
//   エンジン（strategy_08_canrel.ino）が先頭で #include "config.h" する。この .ino は
//   firmware/strategy_06_canrel/strategy_06_canrel.ino の写しで、中身は手で直さない。
//   名前と意味はエンジンの同じ名前の宣言を見ること。値の理由（sim の走行の数字）と【仮】定数の
//   一覧は 作戦/08_外周前後交互_ポケット往復/結果/2026-12-17_缶基準/レポート.md にある。
//   缶基準の定数（CANREL_*）はエンジンの既定のまま。このファイルでは上書きしていない。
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
#define POSE_FIX_ON                  true 
#define POSE_RETRY_ON                false
#define FACE_BACK_ON                 true   // 最後に 150〜160° 回す所は、先に軸へ 10cm 下がってから向きを合わせる
#define BACKOFF_ON                   false
#define CLEAR_TIRES                 true  // 場外・缶までの余裕にタイヤの外側の角も入れる
#define CAN_CLEAR_ON                 false
#define STEER_ON                     true   // 直進中に向きを戻す（ポケットは止まる位置がテープから 17cm）
#define ALIGN_KEEP_ON                false
#define APPROACH_COAST_ON            false
#define NUDGE_ALWAYS                false  // 回りにくいときは、良くならなくても 6cm 動く
#define NUDGE_PATH_CHECK            true   // 動いた先から目標までの道も確かめる
// 【2026.12.17 缶基準】缶基準では姿勢が数 cm ずれるので、向きを合わせる前にも 6cm 動いて旋回の余裕を作る。
//   この 1 行だけ変えた sim（40 条件）で (a) 30/30 場外 → 152/160、場外 30/40 → 26/40、衝突 39 → 45。
//   3 行まとめた C5 で (a) 160/160・場外 20/40・衝突 44【仮】
#define NUDGE_ON_FACE                true   // 【2026.12.17 缶基準】向きを合わせる前にも 6cm 動く【仮】
#define NUDGE_BY_CENTER             false  // 回る前に動く向きを「フィールドの中心へ」で決める
#define APPROACH_JUMP_STOP          true   // 止まったあとの寄り直しで、読みが急に遠くなったら寄らない
#define PATH_STEP_ASIDE_ON           true   // 走る道がテープに近いとき、飛ばす前に 6cm 動いてやり直す
#define SKIP_IF_TURN_BLOCKED         false
#define SCAN_BY_MAP_ON               true 
#define SCAN_NEED_RANK0              false

//------------------------------------------------------------------
//  作戦ごとに変える数値
//------------------------------------------------------------------
#define TURN_PRESTOP_RATIO  0.5f   // 【仮】惰性で回る角度の何割を見込むか
#define TURN_TOL_DEG        2.0f   // 【仮】旋回をやめる角度の誤差
// 地図基準では、計画が回転にも 2cm の余裕を持たせているので、2cm 台の回転を動いて避けようとすると
//   動いた先で次の直進がテープに近くなり、その手順を飛ばすことになった（sim の走行で 7 回）。そこで
//   地図基準では 1.2cm にしていた。
// 【2026.12.17 缶基準】缶基準では姿勢が数 cm ずれるので、旋回でテープに近づく分を先に広げる。2.0cm に
//   すると (a) 160/160・場外 22/40（旋回の余裕だけ 2.0/2.0 にした C3）。直進の余裕は下の
//   PATH_MARGIN_CM で別に見るので、ここでは変えない【仮】
#define TURN_MARGIN_CM      2.0f   // 【仮】【2026.12.17 缶基準】旋回してよいテープとの余裕（地図基準は 1.2）
#define PATH_MARGIN_CM      0.5f   // 【仮】走る道がテープにこれ以上近ければ、その手順は飛ばす
// 繰り返し区間（PLAN_LOOP_FROM 以降）だけ別の余裕にする。作戦06 は 1 周目 2.0cm・
//   斜めの往復 1.3cm の計画なので、往復だけ計画のすき間に合わせる。ほかの作戦は同じ値（動きは変わらない）
// 【2026.12.17 缶基準】作戦08 の繰り返し区間はポケット往復（缶 1 番と 12 番）で、12 番を取ったあとの
//   旋回の余裕が計画で 2.17cm しかない（plan.h の 42 手順を sim の bodyClearance で出した値）。そこで 2.5cm に
//   広げる。2.0cm（C3）から 2.5cm（C5）にすると場外 22/40 → 20/40、(d) の 4 本は平均 153 点・場外 0【仮】
#define TURN_MARGIN_LOOP_CM 2.5f   // 【仮】【2026.12.17 缶基準】繰り返し区間の旋回の余裕（地図基準は 1.2）
#define PATH_MARGIN_LOOP_CM 0.5f   // 【仮】繰り返し区間の走る道の余裕
#define NUDGE_GAIN_CM       0.5f   // 【仮】動いて回る余裕がこれだけ良くならなければ動かない
#define NUDGE_MAX           2      // 【仮】1 手順で、回る前に動く回数
#define TURN_CAN_MIN_CM     1.0f   // 【仮】（CAN_CLEAR_ON のときだけ）
#define STEER_GAIN          0.3f   // 【仮】直進中に向きを戻す強さ（1° のずれにこの PWM 差）
#define STEER_PWM_MAX       6      // 【仮】左右でつける PWM の差の上限
#define POSE_FIX_TOL_CM     1.0f   // 【仮】（POSE_FIX_ON のときだけ）
#define POSE_TOL_CM         0.0f   // 【仮】
#define POSE_TOL_DEG        0.0f   // 【仮】
#define POSE_FIX_MAX        2      // 【仮】
#define POSE_CREEP_CM       3.5f   // 【仮】
#define STOP_FIX_MAX_TRIES  2      // 【仮】寄り直す回数
#define STOP_FIX_MAX_DIFF_CM 0.0f  // 【仮】読みが計画とこれ以上違うときは寄らない（0 で見ない）
#define BACKOFF_CM          4.0f   // 【仮】（BACKOFF_ON のときだけ）
#define BACKOFF_NEAR_CM     2.5f   // 【仮】
// これより大きい向き直しを危険とみなし、先頭側の軸に沿って 10cm 手前まで下がってから向きを合わせる
#define FACE_BACK_MIN_DEG   90.0f  // 【仮】
#define FACE_BACK_CM        10.0f  // 【仮】下がる距離（長いほど余裕は増えるが、寄る軸から横にずれやすい）
#define PRE_MATCH_CM        4.0f   // 【仮】
#define ALIGN_MIN_AP_CM     0.0f   // 【仮】
#define SETTLE_STOP_CMS     0.0f   // 【仮】
#define SETTLE_MAX_MS       400    // 【仮】
#endif  // CONFIG_H
