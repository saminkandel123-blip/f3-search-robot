// config.h — 作戦設定（作戦05 3個まわし）
//   このファイルは手で書く（sim/plan_to_fw.py が作るのは plan.h とエンジンの写しだけ）。
//   エンジン（strategy_05_three_cycle.ino）が先頭で #include "config.h" する。
//   名前と意味はエンジン（firmware/strategy_07_alternate/strategy_07_alternate.ino）の同じ名前の
//   宣言を見ること。値の理由（sim の走行の数字）と【仮】定数の一覧は
//   作戦/05_05_3個まわし/README.md「ファームウェア」節にある。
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
#define POSE_FIX_ON                  true   // 走ったあと計画の姿勢から離れていたら寄り直す（作戦16）
#define POSE_RETRY_ON                true 
#define FACE_BACK_ON                 false
#define BACKOFF_ON                   false
#define CLEAR_TIRES                 false  // 場外・缶までの余裕にタイヤの外側の角も入れる
#define CAN_CLEAR_ON                 false
#define STEER_ON                     true   // 直進中に向きを戻す（40cm で横に 2cm それるのを防ぐ）
#define ALIGN_KEEP_ON                true   // 向き合わせ・寄り直しがテープに近づくときは計画の向きを使う
#define APPROACH_COAST_ON            false
#define NUDGE_ALWAYS                true   // 回りにくいときは、良くならなくても 6cm 動く
#define NUDGE_PATH_CHECK            false   // 動いた先から目標までの道も確かめる
#define NUDGE_ON_FACE                true   // 向きを合わせる前にも 6cm 動く
#define NUDGE_BY_CENTER             false  // 回る前に動く向きを「フィールドの中心へ」で決める
#define APPROACH_JUMP_STOP          true   // 止まったあとの寄り直しで、読みが急に遠くなったら寄らない
#define PATH_STEP_ASIDE_ON           false
#define SKIP_IF_TURN_BLOCKED         false
#define SCAN_BY_MAP_ON               true 
#define SCAN_NEED_RANK0              false

//------------------------------------------------------------------
//  作戦ごとに変える数値
//------------------------------------------------------------------
#define TURN_PRESTOP_RATIO  0.5f   // 【仮】惰性で回る角度の何割を見込むか
#define TURN_TOL_DEG        2.0f   // 【仮】旋回をやめる角度の誤差
#define TURN_MARGIN_CM      2.5f   // 【仮】旋回してよいテープとの余裕（計画は 2.0cm）
#define PATH_MARGIN_CM      0.5f   // 【仮】走る道がテープにこれ以上近ければ、その手順は飛ばす
// 繰り返し区間（PLAN_LOOP_FROM 以降）だけ別の余裕にする。作戦06 は 1 周目 2.0cm・
//   斜めの往復 1.3cm の計画なので、往復だけ計画のすき間に合わせる。ほかの作戦は同じ値（動きは変わらない）
#define TURN_MARGIN_LOOP_CM 2.5f   // 【仮】繰り返し区間の旋回の余裕
#define PATH_MARGIN_LOOP_CM 0.5f   // 【仮】繰り返し区間の走る道の余裕
#define NUDGE_GAIN_CM       0.5f   // 【仮】動いて回る余裕がこれだけ良くならなければ動かない
#define NUDGE_MAX           2      // 【仮】1 手順で、回る前に動く回数
#define TURN_CAN_MIN_CM     1.0f   // 【仮】向きを変えるあいだ、缶とのすき間をこれ以上にする
// 直進中の向き保ち。1° のずれに PWM をこれだけ変える（実機では 1〜2 にして、まっすぐ走るかを見る）
#define STEER_GAIN          4.0f   // 【仮】
#define STEER_PWM_MAX       30     // 【仮】左右でつける PWM の差の上限
// 走ったあと 1cm より離れていたら、向きを合わせる前に寄り直す（計画はテープから 2.0cm）
#define POSE_FIX_TOL_CM     1.0f   // 【仮】
#define POSE_TOL_CM         1.2f   // 【仮】（向いたあとのやり直しは使わない）
#define POSE_TOL_DEG        1.5f   // 【仮】
#define POSE_FIX_MAX        2      // 【仮】1 姿勢でやり直す回数
#define POSE_CREEP_CM       3.5f   // 【仮】
// 寄り直しは 3 回まで。2 回（3cm×2）だと、向き直しの前に 6cm 動いた手順で計画の止まる位置に
//   届かず、缶の円から外れて点にならなかった（sim の走行: 1 番の後ろ取り）
#define STOP_FIX_MAX_TRIES  3      // 【仮】寄り直す回数
#define STOP_FIX_MAX_DIFF_CM 0.0f  // 【仮】読みが計画とこれ以上違うときは寄らない（0 で見ない）
#define BACKOFF_CM          4.0f   // 【仮】（BACKOFF_ON のときだけ）
#define BACKOFF_NEAR_CM     2.5f   // 【仮】
#define FACE_BACK_MIN_DEG   90.0f  // 【仮】（FACE_BACK_ON のときだけ）
#define FACE_BACK_CM        10.0f  // 【仮】
#define PRE_MATCH_CM        4.0f   // 【仮】
#define ALIGN_MIN_AP_CM     0.0f   // 【仮】寄る距離がこれ未満なら向き合わせをしない（0 で見ない）
#define SETTLE_STOP_CMS     0.0f   // 【仮】止まったあと車輪が止まるまで待つ速さ（0 で待たない）
#define SETTLE_MAX_MS       400    // 【仮】
#endif  // CONFIG_H
