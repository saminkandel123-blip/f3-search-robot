// config.h — 作戦設定（作戦03 ポケット往復（停止中に測る））
//   このファイルは手で書く（sim/plan_to_fw.py が作るのは plan.h とエンジンの写しだけ）。
//   エンジン（strategy_03_pocket_premeasure.ino）が先頭で #include "config.h" する。
//   名前と意味はエンジン（firmware/strategy_07_alternate/strategy_07_alternate.ino）の同じ名前の
//   宣言を見ること。値の理由（sim の走行の数字）と【仮】定数の一覧は
//   作戦/03_03_ポケット往復_停止中に測る/README.md「ファームウェア」節にある。
//
//   エンジンを直したら、5 作戦すべてで plan_to_fw.py を流し直す（README のコマンド）。
#ifndef CONFIG_H
#define CONFIG_H

//------------------------------------------------------------------
//  機能のフラグ（この作戦で使うもの）
//------------------------------------------------------------------
// 作戦12s（停止中に測る）用。止まっている 2.2 秒の間に、次の手順の缶を先に測っておく。
//   【要確認】停止中にサーボを回してよいか（TA に確かめる）。だめなら false にする。
#define CFG_PREMEASURE_DURING_STOP   true
#define POS_FIX_ON                   false  // 完了時の位置の直しは使わない（理由は README）
#define POSE_CREEP_ON                true   // 近い目標へは向きを変えずに前後で寄る
#define POSE_FIX_ON                  false  // 走ったあとの寄り直しは使わない
#define POSE_RETRY_ON                true   // 向いたあとに姿勢がずれていたらやり直す
#define FACE_BACK_ON                 false
#define BACKOFF_ON                   false
#define CLEAR_TIRES                 false  // 場外・缶までの余裕にタイヤの外側の角も入れる
#define CAN_CLEAR_ON                 false  // 缶との距離は見ない（この計画は缶から 1cm 以上離してある）
#define STEER_ON                     false  // 直進の向き保ちは使わない（止まるまで待つ方で直した）
#define ALIGN_KEEP_ON                false
#define APPROACH_COAST_ON            false
#define NUDGE_ALWAYS                true   // 回りにくいときは、良くならなくても 6cm 動く
#define NUDGE_PATH_CHECK            false   // 動いた先から目標までの道も確かめる
#define NUDGE_ON_FACE                false  // 向きを合わせる前にも 6cm 動く
#define NUDGE_BY_CENTER             false  // 回る前に動く向きを「フィールドの中心へ」で決める
#define APPROACH_JUMP_STOP          true   // 止まったあとの寄り直しで、読みが急に遠くなったら寄らない
#define PATH_STEP_ASIDE_ON           false
#define SKIP_IF_TURN_BLOCKED         false
#define SCAN_BY_MAP_ON               true   // 首振りの中心を地図の缶の予想方向にする（缶が軸から ±24〜26°）
#define SCAN_NEED_RANK0              true   // 狙う缶の読みだけを使う（隣の缶と取り違えない）

//------------------------------------------------------------------
//  作戦ごとに変える数値
//------------------------------------------------------------------
// 旋回: 止める手前の見込みを模型の値そのものにし、許容を詰めた（sim で 3〜4° の行きすぎが消えた）
#define TURN_PRESTOP_RATIO  1.0f   // 【仮】惰性で回る角度の何割を見込むか
#define TURN_TOL_DEG        0.8f   // 【仮】旋回をやめる角度の誤差
#define TURN_MARGIN_CM      2.5f   // 【仮】旋回してよいテープとの余裕
#define PATH_MARGIN_CM      0.5f   // 【仮】走る道がテープにこれ以上近ければ、その手順は飛ばす
// 繰り返し区間（PLAN_LOOP_FROM 以降）だけ別の余裕にする。作戦06 は 1 周目 2.0cm・
//   斜めの往復 1.3cm の計画なので、往復だけ計画のすき間に合わせる。ほかの作戦は同じ値（動きは変わらない）
#define TURN_MARGIN_LOOP_CM 2.5f   // 【仮】繰り返し区間の旋回の余裕
#define PATH_MARGIN_LOOP_CM 0.5f   // 【仮】繰り返し区間の走る道の余裕
#define NUDGE_GAIN_CM       0.5f   // 【仮】動いて回る余裕がこれだけ良くならなければ動かない
#define NUDGE_MAX           2      // 【仮】1 手順で、回る前に動く回数
#define TURN_CAN_MIN_CM     1.0f   // 【仮】向きを変えるあいだ、缶とのすき間をこれ以上にする
#define STEER_GAIN          0.3f   // 【仮】直進中に向きを戻す強さ（STEER_ON のときだけ）
#define STEER_PWM_MAX       6      // 【仮】
// 姿勢の寄り直し（向いたあと。1.2cm・1.5° より大きく外れていたら、もう一度やり直す）
#define POSE_FIX_TOL_CM     1.0f   // 【仮】
#define POSE_TOL_CM         1.2f   // 【仮】向いたあとの位置の許容
#define POSE_TOL_DEG        1.5f   // 【仮】向いたあとの向きの許容
#define POSE_FIX_MAX        2      // 【仮】1 姿勢でやり直す回数
#define POSE_CREEP_CM       3.5f   // 【仮】目標までこれ未満なら、向きを変えずに前後で寄る
// 止まったあとの寄り直し: 読みが計画から 5cm 以上違うときは寄らない（別の物を測っている）
#define STOP_FIX_MAX_TRIES  2      // 【仮】寄り直す回数
#define STOP_FIX_MAX_DIFF_CM 5.0f  // 【仮】読みが計画とこれ以上違うときは寄らない（0 で見ない）
#define BACKOFF_CM          4.0f   // 【仮】缶から離れる距離（BACKOFF_ON のときだけ）
#define BACKOFF_NEAR_CM     2.5f   // 【仮】
#define FACE_BACK_MIN_DEG   90.0f  // 【仮】（FACE_BACK_ON のときだけ）
#define FACE_BACK_CM        10.0f  // 【仮】
#define PRE_MATCH_CM        4.0f   // 【仮】停止中に測った距離と地図の予想の許容
// 缶の横 4.6cm に寄って止まる計画なので、寄る距離が 2cm 未満の手順では向きを変えない
#define ALIGN_MIN_AP_CM     2.0f   // 【仮】寄る距離がこれ未満なら向き合わせをしない（0 で見ない）
// 止まったあと車輪の速さが 1cm/s 以下になるまで待つ（旋回の直後の直進で 2° よれるのを防ぐ）
#define SETTLE_STOP_CMS     1.0f   // 【仮】0 で待たない
#define SETTLE_MAX_MS       400    // 【仮】
#endif  // CONFIG_H
