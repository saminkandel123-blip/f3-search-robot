// 物理・センサ・審判（ファームウェアの score とは独立）
#pragma once

#include <map>
#include <string>
#include <utility>
#include <vector>

#include "sim_api.h"

struct CanState {
  double x = 0, y = 0;
  bool alive = true;
};

struct Completion {
  double t = 0;        // 成立時刻 [s]
  int can = 0;         // 0〜11
  int side = +1;       // +1: 前で取った, -1: 後ろで取った
  int score = 0;
  double d_center = 0; // 車体の中心と缶の中心の距離
  double d_edge = 0;   // 先頭の端と缶の中心の距離
  double x = 0, y = 0, h = 0;
};

struct Stall {
  double t0 = 0, t1 = 0;
  bool open = false;
  std::map<std::string, double> states;
};

// 距離センサ 1 個の取り付け（設定 sonar.sensors から読む）
struct SonarDef {
  std::string name;
  int trig = 0, echo = 0;        // 1 本兼用なら同じ番号
  double forward_cm = 0;         // 回転の中心から前へ（後ろは -）
  double right_cm = 0;           // 回転の中心から右へ
  double dir_deg = 0;            // 取り付けの向き（車体の前が 0、右回りが +）
  std::string servo = "none";    // none / F / B
  double hold_until_us = 0;      // 物なしで Echo が HIGH のままの終わり（no_echo_hold_ms）
};

// フォトセンサ 1 個の取り付け（設定 photo.sensors から読む。並びは PF1, PF2, PB1, PB2）
struct PhotoDef {
  std::string name;
  double forward_cm = 0;   // 回転の中心から前へ（後ろは -）
  double right_cm = 0;     // 回転の中心から右へ
};

// 当たり判定に足す箱（距離センサの基板など。車体に対して回して置ける）
struct ExtraBox {
  double forward_cm = 0, right_cm = 0;  // 箱の中心
  double len_cm = 0, wid_cm = 0;        // 前後の長さ、左右の幅
  double ang_deg = 0;                   // 箱の向き（右回りが +）
};

class World {
 public:
  void init();
  void step(double dt);
  void set_pose(double x_, double y_, double h_);

  bool photo_black(int idx) const;   // 0:PF1 1:PF2 2:PB1 3:PB2
  // 距離センサを 1 回鳴らしたときのエコーの幅 [us]。0 は反射なし（タイムアウト扱い）。
  unsigned long sonar_echo_us(int echo_pin, unsigned long timeout_us);
  // そのサーボ（"F" / "B"）を距離センサが使っているか。02 では F を使わない
  bool sonar_servo_used(const std::string& name) const;

  void note_fw(int idx, const char* name, int target, int lead);
  void finish(double t);

  double dist_to_shape(double wx, double wy) const;
  double clearance_boundary() const;

  // 状態（main が読む）
  double x = 90, y = 45, h = 90;
  double vL = 0, vR = 0;
  double time_s = 0;
  bool terminated = false;
  std::string term_reason;
  double term_t = 0;

  int collisions = 0;
  int no_counts = 0;
  int judge_score = 0;
  int distinct_cans = 0;
  double min_bnd = 1e9;
  double min_can = 1e9;

  std::vector<CanState> cans;
  std::vector<Completion> completions;
  std::vector<Stall> stalls;

  int fw_lead = +1;
  int fw_target = 0;
  int fw_state = 0;

 private:
  void motor_target(int pwm_pin, int in1, int in2, bool reversed, double ratio,
                    double& tgt, double& tau);
  double speed_of(int pwm) const;
  void judge_step(double dt);
  void close_stall(double t);
  void open_stall(double t);
  std::string state_json_states(const Stall& s) const;

  // 設定（車体の形は【実測 12-16】）
  double front_ = 15.0, rear_ = 14.5, body_wid_ = 9.2;
  double tire_len_ = 5.6, tire_wid_ = 2.25, tire_ctr_ = 9.45;
  double field_w_ = 180, field_h_ = 90;
  double can_r_ = 3.25, circle_r_ = 7.0;
  double beam_half_ = 20.0, max_range_ = 100, min_range_ = 2;
  double range_sd_ = 0, can_jitter_ = 0;
  double dir_f_ = 1, dir_b_ = 1;   // サーボ角の増える向き（缶の方向と同じなら +1）
  // 【2026.12.16】首が正面を向くサーボ角（ファームウェアの SERVO_CENTER_F / SERVO_CENTER_B）。
  //   既定は 90。実測は前 100・後ろ 82 なので、設定で入れる
  double servo_center_f_ = 90, servo_center_b_ = 90;
  double no_echo_hold_ms_ = 0;
  std::vector<SonarDef> sonars_;
  std::vector<ExtraBox> extra_boxes_;
  std::vector<PhotoDef> photos_;
  double speed_scale_ = 1, ratio_l_ = 1, ratio_r_ = 1;
  double tau_motor_ = 40, tau_coast_ = 400, tau_brake_ = 60;
  double track_cm_ = 12;
  bool rev_l_ = false, rev_r_ = false;
  std::vector<std::pair<double, double>> spoints_;
  std::string out_mode_ = "body";
  double out_margin_ = 0;
  double complete_hold_ms_ = 2000;
  int score_new_ = 10, score_repeat_ = 2;
  double stall_s_ = 30;
  double seed_ = 1;

  // 審判
  bool alarm_on_ = false, counted_ = false;
  double hold_ = 0;
  bool in_circle_ = false, stopped_now_ = false;
  bool ever_circle_ = false, ever_stopped_ = false;
  int last_can_ = -1;
  unsigned visited_ = 0;
  double last_completion_t_ = 0;
  std::string cur_state_ = "WAIT";
  double state_since_ = 0;
  double last_note_ = 0;
};
