#include "world.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>

namespace {
constexpr double PI_D = 3.14159265358979323846;
inline double rad(double d) { return d * PI_D / 180.0; }
inline double deg_(double r) { return r * 180.0 / PI_D; }
inline double wrap180d(double a) {
  while (a > 180) a -= 360;
  while (a <= -180) a += 360;
  return a;
}
inline double wrap360d(double a) {
  while (a >= 360) a -= 360;
  while (a < 0) a += 360;
  return a;
}
std::string num(double v, int prec = 2) {
  char b[64];
  std::snprintf(b, sizeof b, "%.*f", prec, v);
  return b;
}
}  // namespace

// 車体の形（車体座標: u 前+, r 右+）
struct RectD {
  double u0, u1, r0, r1;
};

static std::mt19937 s_rng(1);

void World::init() {
  Params& p = sim_params();
  seed_ = p.get_d("seed");
  s_rng.seed((unsigned)seed_);

  // 車体の形（回転の中心から前後の端までと、タイヤの中心どうし）。【実測 12-16】
  front_ = p.get_d("robot.front_cm");
  rear_ = p.get_d("robot.rear_cm");
  body_wid_ = p.get_d("robot.body_width_cm");
  tire_len_ = p.get_d("robot.tire_len_cm");
  tire_wid_ = p.get_d("robot.tire_width_cm");
  tire_ctr_ = p.get_d("robot.tire_center_cm");
  field_w_ = p.get_d("field.w");
  field_h_ = p.get_d("field.h");
  can_r_ = p.get_d("robot.can_r_cm");
  circle_r_ = p.get_d("robot.circle_r_cm");

  beam_half_ = p.get_d("sonar.beam_half_deg");
  max_range_ = p.get_d("sonar.max_range_cm");
  min_range_ = p.get_d("sonar.min_range_cm");
  range_sd_ = p.get_d("sonar.range_noise_sd_cm");
  dir_f_ = p.get_d("sonar.dir_F");
  dir_b_ = p.get_d("sonar.dir_B");
  // 【2026.12.16】首が正面を向くサーボ角（【実測】前 100・後ろ 82）。無い設定では 90
  if (p.has("sonar.servo_center_F")) servo_center_f_ = p.get_d("sonar.servo_center_F");
  if (p.has("sonar.servo_center_B")) servo_center_b_ = p.get_d("sonar.servo_center_B");
  no_echo_hold_ms_ = p.get_d("sonar.no_echo_hold_ms");

  // 距離センサの並び（設定 sonar.sensors。1 個ずつ位置と向きを持つ）
  sonars_.clear();
  for (int i = 0;; i++) {
    std::string base = "sonar.sensors." + std::to_string(i);
    if (!p.has(base + ".name")) break;
    SonarDef s;
    s.name = p.get_s(base + ".name");
    s.trig = (int)p.get_i(base + ".trig");
    s.echo = (int)p.get_i(base + ".echo");
    s.forward_cm = p.get_d(base + ".forward_cm");
    s.right_cm = p.get_d(base + ".right_cm");
    s.dir_deg = p.get_d(base + ".dir_deg");
    s.servo = p.get_s(base + ".servo");
    sonars_.push_back(s);
  }

  // 当たり判定に足す箱（距離センサの基板など）。無いときは 01 と同じ。
  extra_boxes_.clear();
  for (int i = 0;; i++) {
    std::string base = "robot.extra_boxes." + std::to_string(i);
    if (!p.has(base + ".forward_cm")) break;
    ExtraBox b;
    b.forward_cm = p.get_d(base + ".forward_cm");
    b.right_cm = p.get_d(base + ".right_cm");
    b.len_cm = p.get_d(base + ".len_cm");
    b.wid_cm = p.get_d(base + ".wid_cm");
    b.ang_deg = p.get_d(base + ".ang_deg");
    extra_boxes_.push_back(b);
  }

  // フォトセンサの並び（idx 0:PF1 1:PF2 2:PB1 3:PB2）。photo_black の引数はこの添字
  photos_.clear();
  for (int i = 0;; i++) {
    std::string base = "photo.sensors." + std::to_string(i);
    if (!p.has(base + ".name")) break;
    PhotoDef s;
    s.name = p.get_s(base + ".name");
    s.forward_cm = p.get_d(base + ".forward_cm");
    s.right_cm = p.get_d(base + ".right_cm");
    photos_.push_back(s);
  }

  speed_scale_ = p.get_d("physics.speed_scale");
  ratio_l_ = p.get_d("physics.speed_ratio_L");
  ratio_r_ = p.get_d("physics.speed_ratio_R");
  tau_motor_ = p.get_d("physics.motor_tau_ms");
  tau_coast_ = p.get_d("physics.coast_tau_ms");
  tau_brake_ = p.get_d("physics.brake_tau_ms");
  track_cm_ = p.get_d("physics.track_cm");
  rev_l_ = p.get_b("physics.wired_reversed_L");
  rev_r_ = p.get_b("physics.wired_reversed_R");
  spoints_ = p.get_points("physics.speed_points");
  can_jitter_ = p.get_d("physics.can_jitter_cm");

  out_mode_ = p.get_s("out_mode");
  out_margin_ = p.get_d("out_margin_cm");
  complete_hold_ms_ = p.get_d("complete_hold_ms");
  score_new_ = (int)p.get_i("score_new");
  score_repeat_ = (int)p.get_i("score_repeat");
  stall_s_ = p.get_d("stall_s");

  x = p.get_d("start.x");
  y = p.get_d("start.y");
  h = p.get_d("start.h");

  std::vector<double> cx = p.get_list("cans.x");
  std::vector<double> cy = p.get_list("cans.y");
  cans.clear();
  std::normal_distribution<double> jit(0.0, can_jitter_);
  for (size_t i = 0; i < cx.size() && i < cy.size(); i++) {
    CanState c;
    c.x = cx[i];
    c.y = cy[i];
    if (can_jitter_ > 0) {
      c.x += jit(s_rng);
      c.y += jit(s_rng);
    }
    cans.push_back(c);
  }

  last_completion_t_ = 0;
  state_since_ = 0;
  cur_state_ = "WAIT";
}

// --------------------------------------------------------------- 座標変換
static inline void to_body_xy(double X, double Y, double h, double wx, double wy,
                              double& u, double& r) {
  double s = std::sin(rad(h)), c = std::cos(rad(h));
  double dx = wx - X, dy = wy - Y;
  u = dx * s - dy * c;
  r = dx * c + dy * s;
}
static inline void to_world_xy(double X, double Y, double h, double u, double r,
                               double& wx, double& wy) {
  double s = std::sin(rad(h)), c = std::cos(rad(h));
  wx = X + u * s + r * c;
  wy = Y - u * c + r * s;
}

static double dist_point_rect(double X, double Y, double h, double wx, double wy,
                              const RectD& rc) {
  double u, r;
  to_body_xy(X, Y, h, wx, wy, u, r);
  double du = std::max(std::max(rc.u0 - u, u - rc.u1), 0.0);
  double dr = std::max(std::max(rc.r0 - r, r - rc.r1), 0.0);
  return std::hypot(du, dr);
}

// 車体に対して ang_deg 回した箱（ExtraBox）との距離
static double dist_point_box(double X, double Y, double h, double wx, double wy,
                             const ExtraBox& b) {
  double u, r;
  to_body_xy(X, Y, h, wx, wy, u, r);
  double du = u - b.forward_cm, dr = r - b.right_cm;
  double a = rad(b.ang_deg);
  // 箱の前後軸（長さ）と左右軸（幅）に分ける
  double lx = du * std::cos(a) + dr * std::sin(a);
  double ly = -du * std::sin(a) + dr * std::cos(a);
  double dl = std::max(std::fabs(lx) - b.len_cm / 2.0, 0.0);
  double dw = std::max(std::fabs(ly) - b.wid_cm / 2.0, 0.0);
  return std::hypot(dl, dw);
}

// 車体の当たり判定（板と左右のタイヤ）。u は前 +、r は右 +
//   板は回転の中心から前 front、後ろ rear まで。タイヤは中心どうし tire_ctr で、
//   幅 tire_wid のぶんだけ内側が板の下に入る（【実測 12-16】）
static void body_rects(double front, double rear, double wid, double tlen, double twid,
                       double tctr, RectD rs[3]) {
  rs[0] = RectD{-rear, front, -wid / 2, wid / 2};
  rs[1] = RectD{-tlen / 2, tlen / 2, tctr / 2 - twid / 2, tctr / 2 + twid / 2};
  rs[2] = RectD{-tlen / 2, tlen / 2, -(tctr / 2 + twid / 2), -(tctr / 2 - twid / 2)};
}

void World::set_pose(double x_, double y_, double h_) {
  x = x_;
  y = y_;
  h = wrap360d(h_);
}

double World::dist_to_shape(double wx, double wy) const {
  RectD rs[3];
  body_rects(front_, rear_, body_wid_, tire_len_, tire_wid_, tire_ctr_, rs);
  double d = dist_point_rect(x, y, h, wx, wy, rs[0]);
  d = std::min(d, dist_point_rect(x, y, h, wx, wy, rs[1]));
  d = std::min(d, dist_point_rect(x, y, h, wx, wy, rs[2]));
  for (const auto& b : extra_boxes_) d = std::min(d, dist_point_box(x, y, h, wx, wy, b));
  return d;
}

double World::clearance_boundary() const {
  RectD rects[3];
  body_rects(front_, rear_, body_wid_, tire_len_, tire_wid_, tire_ctr_, rects);
  const RectD* rs[3] = {&rects[0], &rects[1], &rects[2]};
  double m = 1e9;
  for (int i = 0; i < 3; i++) {
    if (out_mode_ == "wheels" && i == 0) continue;
    const RectD& rc = *rs[i];
    double us[2] = {rc.u0, rc.u1};
    double rr[2] = {rc.r0, rc.r1};
    for (int a = 0; a < 2; a++) {
      for (int b = 0; b < 2; b++) {
        double wx, wy;
        to_world_xy(x, y, h, us[a], rr[b], wx, wy);
        m = std::min(m, std::min(std::min(wx, field_w_ - wx),
                                 std::min(wy, field_h_ - wy)));
      }
    }
  }
  // 距離センサの箱の角も場外の判定に入れる
  for (const auto& b : extra_boxes_) {
    double ca = std::cos(rad(b.ang_deg)), sa = std::sin(rad(b.ang_deg));
    for (int su = -1; su <= 1; su += 2) {
      for (int sv = -1; sv <= 1; sv += 2) {
        double lx = su * b.len_cm / 2.0, ly = sv * b.wid_cm / 2.0;
        double u = b.forward_cm + lx * ca - ly * sa;
        double r = b.right_cm + lx * sa + ly * ca;
        double wx, wy;
        to_world_xy(x, y, h, u, r, wx, wy);
        m = std::min(m, std::min(std::min(wx, field_w_ - wx),
                                 std::min(wy, field_h_ - wy)));
      }
    }
  }
  return m;
}

// --------------------------------------------------------------- センサ
bool World::photo_black(int idx) const {
  if (idx < 0 || (size_t)idx >= photos_.size()) return false;
  const PhotoDef& s = photos_[(size_t)idx];
  double wx, wy;
  to_world_xy(x, y, h, s.forward_cm, s.right_cm, wx, wy);
  if (wx < 0 || wx > field_w_ || wy < 0 || wy > field_h_) return true;  // 境界の外は黒
  for (const auto& c : cans) {
    double dx = wx - c.x, dy = wy - c.y;
    if (dx * dx + dy * dy < circle_r_ * circle_r_) return true;  // 円は残る
  }
  return false;
}

bool World::sonar_servo_used(const std::string& name) const {
  for (const auto& s : sonars_) {
    if (s.servo == name) return true;
  }
  return false;
}

unsigned long World::sonar_echo_us(int echo_pin, unsigned long timeout_us) {
  // 設定の並びから、この Echo ピンのセンサを選ぶ（1 本兼用なら Trig と同じ番号）
  int idx = -1;
  for (size_t i = 0; i < sonars_.size(); i++) {
    if (sonars_[i].echo == echo_pin) {
      idx = (int)i;
      break;
    }
  }
  if (idx < 0) return 0;  // 設定に無いピン
  SonarDef& s = sonars_[idx];

  double now_us = sim_now_ms() * 1000.0;
  // 物が無いとき Echo が HIGH のままの時間（no_echo_hold_ms）。その間はトリガを無視する
  if (s.hold_until_us > now_us) return 0;

  double ux = std::sin(rad(h)), uy = -std::cos(rad(h));
  double rx = std::cos(rad(h)), ry = std::sin(rad(h));
  double sx = x + s.forward_cm * ux + s.right_cm * rx;
  double sy = y + s.forward_cm * uy + s.right_cm * ry;

  // 見える向き = 車体の向き + 取り付けの向き + サーボ角（首が正面を向く角からの差　【2026.12.16】）
  double servo_deg = 90.0, dirsign = 1.0, center_deg = 90.0;
  if (s.servo == "F") {
    servo_deg = sim_servo_angle_at(10);
    dirsign = dir_f_;
    center_deg = servo_center_f_;
  } else if (s.servo == "B") {
    servo_deg = sim_servo_angle_at(9);
    dirsign = dir_b_;
    center_deg = servo_center_b_;
  }
  double dir = wrap360d(h + s.dir_deg + (servo_deg - center_deg) * dirsign);

  double best = -1;
  std::normal_distribution<double> noise(0.0, range_sd_);
  for (const auto& c : cans) {
    if (!c.alive) continue;
    double dx = c.x - sx, dy = c.y - sy;
    double r = std::hypot(dx, dy);
    if (r <= can_r_ + 1e-6) continue;
    double bearing = wrap360d(deg_(std::atan2(dx, -dy)));
    double alpha = wrap180d(bearing - dir);
    double half = deg_(std::asin(std::min(1.0, can_r_ / r)));
    if (std::fabs(alpha) - half > beam_half_) continue;
    double d = r - can_r_;
    if (range_sd_ > 0) d += noise(s_rng);
    if (d < min_range_ || d > max_range_) continue;
    if (best < 0 || d < best) best = d;
  }

  if (best < 0) {
    // 反射なし: データシートどおり Echo が no_echo_hold_ms（38ms）HIGH のままになる
    s.hold_until_us = now_us + no_echo_hold_ms_ * 1000.0;
    return 0;
  }
  unsigned long width = (unsigned long)(best * 58.5 + 0.5);
  double extra = sim_params().get_i("sonar.echo_delay_us");
  if ((double)width + extra > (double)timeout_us) {
    s.hold_until_us = now_us + no_echo_hold_ms_ * 1000.0;
    return 0;
  }
  return width;
}

// --------------------------------------------------------------- モータ
double World::speed_of(int pwm) const {
  if (pwm <= 0 || spoints_.empty()) return 0.0;
  if (pwm <= spoints_.front().first) return 0.0;
  for (size_t i = 1; i < spoints_.size(); i++) {
    if (pwm <= spoints_[i].first) {
      double r = (pwm - spoints_[i - 1].first) /
                 (spoints_[i].first - spoints_[i - 1].first);
      return spoints_[i - 1].second + r * (spoints_[i].second - spoints_[i - 1].second);
    }
  }
  return spoints_.back().second * pwm / spoints_.back().first;
}

void World::motor_target(int pwm_pin, int in1, int in2, bool reversed, double ratio,
                         double& tgt, double& tau) {
  int a = sim_pin_read_raw(in1);
  int b = sim_pin_read_raw(in2);
  if (a == HIGH && b == HIGH) {  // ブレーキ
    tgt = 0;
    tau = tau_brake_;
    return;
  }
  int dir = 0;
  if (a == HIGH && b == LOW) dir = +1;
  else if (a == LOW && b == HIGH) dir = -1;
  int pwm = sim_analog_value(pwm_pin);
  if (dir == 0 || pwm <= 0) {  // 空転（両方 Low）または PWM 0 はブレーキ
    tgt = 0;
    tau = (dir == 0) ? tau_coast_ : tau_brake_;
    return;
  }
  if (reversed) dir = -dir;
  tgt = dir * speed_of(pwm) * ratio * speed_scale_;
  tau = tau_motor_;
}

// --------------------------------------------------------------- 審判
void World::open_stall(double t) {
  Stall s;
  s.t0 = last_completion_t_;
  s.open = true;
  stalls.push_back(s);
  last_note_ = t;
}

std::string World::state_json_states(const Stall& s) const {
  std::string out = "{";
  bool first = true;
  for (const auto& kv : s.states) {
    if (kv.second < 0.01) continue;
    if (!first) out += ",";
    out += "\"" + kv.first + "\":" + num(kv.second, 2);
    first = false;
  }
  out += "}";
  return out;
}

void World::close_stall(double t) {
  if (stalls.empty() || !stalls.back().open) return;
  if (t > last_note_) {
    stalls.back().states[cur_state_] += t - last_note_;
    last_note_ = t;
  }
  Stall& s = stalls.back();
  s.open = false;
  s.t1 = t;
  std::string j = "{\"t_ms\":" + num(t * 1000, 0) + ",\"type\":\"stall\",\"t0_ms\":" +
                  num(s.t0 * 1000, 0) + ",\"t1_ms\":" + num(s.t1 * 1000, 0) +
                  ",\"duration_s\":" + num(s.t1 - s.t0, 2) +
                  ",\"states\":" + state_json_states(s) + "}";
  sim_event(j);
}

void World::judge_step(double dt) {
  bool alarm = sim_pin_read_raw(18) == HIGH;
  double omega_deg = (vL - vR) / track_cm_ * RAD_TO_DEG;
  bool stopped = std::fabs((vL + vR) / 2.0) < 0.5 && std::fabs(omega_deg) < 2.0;

  int best = -1;
  double bestd = 1e9;
  for (size_t i = 0; i < cans.size(); i++) {
    if (!cans[i].alive) continue;
    double d = dist_to_shape(cans[i].x, cans[i].y);
    if (d <= circle_r_ && d < bestd) {
      bestd = d;
      best = (int)i;
    }
  }
  bool in_circle = best >= 0;

  if (alarm && !alarm_on_) {
    alarm_on_ = true;
    counted_ = false;
    hold_ = 0;
    ever_circle_ = false;
    ever_stopped_ = false;
  }

  if (alarm_on_ && alarm) {
    if (in_circle) ever_circle_ = true;
    if (in_circle && stopped) {
      hold_ += dt;
      ever_stopped_ = true;
    } else {
      hold_ = 0;
    }
    if (!counted_ && hold_ * 1000.0 >= complete_hold_ms_ && best >= 0) {
      counted_ = true;
      const CanState& c = cans[best];
      int sc;
      bool same = (best == last_can_);
      if (same) {
        sc = 0;
      } else if (!(visited_ & (1u << best))) {
        sc = score_new_;
        visited_ |= (1u << best);
        distinct_cans++;
      } else {
        sc = score_repeat_;
      }
      judge_score += sc;

      // 先頭の端（前で取ったら前の端、後ろで取ったら後ろの端。前後で長さが違う）
      const double lead = (fw_lead > 0) ? front_ : rear_;
      double fs = std::sin(rad(h)), fc = std::cos(rad(h));
      double ex = x + fw_lead * lead * fs;
      double ey = y - fw_lead * lead * fc;
      Completion cp;
      cp.t = time_s;
      cp.can = best;
      cp.side = fw_lead;
      cp.score = sc;
      cp.d_center = std::hypot(c.x - x, c.y - y);
      cp.d_edge = std::hypot(c.x - ex, c.y - ey);
      cp.x = x;
      cp.y = y;
      cp.h = h;
      completions.push_back(cp);
      last_can_ = best;

      std::string j = "{\"t_ms\":" + num(time_s * 1000, 0) +
                      ",\"type\":\"judge_complete\",\"can\":" + std::to_string(best + 1) +
                      ",\"side\":\"" + (fw_lead > 0 ? "front" : "rear") + "\"" +
                      ",\"score\":" + std::to_string(sc) +
                      ",\"x\":" + num(x) + ",\"y\":" + num(y) + ",\"h\":" + num(h, 1) +
                      ",\"d_center\":" + num(cp.d_center) +
                      ",\"d_edge\":" + num(cp.d_edge) + "}";
      sim_event(j);
      if (same) {
        sim_event("{\"t_ms\":" + num(time_s * 1000, 0) +
                  ",\"type\":\"same_as_last\",\"can\":" + std::to_string(best + 1) + "}");
      }
      last_completion_t_ = time_s;
      close_stall(time_s);
    }
  }

  if (!alarm && alarm_on_) {
    alarm_on_ = false;
    if (!counted_) {
      no_counts++;
      const char* why = !ever_circle_ ? "not_on_circle"
                                       : (!ever_stopped_ ? "not_stopped" : "too_short");
      sim_event("{\"t_ms\":" + num(time_s * 1000, 0) +
                ",\"type\":\"no_count\",\"reason\":\"" + why + "\"" +
                ",\"x\":" + num(x) + ",\"y\":" + num(y) + ",\"h\":" + num(h, 1) + "}");
    }
  }

  if ((stalls.empty() || !stalls.back().open) && time_s - last_completion_t_ >= stall_s_) {
    open_stall(time_s);
  }
}

// --------------------------------------------------------------- 1 ステップ
void World::step(double dt) {
  time_s += dt;
  sim_servo_step(dt);

  double tgt_l = 0, tau_l = tau_motor_, tgt_r = 0, tau_r = tau_motor_;
  // 【2026.12.16】実機で D5/A0/A1 が右、D6/A2/A3 が左のタイヤを回した（check5a・5b）。ファームウェアも
  //   この並び（M1_PWM=5 が右、M2_PWM=6 が左）なので、シミュレーターのモータとの対応も合わせる。
  //   逆にしておくと、直進は合うが旋回だけが左右逆になる
  motor_target(5, 14, 15, rev_r_, ratio_r_, tgt_r, tau_r);   // 右モータ（M1_PWM=5、IN1=A0、IN2=A1）
  motor_target(6, 16, 17, rev_l_, ratio_l_, tgt_l, tau_l);   // 左モータ（M2_PWM=6、IN1=A2、IN2=A3）

  double dl = std::exp(-dt / (tau_l / 1000.0));
  double dr = std::exp(-dt / (tau_r / 1000.0));
  vL = tgt_l + (vL - tgt_l) * dl;
  vR = tgt_r + (vR - tgt_r) * dr;

  double v = (vL + vR) / 2.0;
  double omega = (vL - vR) / track_cm_;  // rad/s 時計回り正
  double hm = rad(h) + omega * dt / 2.0;
  x += v * dt * std::sin(hm);
  y -= v * dt * std::cos(hm);
  h = wrap360d(h + deg_(omega * dt));

  // 最小のすき間を記録
  min_bnd = std::min(min_bnd, clearance_boundary());
  for (const auto& c : cans) {
    double d = dist_to_shape(c.x, c.y) - can_r_;
    if (d < min_can) min_can = d;
  }

  // 缶との当たり判定
  for (size_t i = 0; i < cans.size(); i++) {
    if (!cans[i].alive) continue;
    double d = dist_to_shape(cans[i].x, cans[i].y);
    if (d <= can_r_) {
      cans[i].alive = false;
      collisions++;
      sim_event("{\"t_ms\":" + num(time_s * 1000, 0) + ",\"type\":\"collision\",\"can\":" +
                std::to_string((int)i + 1) + ",\"x\":" + num(x) + ",\"y\":" + num(y) +
                ",\"h\":" + num(h, 1) + "}");
    }
  }

  // 場外
  double bnd = clearance_boundary();
  bool out = false;
  if (out_mode_ == "center") {
    double m = std::min(std::min(x, field_w_ - x), std::min(y, field_h_ - y));
    out = m < -out_margin_;
  } else {
    out = bnd < -out_margin_;
  }
  if (out && !terminated) {
    terminated = true;
    term_reason = "out_of_bounds";
    term_t = time_s;
    sim_event("{\"t_ms\":" + num(time_s * 1000, 0) +
              ",\"type\":\"out_of_bounds\",\"x\":" + num(x) + ",\"y\":" + num(y) +
              ",\"h\":" + num(h, 1) + "}");
    close_stall(time_s);
    return;
  }

  judge_step(dt);
}

void World::finish(double t) {
  close_stall(t);
  note_fw(fw_state, cur_state_.c_str(), fw_target, fw_lead);
}

void World::note_fw(int idx, const char* name, int target, int lead) {
  double now = time_s;
  if (!stalls.empty() && stalls.back().open) {
    if (now > last_note_) stalls.back().states[cur_state_] += now - last_note_;
    last_note_ = now;
  }
  if (name && cur_state_ != name) {
    cur_state_ = name;
    state_since_ = now;
  }
  fw_state = idx;
  fw_target = target;
  fw_lead = lead;
  if (!stalls.empty() && stalls.back().open && !stalls.back().states.count(cur_state_)) {
    stalls.back().states[cur_state_] = 0;
  }
}
