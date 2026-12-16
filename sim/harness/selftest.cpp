// 物理・センサ・審判の単体テスト用の小さな exe（ファームウェアは含めない）。
// 使い方: selftest <name> <params.txt>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "sim_api.h"
#include "world.h"

static World g_world_obj;

static void drive(int pwm_pin, int in1, int in2, int pwm, int dir) {
  sim_pin_write_raw(in1, dir > 0 ? HIGH : LOW);
  sim_pin_write_raw(in2, dir > 0 ? LOW : HIGH);
  analogWrite((uint8_t)pwm_pin, pwm);
}

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: selftest <name> <params.txt>\n");
    return 2;
  }
  std::string test = argv[1];
  sim_params().load(argv[2]);
  g_world = &g_world_obj;
  g_world_obj.init();

  if (test == "straight") {
    double x0 = g_world_obj.x, y0 = g_world_obj.y;
    drive(5, 14, 15, 200, +1);
    drive(6, 16, 17, 200, +1);
    sim_advance(3000000ULL);
    double dist = std::hypot(g_world_obj.x - x0, g_world_obj.y - y0);
    std::printf("{\"dist_cm\":%.3f,\"v_cm_s\":%.3f}\n", dist,
                (g_world_obj.vL + g_world_obj.vR) / 2.0);
    return 0;
  }

  if (test == "turn") {
    // トレッドは設定（physics.track_cm）から読む。9.45cm なので 2 秒回すと 1 回転を超えて
    // 角度が ±180° で折り返すため、0.5 秒で見る
    const double track = sim_params().get_d("physics.track_cm");
    double h0 = g_world_obj.h;
    // 【2026.12.16】実機で D5/A0/A1 が右、D6/A2/A3 が左のタイヤを回した（check5a・5b）。
    //   world.cpp のモータの対応もこれに合わせたので（M1_PWM=5 が右）、時計回り（dh>0）にするには
    //   「右（D5）を逆転・左（D6）を正転」にする。図のとおりに左右を逆にすると反時計回りになり、dh<0 になる
    drive(5, 14, 15, 150, -1);   // 右 逆転
    drive(6, 16, 17, 150, +1);   // 左 正転
    sim_advance(500000ULL);
    double dh = g_world_obj.h - h0;
    while (dh <= -180) dh += 360;
    while (dh > 180) dh -= 360;
    double omega = dh / 0.5;     // deg/s（0.5 秒で回った角の平均）
    double v = (g_world_obj.vL - g_world_obj.vR) / 2.0;
    double omega_now = (g_world_obj.vL - g_world_obj.vR) / track * 57.29577951308232;
    std::printf("{\"dh_deg\":%.3f,\"omega_deg_s\":%.3f,\"omega_now_deg_s\":%.3f,"
                "\"omega_pred_deg_s\":%.3f}\n",
                dh, omega, omega_now, 2.0 * std::fabs(v) / track * 57.29577951308232);
    return 0;
  }

  if (test == "sonar") {
    // 缶 1 を正面 60cm に置く（センサ位置から 60cm）。センサの前後の位置は設定から読む
    const double sfw = sim_params().get_d("sonar.sensors.0.forward_cm");
    g_world_obj.set_pose(142, 45, 90);
    g_world_obj.cans.clear();
    CanState c;
    c.x = 142 + sfw + 60;
    c.y = 45;
    g_world_obj.cans.push_back(c);
    sim_servo_attach(10);

    auto measure = [&](double theta) {
      sim_servo_write(10, (int)(90 + theta));
      sim_advance(300000ULL);  // サーボが届くまで
      return (double)pulseIn(13, HIGH, 6500) / 58.5;
    };
    double d0 = measure(0);
    double d20 = measure(20);
    double d26 = measure(26);
    std::printf("{\"d_0\":%.3f,\"d_20\":%.3f,\"d_26\":%.3f,\"surface\":%.3f}\n", d0, d20,
                d26, 60.0 - 3.25);
    return 0;
  }

  if (test == "photo") {
    g_world_obj.set_pose(157, 45, 90);   // 前のフォト 2 個が円の内側
    int in_pf1 = g_world_obj.photo_black(0) ? 1 : 0;
    int in_pf2 = g_world_obj.photo_black(1) ? 1 : 0;
    int in_pb1 = g_world_obj.photo_black(2) ? 1 : 0;
    g_world_obj.set_pose(80, 5, 0);      // 前のフォトが境界の外
    int out_pf1 = g_world_obj.photo_black(0) ? 1 : 0;
    std::printf("{\"pf1_in_circle\":%d,\"pf2_in_circle\":%d,\"pb1_center\":%d,"
                "\"pf1_outside\":%d}\n",
                in_pf1, in_pf2, in_pb1, out_pf1);
    return 0;
  }

  if (test == "judge_short") {
    g_world_obj.set_pose(152, 45, 90);   // 先頭の端（前 15.0cm）が円に入り、缶には当たらない
    sim_pin_write_raw(18, HIGH);
    sim_advance(1000000ULL);
    int n = (int)g_world_obj.completions.size();
    sim_pin_write_raw(18, LOW);
    sim_advance(100000ULL);
    std::printf("{\"n\":%d,\"score\":%d,\"no_counts\":%d}\n", n,
                g_world_obj.judge_score, g_world_obj.no_counts);
    return 0;
  }

  if (test == "judge") {
    g_world_obj.set_pose(152, 45, 90);   // 車体の先頭（前 15.0cm）が円に重なり、缶には当たらない
    sim_pin_write_raw(18, HIGH);
    sim_advance(1900000ULL);
    int n19 = (int)g_world_obj.completions.size();
    sim_advance(200000ULL);
    int n21 = (int)g_world_obj.completions.size();
    sim_pin_write_raw(18, LOW);
    sim_advance(100000ULL);
    std::printf("{\"n_1_9s\":%d,\"n_2_1s\":%d,\"score\":%d,\"no_counts\":%d}\n", n19, n21,
                g_world_obj.judge_score, g_world_obj.no_counts);
    return 0;
  }

  if (test == "two_front") {
    // 02 の車体（設定 config/two_front.yaml）の見え方。
    // FL: (前 9, 右 -4) を内側（右）へ 5°、FR: (前 9, 右 +4) を内側（左）へ 5°。
    g_world_obj.set_pose(90, 45, 90);   // 90° = 前が +x
    g_world_obj.cans.clear();
    CanState c;
    c.x = 90 + 9 + 8;   // センサの並ぶ線（前 9cm）から 8cm 先、左右の中心
    c.y = 45;
    g_world_obj.cans.push_back(c);

    unsigned long wFL = pulseIn(13, HIGH, 6500);   // FL: Trig D12 / Echo D13

    // FR: D10 の 1 本で Trig と Echo を兼ねる（ファームウェアと同じ手順）
    pinMode(10, OUTPUT);
    digitalWrite(10, LOW);
    delayMicroseconds(2);
    digitalWrite(10, HIGH);
    delayMicroseconds(10);
    digitalWrite(10, LOW);
    pinMode(10, INPUT);
    unsigned long wFR = pulseIn(10, HIGH, 6500);

    // 40cm 先・右へ 18cm の缶。FL は内側へ 5° 向いているので見える
    // （0° なら |28.8°| - 4.1° = 24.7° > 20° で見えない角度）
    g_world_obj.cans.clear();
    CanState c2;
    c2.x = 90 + 49;
    c2.y = 45 + 18;
    g_world_obj.cans.push_back(c2);
    unsigned long wFL_far = pulseIn(13, HIGH, 6500);
    unsigned long wFR_far = pulseIn(10, HIGH, 6500);

    std::printf("{\"w_FL\":%lu,\"w_FR\":%lu,\"w_FL_far\":%lu,\"w_FR_far\":%lu,"
                "\"d_FL\":%.3f,\"d_FR\":%.3f,\"d_FL_far\":%.3f,\"d_FR_far\":%.3f}\n",
                wFL, wFR, wFL_far, wFR_far, wFL / 58.5, wFR / 58.5, wFL_far / 58.5,
                wFR_far / 58.5);
    return 0;
  }

  if (test == "box") {
    // 車体の当たり判定に足した距離センサの箱（設定 robot.extra_boxes）。
    // 姿勢 90°（前 = +x、右 = +y）で、車体座標 (前, 右) の点までの距離を測る。
    g_world_obj.set_pose(90, 45, 90);
    g_world_obj.cans.clear();
    auto dist = [&](double u, double r) {
      return g_world_obj.dist_to_shape(90 + u, 45 + r);
    };
    // 箱の内側（車体の板からは外、箱からは内）: 0 になるはず
    double d_in_left = dist(10.5, -6.1);
    double d_in_right = dist(10.5, 6.1);
    // 箱の外側 1cm（左）: 約 1cm（箱が無ければ車体の板から 2.65cm）
    double d_out_left = dist(10.5, -7.25);
    std::printf("{\"d_in_left\":%.3f,\"d_in_right\":%.3f,\"d_out_left\":%.3f}\n",
                d_in_left, d_in_right, d_out_left);
    return 0;
  }

  std::fprintf(stderr, "unknown test: %s\n", test.c_str());
  return 2;
}
