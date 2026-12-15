// ファームウェアをそのまま同じ翻訳単位に取り込み、仮想時計で回す。
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "sim_api.h"
#include "world.h"

#ifndef FIRMWARE_SRC
#error "FIRMWARE_SRC が定義されていない（build.py が -include で渡す）"
#endif
#include FIRMWARE_SRC

static World g_world_obj;

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: simrun <run_dir> <params.txt>\n");
    return 2;
  }
  std::string run_dir = argv[1];
  std::string params_path = argv[2];

  sim_params().load(params_path);
  // 後ろの距離センサを使わないシナリオでも、モデルが知っているキーとして登録する
  sim_params().get_d("sonar.dir_B");
  g_world = &g_world_obj;
  g_world_obj.init();

  double duration_s = sim_params().get_d("duration_s");
  double log_dt_ms = sim_params().get_d("log_dt_ms");

  sim_open_outputs(run_dir);

  FILE* traj = std::fopen((run_dir + "/traj.csv").c_str(), "w");
  if (!traj) {
    std::fprintf(stderr, "cannot open traj.csv\n");
    return 2;
  }
  std::fprintf(traj,
               "t_ms,x,y,h,ex,ey,eh,state,target,lead_side,vL,vR,servoF_deg,servoB_deg,"
               "pf1,pf2,pb1,pb2,alarm,judge_score\n");

  setup();

  // サーボの角度の記録: 距離センサの並び（sonar.sensors）が使っているサーボだけ記録する。
  // 02 の車体は D10 を FR の 1 本兼用ピンに使うので、前のサーボは無い（90° のまま）。
  const bool servo_f_used = g_world_obj.sonar_servo_used("F");
  const bool servo_b_used = g_world_obj.sonar_servo_used("B");

  uint8_t prev_state = 0xFF;
  double next_sample = 0.0;
  double max_loop_ms = 0.0;
  double pose_err_max = 0.0, head_err_max = 0.0, pose_err_final = 0.0;

  auto sample = [&](double t_ms) {
    double ex = (double)px, ey = (double)py, eh = (double)ph;
    double perr = std::hypot(ex - g_world_obj.x, ey - g_world_obj.y);
    double herr = std::fabs(eh - g_world_obj.h);
    while (herr > 180) herr = std::fabs(herr - 360);
    pose_err_max = std::max(pose_err_max, perr);
    head_err_max = std::max(head_err_max, herr);
    pose_err_final = perr;
    std::fprintf(traj,
                 "%.0f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%s,%d,%d,%.2f,%.2f,%.1f,%.1f,"
                 "%d,%d,%d,%d,%d,%d\n",
                 t_ms, g_world_obj.x, g_world_obj.y, g_world_obj.h, ex, ey, eh,
                 STATE_NAME[ms], target + 1, leadSide, g_world_obj.vL, g_world_obj.vR,
                 servo_f_used ? sim_servo_angle_at(10) : 90.0,
                 servo_b_used ? sim_servo_angle_at(9) : 90.0,
                 g_world_obj.photo_black(0) ? 1 : 0, g_world_obj.photo_black(1) ? 1 : 0,
                 g_world_obj.photo_black(2) ? 1 : 0, g_world_obj.photo_black(3) ? 1 : 0,
                 sim_pin_read_raw(18) == HIGH ? 1 : 0, g_world_obj.judge_score);
  };

  double limit_ms = duration_s * 1000.0;
  while (!g_world_obj.terminated && sim_now_ms() < limit_ms) {
    uint64_t t0 = g_us;
    loop();
    double dt_loop = ((double)(g_us - t0)) / 1000.0 + 0.4;  // loop_overhead_us の分
    if (dt_loop > max_loop_ms) max_loop_ms = dt_loop;
    sim_advance((uint64_t)sim_params().get_i("timing.loop_overhead_us"));

    if (ms != prev_state) {
      char b[512];
      std::snprintf(b, sizeof b,
                    "{\"t_ms\":%.1f,\"type\":\"state\",\"from\":\"%s\",\"to\":\"%s\","
                    "\"x\":%.2f,\"y\":%.2f,\"h\":%.2f,\"ex\":%.2f,\"ey\":%.2f,"
                    "\"eh\":%.2f,\"target\":%d,\"lead\":%d}",
                    sim_now_ms(), prev_state == 0xFF ? "-" : STATE_NAME[prev_state],
                    STATE_NAME[ms], g_world_obj.x, g_world_obj.y, g_world_obj.h,
                    (double)px, (double)py, (double)ph, target + 1, leadSide);
      sim_event(b);
      prev_state = ms;
    }
    g_world_obj.note_fw(ms, STATE_NAME[ms], target, leadSide);

    double now = sim_now_ms();
    while (now >= next_sample) {
      sample(next_sample);
      next_sample += log_dt_ms;
    }
  }

  sample(std::min(sim_now_ms(), limit_ms));
  g_world_obj.note_fw(ms, STATE_NAME[ms], target, leadSide);
  g_world_obj.finish(std::min(sim_now_ms(), limit_ms) / 1000.0);
  sim_params().check_all_used();   // 未知のキー・使われないキーが無いことを確かめる

  std::fclose(traj);
  sim_close_outputs();

  // ------------------------------------------------------------- summary.json
  FILE* sj = std::fopen((run_dir + "/summary.json").c_str(), "w");
  if (!sj) return 2;
  auto nm = [](double v, int p = 2) {
    char b[64];
    std::snprintf(b, sizeof b, "%.*f", p, v);
    return std::string(b);
  };

  bool time_up = !g_world_obj.terminated;
  std::fprintf(sj, "{\n");
  std::fprintf(sj, "  \"judge_score\": %d,\n", g_world_obj.judge_score);
  std::fprintf(sj, "  \"firmware_score\": %d,\n", (int)score);
  std::fprintf(sj, "  \"firmware_n_done\": %d,\n", (int)nDone);
  std::fprintf(sj, "  \"n_completions\": %d,\n", (int)g_world_obj.completions.size());
  std::fprintf(sj, "  \"distinct_cans\": %d,\n", g_world_obj.distinct_cans);
  std::fprintf(sj, "  \"termination\": \"%s\",\n",
               time_up ? "time_up" : g_world_obj.term_reason.c_str());
  std::fprintf(sj, "  \"termination_t_s\": %s,\n",
               nm(time_up ? limit_ms / 1000.0 : g_world_obj.term_t).c_str());
  std::fprintf(sj, "  \"collisions\": %d,\n", g_world_obj.collisions);
  std::fprintf(sj, "  \"no_counts\": %d,\n", g_world_obj.no_counts);
  std::fprintf(sj, "  \"stall_count\": %d,\n", (int)g_world_obj.stalls.size());
  std::fprintf(sj, "  \"min_clearance_boundary_cm\": %s,\n",
               nm(g_world_obj.min_bnd > 1e8 ? 0.0 : g_world_obj.min_bnd).c_str());
  std::fprintf(sj, "  \"min_clearance_can_cm\": %s,\n",
               nm(g_world_obj.min_can > 1e8 ? 0.0 : g_world_obj.min_can).c_str());
  std::fprintf(sj, "  \"pose_error_max_cm\": %s,\n", nm(pose_err_max).c_str());
  std::fprintf(sj, "  \"pose_error_final_cm\": %s,\n", nm(pose_err_final).c_str());
  std::fprintf(sj, "  \"heading_error_max_deg\": %s,\n", nm(head_err_max, 1).c_str());
  std::fprintf(sj, "  \"max_loop_ms\": %s,\n", nm(max_loop_ms, 2).c_str());
  std::fprintf(sj, "  \"servo_simultaneous_count\": %d,\n", sim_servo_sim_count());
  std::fprintf(sj, "  \"servo_simultaneous_s\": %s,\n", nm(sim_servo_sim_time_s(), 3).c_str());

  // 1 番の缶の成立間隔
  std::fprintf(sj, "  \"lap_times\": [");
  {
    bool first = true;
    double prev = 0;
    for (const auto& c : g_world_obj.completions) {
      if (c.can != 0) continue;
      if (!first) std::fprintf(sj, ", ");
      std::fprintf(sj, "%s", nm(c.t - prev).c_str());
      prev = c.t;
      first = false;
    }
  }
  std::fprintf(sj, "],\n");

  std::fprintf(sj, "  \"completions\": [");
  for (size_t i = 0; i < g_world_obj.completions.size(); i++) {
    const Completion& c = g_world_obj.completions[i];
    std::fprintf(sj,
                 "%s\n    {\"t\": %s, \"can\": %d, \"side\": \"%s\", \"score\": %d, "
                 "\"d_center_cm\": %s, \"d_edge_cm\": %s, \"x\": %s, \"y\": %s, \"h\": %s}",
                 i ? "," : "", nm(c.t).c_str(), c.can + 1,
                 c.side > 0 ? "front" : "rear", c.score, nm(c.d_center).c_str(),
                 nm(c.d_edge).c_str(), nm(c.x).c_str(), nm(c.y).c_str(),
                 nm(c.h, 1).c_str());
  }
  std::fprintf(sj, "\n  ],\n");

  std::fprintf(sj, "  \"stalls\": [");
  for (size_t i = 0; i < g_world_obj.stalls.size(); i++) {
    const Stall& s = g_world_obj.stalls[i];
    if (s.open) continue;
    std::fprintf(sj,
                 "%s\n    {\"t0_s\": %s, \"t1_s\": %s, \"duration_s\": %s}",
                 i ? "," : "", nm(s.t0).c_str(), nm(s.t1).c_str(),
                 nm(s.t1 - s.t0).c_str());
  }
  std::fprintf(sj, "\n  ]\n}\n");
  std::fclose(sj);
  return 0;
}
