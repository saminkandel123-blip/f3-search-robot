// 仮想時計・ピン状態・パラメータ・出力ファイルの窓口。
#pragma once

#include <stdint.h>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "Arduino.h"

struct World;

extern World* g_world;      // 物理・審判。main が設定する（selftest でも使う）
extern uint64_t g_us;       // シミュレーション時刻 [us]

// 時刻を us だけ進める。物理は 1ms 刻みで、端数は持ち越す。
void sim_advance(uint64_t us);
inline double sim_now_ms() { return (double)g_us / 1000.0; }

// ---------------------------------------------------------------- パラメータ
class Params {
 public:
  void load(const std::string& path);
  double get_d(const std::string& key);
  long get_i(const std::string& key);
  bool get_b(const std::string& key);
  std::string get_s(const std::string& key);
  bool has(const std::string& key) const;   // キーがあるか（読んだ印は付けない）
  std::vector<double> get_list(const std::string& key);
  std::vector<std::pair<double, double>> get_points(const std::string& key);
  void check_all_used() const;

 private:
  const std::string& require(const std::string& key);
  std::map<std::string, std::string> kv_;
  mutable std::set<std::string> used_;
};

Params& sim_params();

// ------------------------------------------------------------------- 出力
void sim_open_outputs(const std::string& dir);
void sim_close_outputs();
void sim_serial_line(const std::string& line);
void sim_event(const std::string& json);

// ------------------------------------------------------------------- サーボ
void sim_servo_attach(int pin);
void sim_servo_write(int pin, int deg);
double sim_servo_angle_at(int pin);   // 実際の角度（指令ではない）
void sim_servo_step(double dt_s);
int sim_servo_sim_count();
double sim_servo_sim_time_s();

// ------------------------------------------------------------------- ピン
uint8_t sim_pin_read_raw(int pin);          // 時間を進めない
void sim_pin_write_raw(int pin, uint8_t v); // 時間を進めない
int sim_analog_value(int pin);              // analogWrite の値（時間を進めない）
