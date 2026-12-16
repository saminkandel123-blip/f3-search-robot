#include "sim_api.h"
#include "Servo.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>

#include "world.h"

World* g_world = nullptr;
uint64_t g_us = 0;

static uint64_t s_carry_us = 0;
static uint8_t s_pin[32];
static int s_analog[32];

// --------------------------------------------------------------------- パラメータ
static Params s_params;
Params& sim_params() { return s_params; }

void Params::load(const std::string& path) {
  std::ifstream in(path);
  if (!in) {
    std::fprintf(stderr, "params: cannot open %s\n", path.c_str());
    std::exit(2);
  }
  std::string line;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty() || line[0] == '#') continue;
    size_t eq = line.find('=');
    if (eq == std::string::npos) {
      std::fprintf(stderr, "params: bad line: %s\n", line.c_str());
      std::exit(2);
    }
    kv_[line.substr(0, eq)] = line.substr(eq + 1);
  }
}

const std::string& Params::require(const std::string& key) {
  auto it = kv_.find(key);
  if (it == kv_.end()) {
    std::fprintf(stderr, "params: missing key '%s'\n", key.c_str());
    std::exit(2);
  }
  used_.insert(key);
  return it->second;
}

double Params::get_d(const std::string& key) { return std::atof(require(key).c_str()); }
long Params::get_i(const std::string& key) { return std::atol(require(key).c_str()); }
bool Params::get_b(const std::string& key) {
  const std::string& v = require(key);
  return v == "true" || v == "1" || v == "yes";
}
std::string Params::get_s(const std::string& key) { return require(key); }
bool Params::has(const std::string& key) const { return kv_.count(key) > 0; }

std::vector<double> Params::get_list(const std::string& key) {
  std::vector<double> out;
  std::stringstream ss(require(key));
  std::string item;
  while (std::getline(ss, item, ',')) {
    if (!item.empty()) out.push_back(std::atof(item.c_str()));
  }
  return out;
}

std::vector<std::pair<double, double>> Params::get_points(const std::string& key) {
  std::vector<std::pair<double, double>> out;
  std::stringstream ss(require(key));
  std::string item;
  while (std::getline(ss, item, ',')) {
    size_t c = item.find(':');
    if (c == std::string::npos) continue;
    out.emplace_back(std::atof(item.substr(0, c).c_str()),
                     std::atof(item.substr(c + 1).c_str()));
  }
  return out;
}

void Params::check_all_used() const {
  // 足りないキーは require() の時点でエラーになる。
  // ここでは、params に書いてあるのに C++ が一度も読まなかったキーをエラーにする
  // （yaml の綴り違いに気づくため）。シナリオで通らないコードがあるキーは、
  // main の先頭で明示的に読んで「知っているキー」として登録する。
  bool bad = false;
  for (const auto& kv : kv_) {
    if (!used_.count(kv.first)) {
      std::fprintf(stderr, "params: unknown key '%s'\n", kv.first.c_str());
      bad = true;
    }
  }
  if (bad) std::exit(2);
}

// --------------------------------------------------------------------- 時計
void sim_advance(uint64_t us) {
  uint64_t rem = us;
  while (rem > 0) {
    uint64_t need = 1000 - s_carry_us;
    uint64_t take = std::min(rem, need);
    s_carry_us += take;
    g_us += take;
    rem -= take;
    if (s_carry_us == 1000) {
      s_carry_us = 0;
      if (g_world) g_world->step(0.001);
    }
  }
}

// --------------------------------------------------------------------- 出力
static FILE* s_serial_fp = nullptr;
static FILE* s_events_fp = nullptr;
static std::string s_out_dir;

void sim_open_outputs(const std::string& dir) {
  s_out_dir = dir;
  std::string sp = dir + "/serial.log";
  std::string ep = dir + "/events.jsonl";
  s_serial_fp = std::fopen(sp.c_str(), "w");
  s_events_fp = std::fopen(ep.c_str(), "w");
  if (!s_serial_fp || !s_events_fp) {
    std::fprintf(stderr, "outputs: cannot open %s\n", dir.c_str());
    std::exit(2);
  }
}

void sim_close_outputs() {
  if (s_serial_fp) { std::fclose(s_serial_fp); s_serial_fp = nullptr; }
  if (s_events_fp) { std::fclose(s_events_fp); s_events_fp = nullptr; }
}

void sim_event(const std::string& json) {
  if (!s_events_fp) return;
  std::fprintf(s_events_fp, "%s\n", json.c_str());
}

static std::string pose_fields() {
  char b[160];
  if (!g_world) return "";
  std::snprintf(b, sizeof b, "\"x\":%.2f,\"y\":%.2f,\"h\":%.2f", g_world->x, g_world->y, g_world->h);
  return b;
}

static void serial_marker(const std::string& line) {
  std::string pose = pose_fields();
  if (line.rfind("# BOUNDARY", 0) == 0) {
    char b[512];
    std::snprintf(b, sizeof b, "{\"t_ms\":%.1f,\"type\":\"boundary\"%s%s}",
                  sim_now_ms(), pose.empty() ? "" : ",", pose.c_str());
    sim_event(b);
  } else if (line.rfind("# watchdog ", 0) == 0) {
    char b[512];
    std::snprintf(b, sizeof b, "{\"t_ms\":%.1f,\"type\":\"watchdog\",\"loop_ms\":%s%s%s}",
                  sim_now_ms(), line.c_str() + 11, pose.empty() ? "" : ",", pose.c_str());
    sim_event(b);
  } else if (line.rfind("# skip can ", 0) == 0) {
    char b[512];
    std::snprintf(b, sizeof b, "{\"t_ms\":%.1f,\"type\":\"skip\",\"can\":%s%s%s}",
                  sim_now_ms(), line.c_str() + 11, pose.empty() ? "" : ",", pose.c_str());
    sim_event(b);
  }
}

// シリアル送信モデル: バッファ 64 バイト、115200bps（1 文字 86.8us）
static double s_tx_backlog_us = 0.0;

void sim_serial_line(const std::string& line) {
  if (s_serial_fp) std::fprintf(s_serial_fp, "%ld\t%s\n", (long)(g_us / 1000), line.c_str());
  serial_marker(line);
  if (sim_params().get_b("timing.serial_model")) {
    double baud = (double)sim_params().get_i("timing.serial_baud");
    double per = 10.0 / baud * 1e6;  // 8N1 で 10 ビット/文字
    long cap = sim_params().get_i("timing.serial_buf");
    s_tx_backlog_us += (double)(line.size() + 1) * per;
    double cap_us = (double)cap * per;
    if (s_tx_backlog_us > cap_us) {
      uint64_t wait = (uint64_t)(s_tx_backlog_us - cap_us);
      s_tx_backlog_us = cap_us;
      sim_advance(wait);
    }
  }
}

// --------------------------------------------------------------------- Serial
SerialClass Serial;
static std::string s_line;

static void append_float(std::string& out, double v, int digits) {
  char b[64];
  std::snprintf(b, sizeof b, "%.*f", digits, v);
  out += b;
}

static void end_line() {
  std::string line = s_line;
  s_line.clear();
  sim_serial_line(line);
}

void SerialClass::begin(long) {}
int SerialClass::available() { return 0; }
int SerialClass::read() { return -1; }
void SerialClass::print(const char* s) { if (s) s_line += s; }
void SerialClass::print(const __FlashStringHelper* s) { if (s) s_line += reinterpret_cast<const char*>(s); }
void SerialClass::print(char c) { s_line += c; }
void SerialClass::print(unsigned char c) { s_line += std::to_string((int)c); }
void SerialClass::print(int v) { s_line += std::to_string(v); }
void SerialClass::print(unsigned int v) { s_line += std::to_string(v); }
void SerialClass::print(long v) { s_line += std::to_string(v); }
void SerialClass::print(unsigned long v) { s_line += std::to_string(v); }
void SerialClass::print(float v) { s_line += std::to_string(v); }
void SerialClass::print(float v, int digits) { append_float(s_line, v, digits); }
void SerialClass::print(double v) { s_line += std::to_string(v); }
void SerialClass::print(double v, int digits) { append_float(s_line, v, digits); }

void SerialClass::println() { end_line(); }
void SerialClass::println(const char* s) { if (s) s_line += s; end_line(); }
void SerialClass::println(const __FlashStringHelper* s) { if (s) s_line += reinterpret_cast<const char*>(s); end_line(); }
void SerialClass::println(char c) { s_line += c; end_line(); }
void SerialClass::println(unsigned char c) { s_line += std::to_string((int)c); end_line(); }
void SerialClass::println(int v) { s_line += std::to_string(v); end_line(); }
void SerialClass::println(unsigned int v) { s_line += std::to_string(v); end_line(); }
void SerialClass::println(long v) { s_line += std::to_string(v); end_line(); }
void SerialClass::println(unsigned long v) { s_line += std::to_string(v); end_line(); }
void SerialClass::println(float v) { s_line += std::to_string(v); end_line(); }
void SerialClass::println(float v, int digits) { append_float(s_line, v, digits); end_line(); }
void SerialClass::println(double v) { s_line += std::to_string(v); end_line(); }
void SerialClass::println(double v, int digits) { append_float(s_line, v, digits); end_line(); }

// --------------------------------------------------------------------- サーボ
struct ServoState {
  bool attached = false;
  int pin = -1;
  int cmd = 90;
  double actual = 90.0;
};
static ServoState s_servos[2];   // 0: 前(D10), 1: 後ろ(D9)
static int s_sim_count = 0;
static double s_sim_total_s = 0.0;
static bool s_sim_active = false;
static double s_sim_start_s = 0.0;

static int servo_index(int pin) {
  if (pin == 10) return 0;
  if (pin == 9) return 1;
  return -1;
}

void sim_servo_attach(int pin) {
  int i = servo_index(pin);
  if (i < 0) return;
  s_servos[i].attached = true;
  s_servos[i].pin = pin;
  s_servos[i].cmd = 90;
  s_servos[i].actual = 90.0;
}

void sim_servo_write(int pin, int deg) {
  int i = servo_index(pin);
  if (i < 0 || !s_servos[i].attached) return;
  s_servos[i].cmd = deg;
}

double sim_servo_angle_at(int pin) {
  int i = servo_index(pin);
  return (i < 0) ? 90.0 : s_servos[i].actual;
}

static bool servo_moving(int i) {
  return s_servos[i].attached && std::fabs(s_servos[i].cmd - s_servos[i].actual) > 0.02;
}

void sim_servo_step(double dt_s) {
  double vmax = sim_params().get_d("servo.deg_per_s") * dt_s;
  for (int i = 0; i < 2; i++) {
    if (!s_servos[i].attached) continue;
    double e = s_servos[i].cmd - s_servos[i].actual;
    if (std::fabs(e) <= vmax) s_servos[i].actual = s_servos[i].cmd;
    else s_servos[i].actual += (e > 0 ? vmax : -vmax);
  }
  bool act = servo_moving(0) && servo_moving(1);
  double now = (double)g_us / 1e6;
  if (act && !s_sim_active) {
    s_sim_active = true;
    s_sim_start_s = now;
    s_sim_count++;
  } else if (!act && s_sim_active) {
    s_sim_active = false;
    double dur = now - s_sim_start_s;
    s_sim_total_s += dur;
    char b[192];
    std::snprintf(b, sizeof b,
                  "{\"t_ms\":%.1f,\"type\":\"servo_simultaneous\",\"duration_s\":%.3f}",
                  sim_now_ms(), dur);
    sim_event(b);
  }
}

int sim_servo_sim_count() { return s_sim_count; }
double sim_servo_sim_time_s() {
  double t = s_sim_total_s;
  if (s_sim_active) t += (double)g_us / 1e6 - s_sim_start_s;
  return t;
}

// --------------------------------------------------------------------- ピン
uint8_t sim_pin_read_raw(int pin) { return (pin >= 0 && pin < 32) ? s_pin[pin] : 0; }
void sim_pin_write_raw(int pin, uint8_t v) { if (pin >= 0 && pin < 32) s_pin[pin] = v ? 1 : 0; }
int sim_analog_value(int pin) { return (pin >= 0 && pin < 32) ? s_analog[pin] : 0; }

static int photo_index(int pin) {
  switch (pin) {
    // 【2026-12-16】実機で前が D7・D8、後ろが D2・D4 だった（check3a・3b）ので入れ替えた
    case 7: return 0;   // PF1
    case 8: return 1;   // PF2
    case 2: return 2;   // PB1
    case 4: return 3;   // PB2
    default: return -1;
  }
}

void pinMode(uint8_t, uint8_t) {}

void digitalWrite(uint8_t pin, uint8_t val) {
  sim_advance((uint64_t)sim_params().get_i("timing.api_io_us"));
  sim_pin_write_raw(pin, val);
}

int digitalRead(uint8_t pin) {
  sim_advance((uint64_t)sim_params().get_i("timing.api_io_us"));
  int idx = photo_index(pin);
  if (idx >= 0 && g_world) return g_world->photo_black(idx) ? HIGH : LOW;
  if (g_world) {   // 【2026-12-16】距離センサの Echo ピン
    int lv = g_world->sonar_echo_level(pin);
    if (lv >= 0) return lv ? HIGH : LOW;
  }
  return s_pin[pin] ? HIGH : LOW;
}

void analogWrite(uint8_t pin, int val) {
  sim_advance((uint64_t)sim_params().get_i("timing.analog_write_us"));
  if (pin < 32) s_analog[pin] = val < 0 ? 0 : (val > 255 ? 255 : val);
}

int analogRead(uint8_t) { return 0; }

unsigned long pulseIn(uint8_t pin, uint8_t, unsigned long timeout) {
  // Echo のピンから距離センサを選ぶ（1 本兼用なら Trig と同じピン）。
  // pinMode で出力→入力に切り替えたあとの pulseIn が、そのセンサの計測になる。
  unsigned long width = g_world ? g_world->sonar_echo_us(pin, timeout) : 0;
  if (width == 0) {
    sim_advance(timeout);
    return 0;
  }
  unsigned long extra = (unsigned long)sim_params().get_i("sonar.echo_delay_us");
  if ((uint64_t)extra + (uint64_t)width > (uint64_t)timeout) {
    sim_advance(timeout);
    return 0;
  }
  sim_advance((uint64_t)extra + (uint64_t)width);
  return width;
}

unsigned long pulseIn(uint8_t pin, uint8_t state) {
  return pulseIn(pin, state, 1000000UL);
}

void delay(unsigned long ms) { sim_advance((uint64_t)ms * 1000ULL); }
void delayMicroseconds(unsigned int us) { sim_advance((uint64_t)us); }
unsigned long millis() {
  sim_advance((uint64_t)sim_params().get_i("timing.millis_us"));
  return (unsigned long)(g_us / 1000ULL);
}
unsigned long micros() {
  sim_advance((uint64_t)sim_params().get_i("timing.millis_us"));
  return (unsigned long)g_us;
}

// --------------------------------------------------------------------- Servo
void Servo::attach(int pin) { pin_ = pin; sim_servo_attach(pin); }
void Servo::attach(int pin, int, int) { pin_ = pin; sim_servo_attach(pin); }
void Servo::write(int deg) { if (pin_ >= 0) sim_servo_write(pin_, deg); }
int Servo::read() const {
  if (pin_ < 0) return 90;
  return (int)(sim_servo_angle_at(pin_) + 0.5);
}
