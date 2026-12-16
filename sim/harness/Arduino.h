// Arduino UNO の API を PC 上で差し替えるための宣言。
// 実装は sim_api.cpp（仮想時計・ピン状態・Serial・Servo）。
#pragma once

#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include <type_traits>

typedef uint8_t byte;
typedef bool boolean;

#define HIGH 0x1
#define LOW 0x0

#define INPUT 0x0
#define OUTPUT 0x1
#define INPUT_PULLUP 0x2

#define PI 3.1415926535897932384626433832795
#define HALF_PI 1.5707963267948966192313216916398
#define TWO_PI 6.283185307179586476925286766559
#define DEG_TO_RAD 0.017453292519943295769236907684886
#define RAD_TO_DEG 57.295779513082320876798154814105

class __FlashStringHelper;
#define F(string_literal) (reinterpret_cast<const __FlashStringHelper*>(string_literal))
#define PROGMEM

// min/max は int と const int、int と long が混ざっても通るようにテンプレートにする
template <typename T, typename U>
inline typename std::common_type<T, U>::type min(T a, U b) {
  typedef typename std::common_type<T, U>::type R;
  return (R)a < (R)b ? (R)a : (R)b;
}
template <typename T, typename U>
inline typename std::common_type<T, U>::type max(T a, U b) {
  typedef typename std::common_type<T, U>::type R;
  return (R)a > (R)b ? (R)a : (R)b;
}
template <typename T, typename L, typename H>
inline T constrain(T x, L lo, H hi) {
  return x < (T)lo ? (T)lo : (x > (T)hi ? (T)hi : x);
}

void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
int digitalRead(uint8_t pin);
void analogWrite(uint8_t pin, int val);
int analogRead(uint8_t pin);
unsigned long pulseIn(uint8_t pin, uint8_t state, unsigned long timeout);
unsigned long pulseIn(uint8_t pin, uint8_t state);
void delay(unsigned long ms);
void delayMicroseconds(unsigned int us);
unsigned long millis();
unsigned long micros();

class SerialClass {
 public:
  void begin(long baud);
  int available();   // 受信は無い（robot_main Rev.0.8 の START_BY_SERIAL 用。シミュレーターでは false にする）
  int read();
  void print(const char* s);
  void print(const __FlashStringHelper* s);
  void print(char c);
  void print(unsigned char c);
  void print(int v);
  void print(unsigned int v);
  void print(long v);
  void print(unsigned long v);
  void print(float v);
  void print(float v, int digits);
  void print(double v);
  void print(double v, int digits);
  void println();
  void println(const char* s);
  void println(const __FlashStringHelper* s);
  void println(char c);
  void println(unsigned char c);
  void println(int v);
  void println(unsigned int v);
  void println(long v);
  void println(unsigned long v);
  void println(float v);
  void println(float v, int digits);
  void println(double v);
  void println(double v, int digits);
};

extern SerialClass Serial;
