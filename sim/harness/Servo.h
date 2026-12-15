// Servo ライブラリの差し替え。実装は sim_api.cpp。
#pragma once
#include "Arduino.h"

class Servo {
 public:
  void attach(int pin);
  void attach(int pin, int minUs, int maxUs);
  void write(int deg);
  int read() const;
  bool attached() const { return pin_ >= 0; }

 private:
  int pin_ = -1;
};
