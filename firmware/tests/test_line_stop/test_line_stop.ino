// 【測定用】まっすぐ走って、前のフォトセンサが黒を読んだら止まる
// 本番のスケッチではない。完成した車体で、黒を読んでから止まるまでの位置を測る。
// ピンと黒の判定は robot_main.ino と同じ（黒で HIGH、3ms ごとに読み、2回続けて黒なら止まる）。
//
// 使い方（シリアルモニタ 115200bps、送信は「改行あり」）:
//   数字（100〜230）を入れて Enter → 走る PWM を変える（はじめは 130）
//   g を入れて Enter → 2秒後に走り出す。黒を読んだらブレーキ。5秒たっても読まなければ止まる
//   USB をつないだまま走るので、ケーブルを手で持ってついていく。
//   INVERT_L / INVERT_R は robot_main.ino と同じ値にする。

const uint8_t M1_PWM = 5, M1_IN1 = 14, M1_IN2 = 15;  // 右【2026.12.16 左右入れ替え】
const uint8_t M2_PWM = 6, M2_IN1 = 16, M2_IN2 = 17;  // 左【2026.12.16 左右入れ替え】
const uint8_t PF1 = 8, PF2 = 7;  // 前の左・右【2026.12.16 2,4→8,7】実機で前の距離センサ側は D8・D7 だった
const bool INVERT_L = true;   // 【2026.12.16 実測 false→true】IN1=High（前進の指令）で左右とも後ろに回った（test_pulse 8a）
const bool INVERT_R = true;   // 【2026.12.16 実測 false→true】同上

int runPwm = 130;

void writeOne(uint8_t pwmPin, uint8_t in1, uint8_t in2, bool invert, int val) {
  if (val == 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, HIGH); analogWrite(pwmPin, 0);
    return;
  }
  digitalWrite(in1, invert ? LOW : HIGH);
  digitalWrite(in2, invert ? HIGH : LOW);
  analogWrite(pwmPin, val);
}

void setBoth(int v) {
  writeOne(M2_PWM, M2_IN1, M2_IN2, INVERT_L, v);
  writeOne(M1_PWM, M1_IN1, M1_IN2, INVERT_R, v);
}

void run() {
  delay(2000);
  unsigned long t0 = millis(), lastRamp = t0, lastRead = t0;
  int cur = 0;
  uint8_t black = 0;
  while (millis() - t0 < 5000UL) {
    unsigned long now = millis();
    if (now - lastRamp >= 10 && cur < runPwm) {   // 10ms あたり PWM 20 まで
      lastRamp = now;
      cur = min(cur + 20, runPwm);
      setBoth(cur);
    }
    if (now - lastRead >= 3) {
      lastRead = now;
      bool b = digitalRead(PF1) == HIGH || digitalRead(PF2) == HIGH;
      black = b ? black + 1 : 0;
      if (black >= 2) {
        setBoth(0);
        Serial.print(F("黒で停止 "));
        Serial.print(now - t0);
        Serial.print(F("ms PF1="));
        Serial.print(digitalRead(PF1));
        Serial.print(F(" PF2="));
        Serial.println(digitalRead(PF2));
        return;
      }
    }
  }
  setBoth(0);
  Serial.println(F("5秒たっても黒を読まなかった"));
}

void setup() {
  Serial.begin(115200);
  pinMode(M1_PWM, OUTPUT); pinMode(M1_IN1, OUTPUT); pinMode(M1_IN2, OUTPUT);
  pinMode(M2_PWM, OUTPUT); pinMode(M2_IN1, OUTPUT); pinMode(M2_IN2, OUTPUT);
  setBoth(0);
  pinMode(PF1, INPUT); pinMode(PF2, INPUT);
  Serial.println(F("PWM を入れて Enter / g で走る"));
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line == "g") { run(); return; }
  if (line.length() == 0) return;
  runPwm = constrain(line.toInt(), 100, 230);
  Serial.print(F("PWM = ")); Serial.println(runPwm);
}
