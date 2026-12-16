// 【測定用】モータを回しているときに、前の距離センサの読みが乱れるかを確かめる
// 本番のスケッチではない。完成した車体で、タイヤを浮かせて使う。
// ピンは robot_main.ino と同じ（ROBOT.md 第4節）。
//
// 使い方（シリアルモニタ 115200bps、送信は「改行あり」）:
//   数字（0〜230）を入れて Enter → 左右のモータをその PWM で前に回す（0 はブレーキ）
//   m を入れて Enter → 前の距離センサで10回測り、カンマ区切りで出す
//   INVERT_L / INVERT_R は robot_main.ino と同じ値にする。

const uint8_t M1_PWM = 5, M1_IN1 = 14, M1_IN2 = 15;  // 右【2026.12.16 左右入れ替え】
const uint8_t M2_PWM = 6, M2_IN1 = 16, M2_IN2 = 17;  // 左【2026.12.16 左右入れ替え】
const uint8_t TRIG = 12, ECHO = 13;
const bool INVERT_L = true;   // 【2026.12.16 実測 false→true】IN1=High（前進の指令）で左右とも後ろに回った（test_pulse 8a）
const bool INVERT_R = true;   // 【2026.12.16 実測 false→true】同上

int cur = 0;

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

// 本番と同じく 10ms あたり PWM 20 までで変える
void rampTo(int target) {
  if (target == 0) { cur = 0; setBoth(0); return; }
  while (cur != target) {
    cur += constrain(target - cur, -20, 20);
    setBoth(cur);
    delay(10);
  }
}

float ping() {
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long t = pulseIn(ECHO, HIGH, 30000UL);
  return t / 58.5;
}

void setup() {
  Serial.begin(115200);
  pinMode(M1_PWM, OUTPUT); pinMode(M1_IN1, OUTPUT); pinMode(M1_IN2, OUTPUT);
  pinMode(M2_PWM, OUTPUT); pinMode(M2_IN1, OUTPUT); pinMode(M2_IN2, OUTPUT);
  setBoth(0);
  pinMode(TRIG, OUTPUT); digitalWrite(TRIG, LOW);
  pinMode(ECHO, INPUT);
  Serial.println(F("PWM を入れて Enter / m で10回測る"));
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  if (line == "m") {
    Serial.print(F("PWM ")); Serial.print(cur); Serial.print(F(": "));
    for (int i = 0; i < 10; i++) {
      Serial.print(ping(), 1);
      Serial.print(i < 9 ? ',' : '\n');
      delay(60);
    }
    return;
  }
  int v = constrain(line.toInt(), 0, 230);
  rampTo(v);
  Serial.print(F("PWM = ")); Serial.println(cur);
}
