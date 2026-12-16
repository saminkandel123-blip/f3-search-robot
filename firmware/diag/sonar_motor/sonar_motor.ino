// 診断（2026-12-16）: モータが回っている間に前の距離センサが固まるか。★タイヤを浮かせて（箱の上に載せて）使う
// サーボは使わない（信号を出さない）。前の首は正面のまま手で合わせておく。
// 段階を 3秒ずつ: OFF → 左右前進 PWM130 → OFF → 左右前進 PWM200 → OFF → 左だけ 130 → OFF → 右だけ 130
// 各段階で 60ms ごとに前と後ろを交互に測り、応答した回数を出す。115200bps。
const uint8_t Trig_F = 12, Echo_F = 13, Trig_B = 19, Echo_B = 11;
#define M1_PWM 5    // 右【2026.12.16 実測】
#define M1_IN1 14
#define M1_IN2 15
#define M2_PWM 6    // 左
#define M2_IN1 16
#define M2_IN2 17
// INVERT_L・INVERT_R とも true（前進は IN1=Low, IN2=High）【2026.12.16 実測】
void motor(uint8_t pwm, uint8_t in1, uint8_t in2, int v) {
  if (v == 0) { digitalWrite(in1, HIGH); digitalWrite(in2, HIGH); analogWrite(pwm, 0); return; }
  digitalWrite(in1, LOW); digitalWrite(in2, HIGH); analogWrite(pwm, v);
}
void motors(int l, int r) { motor(M2_PWM, M2_IN1, M2_IN2, l); motor(M1_PWM, M1_IN1, M1_IN2, r); }
int ping(uint8_t trig, uint8_t echo) {   // 1: 応答あり、0: 応答なし、-1: 前の測定中
  if (digitalRead(echo) == HIGH) return -1;
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10); digitalWrite(trig, LOW);
  unsigned long t0 = micros();
  while (digitalRead(echo) == LOW) { if (micros() - t0 > 30000UL) return 0; }
  return 1;
}
void phase(const char* name, int l, int r) {
  motors(l, r);
  delay(300);
  int okF = 0, nF = 0, okB = 0, nB = 0;
  unsigned long m = millis();
  while (millis() - m < 3000) {
    int f = ping(Trig_F, Echo_F); if (f >= 0) { nF++; okF += f; } delay(60);
    int b = ping(Trig_B, Echo_B); if (b >= 0) { nB++; okB += b; } delay(60);
  }
  motors(0, 0);
  Serial.print(name); Serial.print("  F "); Serial.print(okF); Serial.print('/'); Serial.print(nF);
  Serial.print("  B "); Serial.print(okB); Serial.print('/'); Serial.println(nB);
  delay(200);
}
void setup() {
  Serial.begin(115200);
  pinMode(Trig_F, OUTPUT); pinMode(Trig_B, OUTPUT); pinMode(Echo_F, INPUT); pinMode(Echo_B, INPUT);
  pinMode(10, OUTPUT); digitalWrite(10, LOW); pinMode(9, OUTPUT); digitalWrite(9, LOW);
  pinMode(M1_PWM, OUTPUT); pinMode(M1_IN1, OUTPUT); pinMode(M1_IN2, OUTPUT);
  pinMode(M2_PWM, OUTPUT); pinMode(M2_IN1, OUTPUT); pinMode(M2_IN2, OUTPUT);
  motors(0, 0);
  Serial.println("# sonar_motor start (wheels must be off the ground)");
  delay(2000);
}
void loop() {
  phase("OFF       ", 0, 0);
  phase("BOTH 130  ", 130, 130);
  phase("OFF       ", 0, 0);
  phase("BOTH 200  ", 200, 200);
  phase("OFF       ", 0, 0);
  phase("LEFT 130  ", 130, 0);
  phase("OFF       ", 0, 0);
  phase("RIGHT 130 ", 0, 130);
  Serial.println("# ---");
}
