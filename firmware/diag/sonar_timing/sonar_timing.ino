// 診断（2026-12-16）: robot_main の首振りで前の距離センサが 0 しか返さない原因を調べる。
// Echo が上がるまでの遅れ（rise）と Echo の幅（width）を µs で測る。打ち切りは 60ms（sketch1 は無制限）。
//   rise+width が 6500 を超えると、robot_main の pulseIn(…, 6500) は 0 を返す。
// 段階: S = サーボ正面で止めたまま 10回、W = robot_main の広い首振りと同じ（±80°、20°刻み、40ms待ち）
// 表示: 段階 側 角度 pre(測る前の Echo) rise width cm
#include <Servo.h>
const uint8_t Trig_F = 12, Echo_F = 13, Trig_B = 19, Echo_B = 11;
Servo servoF, servoB;
const int CENTER_F = 100, CENTER_B = 82;

void ping(char phase, int side, int ang) {
  uint8_t trig = side > 0 ? Trig_F : Trig_B, echo = side > 0 ? Echo_F : Echo_B;
  int pre = digitalRead(echo);
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10); digitalWrite(trig, LOW);
  unsigned long t0 = micros(), t1 = 0, t2 = 0;
  while (digitalRead(echo) == LOW) { if (micros() - t0 > 60000UL) break; }
  t1 = micros();
  while (digitalRead(echo) == HIGH) { if (micros() - t1 > 60000UL) break; }
  t2 = micros();
  Serial.print(phase); Serial.print(side > 0 ? " F " : " B "); Serial.print(ang);
  Serial.print(" pre="); Serial.print(pre);
  Serial.print(" rise="); Serial.print(t1 - t0);
  Serial.print(" width="); Serial.print(t2 - t1);
  Serial.print(" cm="); Serial.println((t2 - t1) / 58.5, 1);
}

void setup() {
  Serial.begin(115200);
  pinMode(Trig_F, OUTPUT); pinMode(Trig_B, OUTPUT);
  pinMode(Echo_F, INPUT); pinMode(Echo_B, INPUT);
  servoF.attach(10, 800, 2200); servoF.write(CENTER_F);
  servoB.attach(9, 800, 2200);  servoB.write(CENTER_B);
  delay(1000);
  Serial.println("# sonar_timing start");
}

// 段階2: 首を振ったあとの待ち時間 wait を変える。N はサーボを動かさずに同じ時間待つ（比べるため）
void sweep(char phase, int wait, bool move) {
  if (move) servoF.write(CENTER_F - 80);
  delay(300);
  for (int a = -80; a <= 80; a += 20) {
    Serial.print("w"); Serial.print(wait); Serial.print(' ');
    ping(phase, +1, a);
    if (a < 80) { if (move) servoF.write(CENTER_F + a + 20); delay(wait); }
  }
  servoF.write(CENTER_F); delay(500);
}
void loop() {
  for (int i = 0; i < 3; i++) { ping('S', +1, 0); delay(60); }
  sweep('N', 40, false);
  sweep('W', 40, true);
  sweep('W', 100, true);
  sweep('W', 200, true);
  sweep('W', 400, true);
  Serial.println("# ---");
  delay(1000);
}
