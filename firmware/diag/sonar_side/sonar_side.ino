// 診断（2026-12-16）: robot_simple で外周を走るとき、横（左 -80°）を向いた前の距離センサで缶が見えるか。
// 前の首を 左(-80°) → 正面(0°) → 右(+80°) の順に向け、それぞれ 1.5秒止めて 0.1秒ごとに測る。
// 表示: 向き 距離cm（0 は反射なし、-2 は応答なし・2cm 未満、-1 は前の測定中）。115200bps。
#include <Servo.h>
const uint8_t Trig_F = 12, Echo_F = 13;
const int CENTER_F = 100;   // 【2026.12.16 実測】前の首の正面。+ で上から見て時計回り（右）
Servo sF;
float ping() {
  if (digitalRead(Echo_F) == HIGH) return -1;
  digitalWrite(Trig_F, LOW); delayMicroseconds(2);
  digitalWrite(Trig_F, HIGH); delayMicroseconds(10); digitalWrite(Trig_F, LOW);
  unsigned long t = pulseIn(Echo_F, HIGH, 9000);
  if (t == 0) return (digitalRead(Echo_F) == HIGH) ? 0 : -2;
  float d = t / 58.5;
  return d < 2.0 ? -2 : d;
}
void setup() {
  Serial.begin(115200);
  pinMode(Trig_F, OUTPUT); pinMode(Echo_F, INPUT);
  sF.attach(10, 800, 2200); sF.write(CENTER_F); delay(800);
  Serial.println("# sonar_side start");
}
const int dirs[] = {-80, 0, 80};
const char* names[] = {"LEFT -80", "FRONT 0", "RIGHT +80"};
void loop() {
  for (int k = 0; k < 3; k++) {
    sF.write(CENTER_F + dirs[k]);
    delay(400);
    Serial.print(names[k]); Serial.print(':');
    for (int i = 0; i < 15; i++) { Serial.print(' '); Serial.print(ping(), 0); delay(100); }
    Serial.println();
  }
  Serial.println("# ---");
}
