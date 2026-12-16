// 診断（2026-12-16）: 首を動かしてから何ms 待って測れば、前の距離センサが固まらないか。
// 首を 20°動かす → wait ms のあいだは Trig を出さない → 1回測る。答えなければ、答えるまでの時間も測る。
#include <Servo.h>
const uint8_t Trig_F = 12, Echo_F = 13;
Servo sF;
long ping() {
  if (digitalRead(Echo_F) == HIGH) return -1;
  digitalWrite(Trig_F, LOW); delayMicroseconds(2);
  digitalWrite(Trig_F, HIGH); delayMicroseconds(10); digitalWrite(Trig_F, LOW);
  unsigned long t0 = micros(), t1, t2;
  while (digitalRead(Echo_F) == LOW) { if (micros() - t0 > 30000UL) return -2; }
  t1 = micros();
  while (digitalRead(Echo_F) == HIGH) { if (micros() - t1 > 60000UL) break; }
  t2 = micros();
  return (long)((t2 - t1) / 58.5);
}
void setup() {
  Serial.begin(115200);
  pinMode(Trig_F, OUTPUT); pinMode(Echo_F, INPUT);
  sF.attach(10, 800, 2200); sF.write(100); delay(1500);
  Serial.println("# sonar_settle start");
}
int waits[] = {40, 100, 200, 300};
int pos = 0;
void loop() {
  for (int w = 0; w < 4; w++) {
    int okFirst = 0, n = 8; unsigned long deadSum = 0;
    for (int i = 0; i < n; i++) {
      pos = (pos == 0) ? 20 : 0;                  // 100 と 120 を行き来（20°）
      sF.write(100 + pos);
      delay(waits[w]);
      long d = ping();
      if (d >= 0) { okFirst++; }
      else {
        unsigned long m = millis();
        while (millis() - m < 3000) { delay(30); if (ping() >= 0) break; }
        deadSum += millis() - m;
      }
      delay(100);
    }
    Serial.print("wait="); Serial.print(waits[w]); Serial.print("ms  first ok "); Serial.print(okFirst);
    Serial.print('/'); Serial.print(n); Serial.print("  dead total "); Serial.print(deadSum); Serial.println("ms");
  }
  Serial.println("# ---");
}
