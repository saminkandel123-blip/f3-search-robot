#include <Servo.h>
const uint8_t Trig_F = 12, Echo_F = 13, Trig_B = 19, Echo_B = 11;
Servo sF;
// 1回測る。Echo が 30ms 以内に上がらなければ -1
long ping(uint8_t trig, uint8_t echo) {
  if (digitalRead(echo) == HIGH) return -2;   // 前の Echo がまだ High
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10); digitalWrite(trig, LOW);
  unsigned long t0 = micros(), t1, t2;
  while (digitalRead(echo) == LOW) { if (micros() - t0 > 30000UL) return -1; }
  t1 = micros();
  while (digitalRead(echo) == HIGH) { if (micros() - t1 > 60000UL) break; }
  t2 = micros();
  return (long)((t2 - t1) / 58.5);
}
void setup() {
  Serial.begin(115200);
  pinMode(Trig_F, OUTPUT); pinMode(Trig_B, OUTPUT); pinMode(Echo_F, INPUT); pinMode(Echo_B, INPUT);
  sF.attach(10, 800, 2200); sF.write(100); delay(1000);
  Serial.println("# sonar_recover start");
}
int tgt[] = {80, 120, 100, 60, 140, 100};
int k = 0;
void loop() {
  // 1) 前の首を 20〜40° 動かした直後に後ろを1回、そのあと前が答えるまで測り続ける
  unsigned long m = millis();
  sF.write(tgt[k]); k = (k + 1) % 6;
  delay(5);
  long b = ping(Trig_B, Echo_B);
  Serial.print("move->"); Serial.print(tgt[(k + 5) % 6]); Serial.print(" B@5ms="); Serial.print(b);
  Serial.print(" F:");
  long d = -1; unsigned long first = 0; int tries = 0;
  while (millis() - m < 3000) {
    d = ping(Trig_F, Echo_F); tries++;
    if (d >= 0) { first = millis() - m; break; }
    delay(20);
  }
  Serial.print(" first ok at "); Serial.print(first); Serial.print("ms (tries "); Serial.print(tries);
  Serial.print(", d="); Serial.print(d); Serial.println(")");
  delay(700);
}
