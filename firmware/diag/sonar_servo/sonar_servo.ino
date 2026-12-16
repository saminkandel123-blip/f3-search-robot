#include <Servo.h>
const uint8_t Trig_F = 12, Echo_F = 13;
Servo sF, sB;
int ok = 0, n = 0;
long ping() {
  digitalWrite(Trig_F, LOW); delayMicroseconds(2);
  digitalWrite(Trig_F, HIGH); delayMicroseconds(10); digitalWrite(Trig_F, LOW);
  unsigned long t0 = micros(), t1, t2;
  while (digitalRead(Echo_F) == LOW) { if (micros() - t0 > 60000UL) return -1; }
  t1 = micros();
  while (digitalRead(Echo_F) == HIGH) { if (micros() - t1 > 60000UL) break; }
  t2 = micros();
  return (long)((t2 - t1) / 58.5);
}
void phase(const char* name, int cnt) {
  Serial.print(name); Serial.print(":");
  int good = 0;
  for (int i = 0; i < cnt; i++) { long d = ping(); Serial.print(' '); Serial.print(d); if (d >= 0) good++; delay(80); }
  Serial.print("  -> "); Serial.print(good); Serial.print('/'); Serial.println(cnt);
}
void setup() {
  Serial.begin(115200);
  pinMode(Trig_F, OUTPUT); pinMode(Echo_F, INPUT);
  Serial.println("# sonar_servo start");
}
void loop() {
  phase("A none     ", 8);
  sF.attach(10, 800, 2200); sF.write(100); sB.attach(9, 800, 2200); sB.write(82); delay(500);
  phase("B both on  ", 8);
  sF.detach(); delay(100);
  phase("C B only   ", 8);
  sB.detach(); sF.attach(10, 800, 2200); sF.write(100); delay(300);
  phase("D F only   ", 8);
  sF.detach(); delay(100);
  phase("E none     ", 8);
  // 首振り: 動かして待ち、外してから測る（-1 は Echo が上がらない）
  Serial.print("G move+detach:");
  int good = 0;
  for (int a = -80; a <= 80; a += 20) {
    sF.attach(10, 800, 2200); sF.write(100 + a); delay(a == -80 ? 250 : 60);
    sF.detach(); delay(10);
    long d = ping(); Serial.print(' '); Serial.print(a); Serial.print(':'); Serial.print(d); if (d >= 0) good++;
  }
  sF.attach(10, 800, 2200); sF.write(100); delay(300); sF.detach();
  Serial.print("  -> "); Serial.print(good); Serial.println("/9");
  Serial.println("# ---");
  delay(500);
}
