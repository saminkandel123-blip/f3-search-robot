// サーボを attach しない。前と後ろを交互に測るだけ
const uint8_t Trig_F = 12, Echo_F = 13, Trig_B = 19, Echo_B = 11;
void ping(int side) {
  uint8_t trig = side > 0 ? Trig_F : Trig_B, echo = side > 0 ? Echo_F : Echo_B;
  int pre = digitalRead(echo);
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10); digitalWrite(trig, LOW);
  unsigned long t0 = micros(), t1, t2;
  while (digitalRead(echo) == LOW) { if (micros() - t0 > 60000UL) break; }
  t1 = micros();
  while (digitalRead(echo) == HIGH) { if (micros() - t1 > 60000UL) break; }
  t2 = micros();
  Serial.print(side > 0 ? "F" : "B"); Serial.print(" pre="); Serial.print(pre);
  Serial.print(" rise="); Serial.print(t1 - t0); Serial.print(" width="); Serial.print(t2 - t1);
  Serial.print(" cm="); Serial.println((t2 - t1) / 58.5, 1);
}
void setup() {
  Serial.begin(115200);
  pinMode(Trig_F, OUTPUT); pinMode(Trig_B, OUTPUT); pinMode(Echo_F, INPUT); pinMode(Echo_B, INPUT);
  pinMode(10, OUTPUT); digitalWrite(10, LOW); pinMode(9, OUTPUT); digitalWrite(9, LOW);
  Serial.println("# sonar_both start (servo off)");
}
void loop() { ping(+1); delay(80); ping(-1); delay(80); }
