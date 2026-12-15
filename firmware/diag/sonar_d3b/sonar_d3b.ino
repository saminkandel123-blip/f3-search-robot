// 診断用7: Trig D12 を出したあと 300ms、D3 の変化をすべて数える
void setup() { Serial.begin(9600); pinMode(12, OUTPUT); digitalWrite(12, LOW); pinMode(3, INPUT); delay(300); }
void loop() {
  digitalWrite(12, HIGH); delayMicroseconds(20); digitalWrite(12, LOW);
  unsigned long t0 = micros(); long firstUp = -1, firstDown = -1; int rises = 0, p = digitalRead(3);
  while (micros() - t0 < 300000UL) {
    int a = digitalRead(3); long t = micros() - t0;
    if (a != p) { if (a) { rises++; if (firstUp < 0) firstUp = t; } else if (firstDown < 0) firstDown = t; p = a; }
  }
  Serial.print("D3 after trig: rises="); Serial.print(rises);
  Serial.print(" firstUp_us="); Serial.print(firstUp); Serial.print(" firstDown_us="); Serial.println(firstDown);
  delay(200);
}
