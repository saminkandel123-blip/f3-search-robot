// 診断用9: 後ろの Trig がどのピンにつながっているかを探す。A5 と D9 で交互に Trig を出し、D11 の反応を見る
void fireWatch(int trig) {
  // 前の反応が終わるまで待つ（最大 300ms）
  unsigned long w = millis(); while (digitalRead(11) && millis() - w < 300) {}
  int before = digitalRead(11);
  digitalWrite(trig, HIGH); delayMicroseconds(20); digitalWrite(trig, LOW);
  unsigned long t0 = micros(); long up = -1, down = -1; int p = before;
  while (micros() - t0 < 100000UL) {
    int a = digitalRead(11); long t = micros() - t0;
    if (a != p) { if (a && up < 0) up = t; else if (!a && up >= 0 && down < 0) down = t; p = a; }
  }
  Serial.print("trig pin "); Serial.print(trig == 19 ? "A5" : "D9");
  Serial.print(" before="); Serial.print(before);
  Serial.print(" up_us="); Serial.print(up); Serial.print(" down_us="); Serial.print(down);
  if (up >= 0 && down > up) { Serial.print(" cm="); Serial.print((down - up) / 58.5); }
  Serial.println();
}
void setup() { Serial.begin(9600); pinMode(19, OUTPUT); digitalWrite(19, LOW); pinMode(9, OUTPUT); digitalWrite(9, LOW); pinMode(11, INPUT); delay(300); }
void loop() { fireWatch(19); delay(150); fireWatch(9); delay(150); }
