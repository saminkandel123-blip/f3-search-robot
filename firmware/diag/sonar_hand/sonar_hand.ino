// 診断（2026-12-16）: サーボに信号を出さずに前の距離センサを測り続ける。前の首を手でゆっくり回して、
// ケーブルが曲がったり引っぱられたりしたときに固まるか（応答しなくなるか）を見る。
//   固まる → 前のセンサのケーブル（差し込み・曲がり）が原因
//   固まらない → サーボを動かしたときの電気的な原因（電池・サーボのノイズ）
// 0.5秒ごとに1行: 「ok 応答した回数/測った回数  最後の距離」。応答しなかった回は NG と出す。115200bps。
const uint8_t Trig_F = 12, Echo_F = 13;
long ping() {
  if (digitalRead(Echo_F) == HIGH) return -1;     // 前の測定の Echo がまだ High
  digitalWrite(Trig_F, LOW); delayMicroseconds(2);
  digitalWrite(Trig_F, HIGH); delayMicroseconds(10); digitalWrite(Trig_F, LOW);
  unsigned long t0 = micros(), t1, t2;
  while (digitalRead(Echo_F) == LOW) { if (micros() - t0 > 30000UL) return -2; }   // 応答なし
  t1 = micros();
  while (digitalRead(Echo_F) == HIGH) { if (micros() - t1 > 60000UL) break; }
  t2 = micros();
  return (long)((t2 - t1) / 58.5);
}
void setup() {
  Serial.begin(115200);
  pinMode(Trig_F, OUTPUT); pinMode(Echo_F, INPUT);
  pinMode(10, OUTPUT); digitalWrite(10, LOW);    // 前のサーボの信号を止める（手で回せる）
  pinMode(9, OUTPUT);  digitalWrite(9, LOW);     // 後ろのサーボも止める
  Serial.println("# sonar_hand start (servo off)");
}
int ok = 0, n = 0, ng = 0; long last = 0; unsigned long tPrint = 0;
void loop() {
  long d = ping();
  if (d != -1) { n++; if (d >= 0) { ok++; last = d; } else ng++; }
  if (millis() - tPrint >= 500) {
    tPrint = millis();
    Serial.print("ok "); Serial.print(ok); Serial.print('/'); Serial.print(n);
    Serial.print("  d="); Serial.print(last);
    if (ng) Serial.print("  NG");
    Serial.println();
    ok = n = ng = 0;
  }
  delay(60);
}
