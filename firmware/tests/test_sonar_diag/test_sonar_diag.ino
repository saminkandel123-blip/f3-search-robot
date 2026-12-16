// 【診断用】HC-SR04 が 0.0 しか返さないときの原因切り分け
// 1秒ごとに次を出す:
//   idle  … 測る前の Echo ピンの状態（正常なら 0）
//   12→13 … Trig=D12, Echo=D13（正しい配線）で測った Echo の長さ [us]（0 = 返事なし）
//   13→12 … Trig と Echo を逆に挿したときの読み
// 115200bps

unsigned long ping(int trig, int echo) {
  pinMode(echo, INPUT);
  pinMode(trig, OUTPUT);
  digitalWrite(trig, LOW);
  delayMicroseconds(5);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long t = pulseIn(echo, HIGH, 60000UL);
  pinMode(trig, INPUT);  // 次の組み合わせのために両方入力に戻す
  return t;
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("diag start"));
}

void loop() {
  pinMode(12, INPUT);
  pinMode(13, INPUT);
  Serial.print(F("idle D12="));
  Serial.print(digitalRead(12));
  Serial.print(F(" D13="));
  Serial.print(digitalRead(13));
  unsigned long a = ping(12, 13);
  delay(60);
  unsigned long b = ping(13, 12);
  Serial.print(F(" | 12->13: "));
  Serial.print(a);
  Serial.print(F("us ("));
  Serial.print(a / 58.5, 1);
  Serial.print(F("cm) | 13->12: "));
  Serial.print(b);
  Serial.print(F("us ("));
  Serial.print(b / 58.5, 1);
  Serial.println(F("cm)"));
  delay(1000);
}
