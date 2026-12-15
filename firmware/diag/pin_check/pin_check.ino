// 診断用5: D12 を High にしたとき本当に High になっているか、D12/D13 が何かに Low へ引かれていないかを見る
void setup() { Serial.begin(9600); }
void loop() {
  pinMode(13, INPUT);
  pinMode(12, OUTPUT); digitalWrite(12, HIGH); delay(5);
  int d12_drive = digitalRead(12);             // ピンの実際の電圧（PINB）
  pinMode(12, INPUT_PULLUP); pinMode(13, INPUT_PULLUP); delay(5);
  int pu12 = digitalRead(12), pu13 = digitalRead(13);
  pinMode(12, INPUT); pinMode(13, INPUT);
  pinMode(10, INPUT_PULLUP); pinMode(8, INPUT_PULLUP); delay(5);
  int pu10 = digitalRead(10), pu8 = digitalRead(8);   // 比較用
  pinMode(10, INPUT); pinMode(8, INPUT);
  Serial.print("D12 driven HIGH reads="); Serial.print(d12_drive);
  Serial.print(" | pullup: D12="); Serial.print(pu12); Serial.print(" D13="); Serial.print(pu13);
  Serial.print(" | ref pullup D10="); Serial.print(pu10); Serial.print(" D8="); Serial.println(pu8);
  delay(500);
}
