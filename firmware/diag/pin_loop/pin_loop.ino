// 診断用4: D12 と D13 をジャンパ線で直結して、ピンそのものが生きているかを見る
void setup() {
  Serial.begin(9600);
  pinMode(12, OUTPUT);
}
void loop() {
  pinMode(13, INPUT_PULLUP);  digitalWrite(12, LOW);  delay(5);
  int a = digitalRead(13);
  pinMode(13, INPUT);         digitalWrite(12, HIGH); delay(5);
  int b = digitalRead(13);
  pinMode(13, INPUT);         digitalWrite(12, LOW);  delay(5);
  int c = digitalRead(13);
  Serial.print("D12=LOW(pullup on D13) -> D13="); Serial.print(a);
  Serial.print(" | D12=HIGH -> D13="); Serial.print(b);
  Serial.print(" | D12=LOW -> D13="); Serial.println(c);
  delay(500);
}
