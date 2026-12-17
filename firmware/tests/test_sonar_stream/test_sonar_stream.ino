// 【測定用】HC-SR04 の距離を 0.2 秒ごとに出し続ける（缶を動かしながら見る用）
// 配線は test_sonar と同じ: VCC → 5V、GND → GND、Trig → D12、Echo → D13
// 115200bps。1行に距離 [cm] を1つ。0.0 は「見えない」。

const int TRIG = 12;
const int ECHO = 13;

float ping() {
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long t = pulseIn(ECHO, HIGH, 30000UL);  // 30ms で打ち切り（約5m）
  return t / 58.5;                                  // 本番と同じ換算（sketch1）
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
  digitalWrite(TRIG, LOW);
}

void loop() {
  Serial.println(ping(), 1);
  delay(200);
}
