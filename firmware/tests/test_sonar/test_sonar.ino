// 【測定用】距離センサ HC-SR04 を1個だけつないで、距離の読みを確かめる
// 本番のスケッチではない。docs/調べること・測ること.html の「缶が見える角度」で使う。
//
// 配線（Arduino UNO）:
//   HC-SR04 VCC → 5V、GND → GND、Trig → D12、Echo → D13
// 使い方:
//   シリアルモニタを 115200bps・「改行」ありにして、m を入れて Enter を押す。
//   10回測って、1行に「10回の距離 [cm]」をカンマ区切りで出す。0.0 は「見えない」。

const int TRIG = 12;
const int ECHO = 13;
const int N = 10;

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
  Serial.println(F("m を入れて Enter で10回測ります"));
}

void loop() {
  if (!Serial.available()) return;
  while (Serial.available()) Serial.read();
  for (int i = 0; i < N; i++) {
    Serial.print(ping(), 1);
    Serial.print(i < N - 1 ? ',' : '\n');
    delay(60);  // 測定用なので delay を使う。前のこだまが消えるまで60ms空ける
  }
}
