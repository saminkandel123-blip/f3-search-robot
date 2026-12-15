// 【測定用】首を振った直後に距離を測ると、正しい値が出るかを確かめる
// 本番のスケッチではない。docs/調べること・測ること.html の「首振りの直後」の測定で使う。
//
// 配線（Arduino UNO）:
//   SG-90 茶 → GND、赤 → 5V、橙 → D10
//   HC-SR04 VCC → 5V、GND → GND、Trig → D12、Echo → D13
//   HC-SR04 はサーボの上に載せる。
// 準備:
//   test_servo で正面になる角度を調べ、下の FRONT に入れる。缶をセンサの正面30cmに置く。
// 使い方:
//   シリアルモニタ 115200bps・「改行」ありで、m を入れて Enter を押す。
//   20°外を向く → 正面へ振る → 決めた時間だけ待って1回測る、を
//   待ち時間 0〜120ms の7通り × 10回 くり返し、「待ちms,回,距離cm」を1行ずつ出す。

#include <Servo.h>

const int TRIG = 12;
const int ECHO = 13;
const int FRONT = 90;  // 正面になる write の値（test_servo で測った値に直す）
const int WAITS[] = {0, 10, 20, 40, 60, 80, 120};
const int N_WAIT = sizeof(WAITS) / sizeof(WAITS[0]);

Servo sv;

float ping() {
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long t = pulseIn(ECHO, HIGH, 30000UL);
  return t / 58.5;
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
  digitalWrite(TRIG, LOW);
  sv.attach(10, 800, 2200);
  sv.write(FRONT);
  Serial.println(F("m を入れて Enter で始めます"));
}

void loop() {
  if (!Serial.available()) return;
  while (Serial.available()) Serial.read();
  Serial.println(F("待ちms,回,距離cm"));
  for (int w = 0; w < N_WAIT; w++) {
    for (int i = 1; i <= 10; i++) {
      sv.write(FRONT - 20);
      delay(800);            // 外を向いて止まるまで待つ
      sv.write(FRONT);
      delay(WAITS[w]);       // 振ってから測るまでの待ち時間
      float d = ping();
      Serial.print(WAITS[w]); Serial.print(',');
      Serial.print(i);        Serial.print(',');
      Serial.println(d, 1);
      delay(60);
    }
  }
  Serial.println(F("おわり"));
}
