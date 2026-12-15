// 【測定用】サーボ SG-90 を1個だけつないで、指令した角度と実際の角度を比べる
// 本番のスケッチではない。docs/調べること・測ること.html の「サーボの角度」で使う。
//
// 配線（Arduino UNO）:
//   SG-90 茶 → GND、赤 → 5V、橙 → D10
// 使い方（シリアルモニタ 115200bps、送信は「LF」）:
//   数字（0〜180）を入れて Enter → その角度へ動かす（本番と同じ attach(800, 2200)）

#include <Servo.h>

Servo sv;

void setup() {
  Serial.begin(115200);
  sv.attach(10, 800, 2200);
  sv.write(90);
  Serial.println(F("角度（0〜180）を入れて Enter"));
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  int a = line.toInt();
  if (a < 0 || a > 180) return;
  sv.write(a);
  Serial.print(F("write "));
  Serial.println(a);
}
