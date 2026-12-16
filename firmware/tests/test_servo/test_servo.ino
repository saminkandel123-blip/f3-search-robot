// 【測定用】サーボ SG-90 を1個だけつないで、指令した角度と実際の角度を比べる
// 本番のスケッチではない。docs/調べること・測ること.html の「サーボの角度」で使う。
//
// 配線（Arduino UNO）:
//   SG-90 茶 → GND、赤 → 5V、橙 → D10
// 使い方（シリアルモニタ 115200bps、送信は「LF」）:
//   数字（30〜150）を入れて Enter → その角度へ動かす（本番と同じ attach(800, 2200)）
//   【2026-12-16】30 より小さい・150 より大きい角度は基板にぶつかるので受け付けない
//   （test_servo_rear・robot_main Rev.0.4 と同じ）。元は 0〜180

#include <Servo.h>

Servo sv;

void setup() {
  Serial.begin(115200);
  sv.attach(10, 800, 2200);
  sv.write(90);
  Serial.println(F("前サーボ(D10): 角度（30〜150）を入れて Enter"));
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  int a = line.toInt();
  if (a < 30 || a > 150) return;   // 【2026-12-16】元は 0〜180
  sv.write(a);
  Serial.print(F("write "));
  Serial.println(a);
}
