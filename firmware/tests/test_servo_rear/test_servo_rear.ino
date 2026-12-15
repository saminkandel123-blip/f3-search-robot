// 【測定用・後ろサーボ専用】後ろのサーボ SG-90（D9）の正面合わせと電源落ち確認
// 本番のスケッチではない。測定のお願い_gemini.html の ⑦（後ろサーボ）で使う。
// test_servo と同じ動きで、ピンだけ D9 に設定済み（コードの書き換え不要）。
//
// 配線（車体組み付け状態・ROBOT.md 第4節）:
//   後ろサーボ SG-90 茶 → GND、赤 → 5V、橙 → D9
// 使い方（シリアルモニタ 115200bps、送信は「LF」）:
//   数字（0〜180）を入れて Enter → その角度へ動かす（本番と同じ attach(9, 800, 2200)）

#include <Servo.h>

Servo sv;

void setup() {
  Serial.begin(115200);
  sv.attach(9, 800, 2200);
  sv.write(90);
  Serial.println(F("後ろサーボ(D9): 角度（0〜180）を入れて Enter"));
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
