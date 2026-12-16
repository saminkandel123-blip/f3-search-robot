// 【診断用 2026-12-16】前のサーボ（D10）を正面 100 から左右 60° ずつ、1回だけゆっくり振る
// 本番のスケッチではない。正面 ±60（40〜160）で基板に当たらないかを見るためのもの。
// 150 より先（152〜160）は、今まで回したことのない範囲なので、2° ずつゆっくり動かす。
// 当たりそうになったら、すぐ電源基板の SW を OFF にする。
//
// 使い方（シリアルモニタ 115200bps、送信は「New Line」）:
//   s → Enter : 100 → 40 → 160 → 100 と1回だけ振る
//   数字（40〜160）→ Enter : その角度へ動かす

#include <Servo.h>

const int CENTER = 100;   // 12/16 実測の前の正面
const int LO = 40;        // 正面 -60
const int HI = 160;       // 正面 +60
Servo sv;
int cur = CENTER;

void moveTo(int target) {
  while (cur != target) {
    cur += (target > cur) ? 2 : -2;
    if ((target > cur ? target - cur : cur - target) < 2) cur = target;
    sv.write(cur);
    Serial.println(cur);
    delay(cur > 150 ? 600 : 120);   // 150 より先はゆっくり
  }
}

void setup() {
  Serial.begin(115200);
  sv.attach(10, 800, 2200);
  sv.write(CENTER);
  Serial.println(F("前サーボ(D10) 首振り確認: s で 100→40→160→100、数字(40〜160)でその角度"));
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  if (line == "s") {
    moveTo(LO); delay(500);
    moveTo(HI); delay(500);
    moveTo(CENTER);
    Serial.println(F("done"));
    return;
  }
  int a = line.toInt();
  if (a < LO || a > HI) return;
  moveTo(a);
}
