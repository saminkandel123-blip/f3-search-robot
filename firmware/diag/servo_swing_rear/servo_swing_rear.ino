// 【診断用 2026-12-16】後ろのサーボ（D9）を正面 82 から左右 60° ずつ、1回だけゆっくり振る
// 本番のスケッチではない。正面 ±60（22〜142）で基板に当たらないかを見るためのもの。
// 30 より手前（28〜22）は、今まで回したことのない範囲なので、2° ずつゆっくり動かす。
// 当たりそうになったら、すぐ電源基板の SW を OFF にする。
//
// 使い方（シリアルモニタ 115200bps、送信は「New Line」）:
//   s → Enter : 82 → 142 → 22 → 82 と1回だけ振る
//   数字（22〜142）→ Enter : その角度へ動かす

#include <Servo.h>

const int CENTER = 82;    // 12/16 実測の後ろの正面
const int LO = 22;        // 正面 -60
const int HI = 142;       // 正面 +60
Servo sv;
int cur = CENTER;

void moveTo(int target) {
  while (cur != target) {
    cur += (target > cur) ? 2 : -2;
    if ((target > cur ? target - cur : cur - target) < 2) cur = target;
    sv.write(cur);
    Serial.println(cur);
    delay(cur < 30 ? 600 : 120);    // 30 より手前はゆっくり
  }
}

void setup() {
  Serial.begin(115200);
  sv.attach(9, 800, 2200);
  sv.write(CENTER);
  Serial.println(F("後ろサーボ(D9) 首振り確認: s で 82→142→22→82、数字(22〜142)でその角度"));
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  if (line == "s") {
    moveTo(HI); delay(500);
    moveTo(LO); delay(500);
    moveTo(CENTER);
    Serial.println(F("done"));
    return;
  }
  int a = line.toInt();
  if (a < LO || a > HI) return;
  moveTo(a);
}
