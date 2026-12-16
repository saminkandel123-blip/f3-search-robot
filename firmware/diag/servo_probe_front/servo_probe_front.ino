// 【診断用 2026-12-16】前のサーボ（D10）が、正面 100 から左右どこまで振れるか（基板に当たる手前）を探す
// 本番のスケッチではない。40〜160 は 12/16 に当たらないことを確かめた。その外は 2° ずつゆっくり動く。
// 当たりそうになったら、すぐ電源基板の SW を OFF にする。
//
// 使い方（シリアルモニタ 115200bps、送信は「New Line」）:
//   数字（0〜180）→ Enter : その角度まで 2° ずつ動かす。今の角度を1行ずつ表示する
//   例: 164 → 168 → 172 …（時計回り側）／ 36 → 32 → 28 …（反時計回り側）と少しずつ広げる
//   c → Enter : 正面 100 に戻す

#include <Servo.h>

const int CENTER = 100;   // 12/16 実測の前の正面
const int SAFE_LO = 40;   // 12/16 に当たらないことを確認済みの範囲
const int SAFE_HI = 160;
Servo sv;
int cur = CENTER;

void moveTo(int target) {
  while (cur != target) {
    cur += (target > cur) ? 2 : -2;
    if ((target > cur ? target - cur : cur - target) < 2) cur = target;
    sv.write(cur);
    Serial.println(cur);
    delay((cur < SAFE_LO || cur > SAFE_HI) ? 600 : 120);   // 未確認の範囲はゆっくり
  }
}

void setup() {
  Serial.begin(115200);
  sv.attach(10, 800, 2200);
  sv.write(CENTER);
  Serial.println(F("前サーボ(D10) 限界探し: 数字(0〜180)でその角度まで2°ずつ、c で正面100"));
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  if (line == "c") { moveTo(CENTER); return; }
  int a = line.toInt();
  if (a < 0 || a > 180) return;
  if (a == 0 && line != "0") return;   // 数字でない入力は無視
  moveTo(a);
}
