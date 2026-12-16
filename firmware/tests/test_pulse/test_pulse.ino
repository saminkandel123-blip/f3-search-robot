// 【測定用】決めた時間だけ走って（または、その場で回って）ブレーキをかける
// 本番のスケッチではない。進んだ距離・回った角度を測り、時間ごとの値から
// 「動き出しの遅れ」と「止まるまでの滑り」、遅い PWM で動くかを調べる。
// ピンと PWM の上げ方は robot_main.ino と同じ（10ms あたり PWM 20 まで、止めるときはブレーキ）。
// その場旋回は robot_main.ino の MODE_CAL_TURN と同じく、左右の車輪を逆向きに回す。
//
// 使い方（シリアルモニタ 115200bps、送信は「LF」）:
//   数字（例: 500）       → 2秒後に、その時間 [ms] だけ前に走ってブレーキ
//   r と数字（例: r500）  → 2秒後に、その時間だけ右回り（上から見て時計回り）にその場旋回
//   l と数字（例: l500）  → 同じく左回り
//   p と数字（例: p130）  → PWM を変える（50〜230、はじめは 200）
//   INVERT_L / INVERT_R は robot_main.ino と同じ値にする。

const uint8_t M1_PWM = 5, M1_IN1 = 14, M1_IN2 = 15;  // 右【2026.12.16 左右入れ替え】
const uint8_t M2_PWM = 6, M2_IN1 = 16, M2_IN2 = 17;  // 左【2026.12.16 左右入れ替え】
const bool INVERT_L = true;   // 【2026.12.16 実測 false→true】IN1=High（前進の指令）で左右とも後ろに回った（test_pulse 8a）
const bool INVERT_R = true;   // 【2026.12.16 実測 false→true】同上

int runPwm = 200;

// val: 正で前、負で後ろ、0 でブレーキ（robot_main.ino の writeOneMotor と同じ組み合わせ）
void writeOne(uint8_t pwmPin, uint8_t in1, uint8_t in2, bool invert, int val) {
  if (val == 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, HIGH); analogWrite(pwmPin, 0);
    return;
  }
  bool fwd = (val > 0) != invert;
  digitalWrite(in1, fwd ? HIGH : LOW);
  digitalWrite(in2, fwd ? LOW : HIGH);
  analogWrite(pwmPin, abs(val));
}

// signL, signR: 左右の向き（+1 前、-1 後ろ）
void run(unsigned long ms, int signL, int signR) {
  delay(2000);
  unsigned long t0 = millis(), lastRamp = t0;
  int cur = 0;
  while (millis() - t0 < ms) {
    if (millis() - lastRamp >= 10 && cur < runPwm) {  // 10ms あたり PWM 20 まで
      lastRamp = millis();
      cur = min(cur + 20, runPwm);
      writeOne(M2_PWM, M2_IN1, M2_IN2, INVERT_L, signL * cur);
      writeOne(M1_PWM, M1_IN1, M1_IN2, INVERT_R, signR * cur);
    }
  }
  writeOne(M2_PWM, M2_IN1, M2_IN2, INVERT_L, 0);
  writeOne(M1_PWM, M1_IN1, M1_IN2, INVERT_R, 0);
  Serial.print(F("PWM ")); Serial.print(runPwm);
  Serial.print(F(" で ")); Serial.print(ms); Serial.println(F("ms 動いてブレーキ"));
}

void setup() {
  Serial.begin(115200);
  pinMode(M1_PWM, OUTPUT); pinMode(M1_IN1, OUTPUT); pinMode(M1_IN2, OUTPUT);
  pinMode(M2_PWM, OUTPUT); pinMode(M2_IN1, OUTPUT); pinMode(M2_IN2, OUTPUT);
  writeOne(M2_PWM, M2_IN1, M2_IN2, INVERT_L, 0);
  writeOne(M1_PWM, M1_IN1, M1_IN2, INVERT_R, 0);
  Serial.println(F("500 で前へ / r500 で右回り / l500 で左回り / p130 で PWM を変える"));
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  char c = line.charAt(0);
  if (c == 'p') {
    runPwm = constrain(line.substring(1).toInt(), 50, 230);
    Serial.print(F("PWM = ")); Serial.println(runPwm);
    return;
  }
  if (c == 'r') { run(constrain(line.substring(1).toInt(), 50, 5000), +1, -1); return; }
  if (c == 'l') { run(constrain(line.substring(1).toInt(), 50, 5000), -1, +1); return; }
  run(constrain(line.toInt(), 50, 5000), +1, +1);
}
