// 【測定用・⑨番専用】40cm 前進 → 3秒停止 → 40cm 後退（PWM 150）
// 本番のスケッチではない。測定のお願い_gemini.html の ⑨ で使う。
// robot_main.ino の MODE_CAL_STRAIGHT（CAL_DIST_CM=40, CAL_PWM=150）と
// 全く同じモータ制御・ランプ・オドメトリを抜き出してあるので、本番コードの書き換え不要。
//
// 使い方（シリアルモニタ 115200bps、送信は「LF」）:
//   1. 下の INVERT_L / INVERT_R だけ、⑧（test_pulse）で決めた値に合わせて書き込む
//   2. 車体をスタート線に置き、g を入れて Enter
//      → 2秒後に 40cm 前進 → 3秒停止（odo dist 1行目を表示）→ 40cm 後退（2行目を表示）
//   3. 2回目・3回目も、スタート線に置き直して g → Enter だけで続けて測れる

// ▼ 書き換えるのはここだけ（⑧ test_pulse で決めた値に合わせる）
const bool INVERT_L = true;   // 【2026.12.16 実測 false→true】IN1=High（前進の指令）で左右とも後ろに回った（test_pulse 8a）
const bool INVERT_R = true;   // 【2026.12.16 実測 false→true】同上

// --- 以下は設定済み（触らなくてOK） ---
const uint8_t M1_PWM = 5, M1_IN1 = 14, M1_IN2 = 15;  // 右モータ（A0/A1）【2026.12.16 左右入れ替え】
const uint8_t M2_PWM = 6, M2_IN1 = 16, M2_IN2 = 17;  // 左モータ（A2/A3）【2026.12.16 左右入れ替え】
// const uint8_t STBY   = 3;  // robot_main Rev.0.3 と同じ。JP1 短絡で STBY は常に High。Arduino にはつながない（D3 は空き）

const float CAL_DIST_CM = 40.0;
const int   CAL_PWM     = 150;

// robot_main.ino と同じ定数
const int PWM_MAX       = 230;
const int PWM_MIN       = 100;
const int PWM_SLOW      = 130;
const int PWM_RAMP      = 20;
const unsigned long MOTOR_TICK_MS    = 10;
const unsigned long REVERSE_BRAKE_MS = 50;
const unsigned long SETTLE_MS        = 80;
const unsigned long DRIVE_TIMEOUT_MS = 8000;

const int   SPEED_PWM[] = {90, 100, 150, 200, 230};
const float SPEED_CMS[] = {0.0, 15.0, 24.0, 32.0, 36.0};
const int   N_SPEED     = sizeof(SPEED_PWM) / sizeof(SPEED_PWM[0]);

// 状態変数
int cmdL = 0, cmdR = 0;
int curL = 0, curR = 0;
unsigned long brakeUntilL = 0, brakeUntilR = 0;
unsigned long lastMotorMs = 0, lastOdoMs = 0;
float odoDist = 0;

bool timeUp(unsigned long now, unsigned long t) {
  return (long)(now - t) >= 0;
}

void writeOneMotor(uint8_t pwmPin, uint8_t in1, uint8_t in2, bool invert, int val) {
  if (val == 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, HIGH);
    analogWrite(pwmPin, 0);
    return;
  }
  bool fwd = (val > 0) != invert;
  digitalWrite(in1, fwd ? HIGH : LOW);
  digitalWrite(in2, fwd ? LOW : HIGH);
  analogWrite(pwmPin, constrain(abs(val), 0, 255));
}

void writeMotors() {
  writeOneMotor(M2_PWM, M2_IN1, M2_IN2, INVERT_L, curL);
  writeOneMotor(M1_PWM, M1_IN1, M1_IN2, INVERT_R, curR);
}

float speedOf(int pwm) {
  int a = abs(pwm);
  if (a <= SPEED_PWM[0]) return 0;
  for (int i = 1; i < N_SPEED; i++) {
    if (a <= SPEED_PWM[i]) {
      float r = (float)(a - SPEED_PWM[i - 1]) / (SPEED_PWM[i] - SPEED_PWM[i - 1]);
      return SPEED_CMS[i - 1] + r * (SPEED_CMS[i] - SPEED_CMS[i - 1]);
    }
  }
  return SPEED_CMS[N_SPEED - 1] * a / SPEED_PWM[N_SPEED - 1];
}

void integrateOdometry(unsigned long now) {
  float dt = (now - lastOdoMs) / 1000.0;
  lastOdoMs = now;
  if (dt <= 0) return;
  float vL = (curL >= 0 ? 1 : -1) * speedOf(curL);
  float vR = (curR >= 0 ? 1 : -1) * speedOf(curR);
  float v  = (vL + vR) / 2.0;
  odoDist += fabs(v) * dt;
}

int stepToward(int cur, int tgt, unsigned long &brakeUntil, unsigned long now) {
  if (tgt == 0) {
    if (cur != 0) brakeUntil = now + REVERSE_BRAKE_MS;
    return 0;
  }
  if (cur != 0 && ((cur > 0) != (tgt > 0))) {
    brakeUntil = now + REVERSE_BRAKE_MS;
    return 0;
  }
  if (!timeUp(now, brakeUntil)) return 0;
  int a = abs(cur), t = abs(tgt), s = (tgt > 0) ? 1 : -1;
  if (a < PWM_MIN) a = min(t, PWM_MIN);
  else if (t > a)  a = min(t, a + PWM_RAMP);
  else             a = max(t, a - PWM_RAMP);
  return s * a;
}

void stopMotors(unsigned long now) {
  integrateOdometry(now);
  if (curL != 0) brakeUntilL = now + REVERSE_BRAKE_MS;
  if (curR != 0) brakeUntilR = now + REVERSE_BRAKE_MS;
  cmdL = cmdR = curL = curR = 0;
  writeMotors();
}

void updateMotors(unsigned long now) {
  if (now - lastMotorMs < MOTOR_TICK_MS) return;
  lastMotorMs = now;
  integrateOdometry(now);
  curL = stepToward(curL, cmdL, brakeUntilL, now);
  curR = stepToward(curR, cmdR, brakeUntilR, now);
  writeMotors();
}

void driveOnce(float cm, int dir, int pwm) {
  unsigned long startMs = millis();
  lastOdoMs = lastMotorMs = startMs;
  float startOdo = odoDist;

  while (true) {
    unsigned long now = millis();
    float rem = cm - (odoDist - startOdo);
    if (rem <= 0.3 || now - startMs > DRIVE_TIMEOUT_MS) {
      stopMotors(now);
      break;
    }
    int p = (rem < 6.0) ? min(pwm, PWM_SLOW) : pwm;
    int v = constrain(dir * p, -PWM_MAX, PWM_MAX);
    cmdL = v;
    cmdR = v;
    updateMotors(now);
  }
  delay(SETTLE_MS);
}

void runRoundTrip() {
  Serial.println(F("2秒後に 40cm 前進します..."));
  delay(2000);

  odoDist = 0;
  cmdL = cmdR = curL = curR = 0;
  brakeUntilL = brakeUntilR = millis();

  driveOnce(CAL_DIST_CM, +1, CAL_PWM);
  Serial.print(F("odo dist="));
  Serial.println(odoDist, 1);
  Serial.println(F("3秒停止中（印を付けてください）..."));
  delay(3000);

  driveOnce(CAL_DIST_CM, -1, CAL_PWM);
  Serial.print(F("odo dist="));
  Serial.println(odoDist, 1);
  Serial.println(F("done（次の回は置き直して g → Enter）"));
}

void setup() {
  Serial.begin(115200);
  // pinMode(STBY, OUTPUT); digitalWrite(STBY, LOW);  // robot_main Rev.0.3 と同じく止めた
  pinMode(M1_PWM, OUTPUT); pinMode(M1_IN1, OUTPUT); pinMode(M1_IN2, OUTPUT);
  pinMode(M2_PWM, OUTPUT); pinMode(M2_IN1, OUTPUT); pinMode(M2_IN2, OUTPUT);
  writeMotors();
  // digitalWrite(STBY, HIGH);  // robot_main Rev.0.3 と同じく止めた
  Serial.println(F("test_cal_back40 準備OK: g を入れて Enter で 40cm往復(PWM150)"));
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line == "g") runRoundTrip();
}
