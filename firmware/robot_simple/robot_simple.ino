#include "Arduino.h"
#include "avr/io.h"
#include "Servo.h"
//==================================================================
//  探索ロボット F3班 シンプル版（外周を時計回りに回るだけ）
//  Arduino UNO
//
//  動き
//   1) スタートしたら前の首を正面にして、まっすぐ進む。前のフォトセンサが黒を踏んだら、
//      直前の距離が近ければ缶の円（完了）、遠ければ台の縁とみなす。
//   2) 縁を踏んだら CORNER_BACK_CM 下がって右へ 90°。前の首を左（外側）に向けて外周を走る（CRUISE）。
//   3) 走りながら左の距離が SIDE_CAN_CM 以内なら缶。少し進んで左へ 90°、首を ±30° 振って
//      いちばん近い向きへ向き直し、前の距離センサを見ながら寄る。
//   4) 前のフォトセンサが黒 かつ 距離が DONE_CM 以内で完了（実施要項: 距離センサとフォトセンサの AND）。
//      止まって LED とブザーを STOP_MS。そのあと、寄った分だけ下がり、もとの向きに戻って外周を続ける。
//   5) 外周の途中で前が黒を踏んだら、そこが角。2) に戻る。
//  地図・推定位置の補正・後ろの距離センサと後ろのサーボは使わない（推定位置はログ用だけ）。
//  後ろのフォトセンサは、下がるときに黒を踏んだら止まるためだけに使う。
//
//  モータ・サーボ・距離センサの関数とピン、実測値は robot_main Rev.0.10 からそのまま持ってきた。
//
//  改訂履歴
//  2026.12.16  Rev.0.1  新規。robot_main が複雑で、推定位置のずれから同じ缶に戻り続けたため（17:36・18:35 の試走）、
//               班で「外周を回るだけのシンプルな版」を作ることにした
//  2026.12.16  Rev.0.2  ログに横の距離（s:）を足した。18:52 の試走は前の距離センサの線が外れていて、最初から一度も測れていなかった
//==================================================================

// true: シリアルで 's' を受け取ってから走り出す（USB をつないでログを取るとき）。
//   ★本番（USB なし）は false にする。true のままだと、いつまでも走り出さない
const bool START_BY_SERIAL = true;

//------------------------------------------------------------------
//  ピン割り当て（docs/ROBOT.md の表。robot_main と同じ）
//------------------------------------------------------------------
#define M1_PWM      5   // 右モータ 速度【2026.12.16 実測で左右入れ替え】
#define M1_IN1     14   // 右モータ 方向（A0）
#define M1_IN2     15   // 右モータ 方向（A1）
#define M2_PWM      6   // 左モータ 速度
#define M2_IN1     16   // 左モータ 方向（A2）
#define M2_IN2     17   // 左モータ 方向（A3）
#define SERVO_F_pin 10  // 前のサーボ
#define SERVO_B_pin  9  // 後ろのサーボ（このプログラムでは正面に固定）
#define Trig_F     12   // 前の距離センサ
#define Echo_F     13
#define Trig_B     19   // 後ろの距離センサ（使わない。Trig は Low のまま）
#define PF1_pin     7   // 前のフォトセンサ【2026.12.16 実測で前後入れ替え】
#define PF2_pin     8   // 前のフォトセンサ
#define PB1_pin     2   // 後ろのフォトセンサ
#define PB2_pin     4   // 後ろのフォトセンサ
#define ALARM_pin  18   // ブザーとLED（A4）

//------------------------------------------------------------------
//  定数
//------------------------------------------------------------------
// --- モータ（robot_main Rev.0.10 と同じ）---
const int PWM_MAX       = 230;  // 【手引き】
const int PWM_MIN       = 100;  // 【手引き】【2026.12.16 実測】床で 100 から動く
const int PWM_RAMP      = 20;   // 【資料】10msあたりの PWM の変化の上限
const unsigned long MOTOR_TICK_MS    = 10;  // 【資料】
const unsigned long REVERSE_BRAKE_MS = 50;  // 【資料】前進と後退の切り替えに挟むブレーキ
const bool INVERT_L = true;     // 【2026.12.16 実測】
const bool INVERT_R = true;     // 【2026.12.16 実測】
const int   SPEED_PWM[] = {90, 100, 150, 200, 230};
const float SPEED_CMS[] = {0.0, 18.3, 28.3, 36.7, 41.7};  // 【2026.12.16 実測】230 は【仮】
const int   N_SPEED = sizeof(SPEED_PWM) / sizeof(SPEED_PWM[0]);
const float TRACK_CM = 11.0;    // 【2026.12.16 実測】実効トレッド（旋回の角度の推定に使う）
const float MOTOR_LAG_S = 0.12; // 【2026.12.16 実測】動き出しの遅れ

// --- 速さ ---
const int PWM_GO       = 150;   // 【仮】スタート直後にまっすぐ進む
const int PWM_CRUISE   = 130;   // 【仮】外周を走る（横の距離を見ながらなので遅め）
const int PWM_APPROACH = 120;   // 【仮】缶に寄る
const int PWM_BACK     = 130;   // 【仮】下がる
const int PWM_TURN     = 150;   // 【仮】その場旋回
const int PWM_TURN_SLOW = 110;  // 【仮】目標の向きの手前

// --- 距離（cm）---
const float SIDE_CAN_CM    = 35.0;  // 【仮】外周を走るとき、左の距離がこれ以内なら缶（縁から約30cm を走り、缶は縁から約9cm）
const float ADVANCE_CM     = 10.0;  // 【仮】缶を見つけてから、向きを変える前に進む距離（距離センサは中心より約9cm 前）
const float AIM_MAX_CM     = 45.0;  // 【仮】向き直しの首振りで、これより遠いものは缶とみなさない
const float DONE_CM        = 10.0;  // 【仮】黒を踏んだときの直前の距離がこれ以内なら缶の円（資料の完了距離は約8cm）
const float CORNER_BACK_CM = 20.0;  // 【仮】縁を踏んだら下がる距離（前のフォトセンサが縁 → 中心は縁から約30cm）
const float IGNORE_CM      = 20.0;  // 【仮】外周に戻ってから、これだけ進むまでは缶を探さない（同じ缶を見ない）
const float SONAR_MIN_CM   = 2.0;   // 【2026.12.16】これより近い値は雑音として捨てる（HC-SR04 は 2cm から）
const float MAX_SONAR_CM   = 100.0; // 【手引き】

// --- 判定と時間 ---
const uint8_t BOUNDARY_CONFIRM = 2;   // 【資料】縁は2回連続の黒
const uint8_t CIRCLE_CONFIRM   = 3;   // 【資料】円は3回連続の黒
const uint8_t SIDE_CONFIRM     = 2;   // 【仮】横の距離が続けてこの回数近ければ缶
const unsigned long STOP_MS          = 2200;  // 【資料】停止とLED・ブザー（規定2秒以上）
const unsigned long STOP_SETTLE_MS   = 200;   // 【仮】ブレーキから止まるまでの余裕（STOP_MS はこのあとから数える）
const unsigned long APPROACH_TIMEOUT_MS = 4000;  // 【資料】接近4秒
const unsigned long SONAR_TIMEOUT_US = 9000;  // 【2026.12.16 実測】Echo の遅れ約2240us + 100cm
const unsigned long PING_GAP_MS      = 60;    // 【仮】測る間隔。反射なしのとき Echo が約47ms High のまま（実測）
const unsigned long AIM_PING_MS      = 600;   // 【仮】首振りで1つの向きを測り直す上限
const unsigned long PHOTO_MS         = 3;     // 【仮】フォトセンサを読む周期
const unsigned long SETTLE_MS        = 80;    // 【仮】止まってから次の動きまで
const unsigned long TURN_TIMEOUT_MS  = 3000;  // 【仮】
const unsigned long DRIVE_TIMEOUT_MS = 5000;  // 【仮】
const unsigned long START_DELAY_MS   = 1000;  // 【仮】
const unsigned long PRINT_MS         = 100;
const float TURN_TOL_DEG  = 2.0;   // 【仮】
const float TURN_SLOW_DEG = 25.0;  // 【仮】

// --- サーボ（robot_main Rev.0.10 と同じ実測値）---
const int SERVO_MIN_F = 20, SERVO_MAX_F = 180;  // 【2026.12.16 実測】前の首は正面±80°
const int SERVO_CENTER_F = 100;   // 【2026.12.16 実測】前の首の正面
const int SERVO_CENTER_B = 82;    // 【2026.12.16 実測】後ろの首の正面
const int SERVO_DIR_F = +1;       // 【2026.12.16 実測】+ で上から見て時計回り（右）
const int HEAD_SIDE   = -80;      // 外周を走るときの首の向き（左＝外側）。±80° より外は基板に当たるおそれ
const int AIM_HALF    = 30;       // 【仮】向き直しの首振り ±30°
const int AIM_STEP    = 10;       // 【仮】
const unsigned long SERVO_MS_PER_DEG = 2;  // 【SG90仕様 0.1s/60°】に余裕をみた値

const int PHOTO_BLACK = HIGH;     // 【sketch2のコメント】黒で HIGH

//------------------------------------------------------------------
//  変数
//------------------------------------------------------------------
Servo servoF, servoB;
float px = 90, py = 45, ph = 90;   // 推定位置（ログ用だけ。動きの判断には使わない）
float odoDist = 0;                 // 走った道のり（cm、前後とも足す）
float vEffL = 0, vEffR = 0;
int cmdL = 0, cmdR = 0, curL = 0, curR = 0;
unsigned long brakeUntilL = 0, brakeUntilR = 0, lastMotorMs = 0, lastOdoMs = 0;
unsigned long lastPhotoMs = 0, lastPingMs = 0, lastPrintMs = 0;
bool pf1, pf2, pb1, pb2;
uint8_t pfCount = 0, pbCount = 0;
int headTheta = 0;                 // 前の首の向き（正面からの角度）
unsigned long headReadyAt = 0;

// 動き（旋回・直進）
enum { MV_IDLE, MV_TURN, MV_DRIVE, MV_SETTLE };
uint8_t mv = MV_IDLE;
float mvTargetH = 0, mvDist = 0, mvStartOdo = 0;
int mvDir = 1, mvPwm = 0;
unsigned long mvStartMs = 0, mvSettleUntil = 0;

// 状態
enum { S_WAIT, S_GO, S_CRUISE, S_ADVANCE, S_FACE, S_AIM, S_AIM_TURN, S_APPROACH,
       S_COMPLETE, S_BACK, S_BACK_TURN };
uint8_t st = S_WAIT;
unsigned long stEnter = 0;
bool entry = true;
bool serialStarted = false;

float cruiseH = 0;          // 缶を見つけたときの外周の向き（もとに戻る向き）
float cruiseStartOdo = 0;   // 外周に戻ったときの道のり（IGNORE_CM を数える）
uint8_t sideHits = 0;
float lastD = -1;           // 前の距離センサの直前の有効な値
float lastSide = -9;        // 【Rev.0.2】外周を走るときの横の距離の最後の値（ログ用。-1 測定中、-2 応答なし）
float apStartOdo = 0;       // 寄り始めたときの道のり
bool fromGo = false;        // スタート直後の直進から完了・縁に来たか
bool cornerAfter = false;   // 下がったあと右へ 90°（角）か、もとの向きへ戻るか
float backCm = 0;
int aimIdx = 0, aimN = 0, aimBest = 0;
bool aimFound = false;
float aimBestD = 999;
unsigned long aimPingStart = 0;
int nDone = 0;

//==================================================================
//  小道具
//==================================================================
float wrap180(float a) { while (a > 180) a -= 360; while (a <= -180) a += 360; return a; }
float wrap360(float a) { while (a >= 360) a -= 360; while (a < 0) a += 360; return a; }
bool timeUp(unsigned long now, unsigned long t) { return (long)(now - t) >= 0; }

//==================================================================
//  モータ（robot_main Rev.0.10 と同じ。配布 sketch5 の IN1/IN2 の組み合わせ）
//==================================================================
void writeOneMotor(uint8_t pwmPin, uint8_t in1, uint8_t in2, bool invert, int val) {
  if (val == 0) { digitalWrite(in1, HIGH); digitalWrite(in2, HIGH); analogWrite(pwmPin, 0); return; }  // ブレーキ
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
float lagSpeed(float eff, float tgt, float dt) {
  if (tgt == 0) return 0;
  if (eff != 0 && ((eff > 0) != (tgt > 0))) eff = 0;
  if (fabs(tgt) <= fabs(eff)) return tgt;
  float k = dt / MOTOR_LAG_S;
  if (k > 1) k = 1;
  return eff + (tgt - eff) * k;
}
void integrateOdometry(unsigned long now) {
  float dt = (now - lastOdoMs) / 1000.0;
  lastOdoMs = now;
  if (dt <= 0) return;
  vEffL = lagSpeed(vEffL, (curL >= 0 ? 1 : -1) * speedOf(curL), dt);
  vEffR = lagSpeed(vEffR, (curR >= 0 ? 1 : -1) * speedOf(curR), dt);
  float v = (vEffL + vEffR) / 2;
  float w = (vEffL - vEffR) / TRACK_CM * RAD_TO_DEG;   // 左が速いと時計回り
  float hm = (ph + w * dt / 2) * DEG_TO_RAD;
  px += v * dt * sin(hm);
  py -= v * dt * cos(hm);
  ph = wrap360(ph + w * dt);
  odoDist += fabs(v) * dt;
}
int stepToward(int cur, int tgt, unsigned long &brakeUntil, unsigned long now) {
  if (tgt == 0) { if (cur != 0) brakeUntil = now + REVERSE_BRAKE_MS; return 0; }
  if (cur != 0 && ((cur > 0) != (tgt > 0))) { brakeUntil = now + REVERSE_BRAKE_MS; return 0; }  // 向きが変わる: ブレーキ50ms
  if (!timeUp(now, brakeUntil)) return 0;
  int a = abs(cur), t = abs(tgt), s = (tgt > 0) ? 1 : -1;
  if (a < PWM_MIN) a = min(t, PWM_MIN);
  else if (t > a) a = min(t, a + PWM_RAMP);
  else a = max(t, a - PWM_RAMP);
  return s * a;
}
void setMotors(int l, int r) { cmdL = constrain(l, -PWM_MAX, PWM_MAX); cmdR = constrain(r, -PWM_MAX, PWM_MAX); }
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

//==================================================================
//  センサ
//==================================================================
void readPhotos(unsigned long now) {
  if (now - lastPhotoMs < PHOTO_MS) return;
  lastPhotoMs = now;
  pf1 = digitalRead(PF1_pin) == PHOTO_BLACK;
  pf2 = digitalRead(PF2_pin) == PHOTO_BLACK;
  pb1 = digitalRead(PB1_pin) == PHOTO_BLACK;
  pb2 = digitalRead(PB2_pin) == PHOTO_BLACK;
  pfCount = (pf1 || pf2) ? (pfCount < 250 ? pfCount + 1 : 250) : 0;
  pbCount = (pb1 || pb2) ? (pbCount < 250 ? pbCount + 1 : 250) : 0;
}

// 前の距離を1回測る（cm）。robot_main Rev.0.10 と同じ。
//   反射なし・100cm超は 0、前の測定中は -1、応答なし・2cm 未満の雑音は -2
float ping() {
  if (digitalRead(Echo_F) == HIGH) { lastPingMs = millis(); return -1; }
  digitalWrite(Trig_F, LOW);  delayMicroseconds(2);
  digitalWrite(Trig_F, HIGH); delayMicroseconds(10);
  digitalWrite(Trig_F, LOW);
  unsigned long t = pulseIn(Echo_F, HIGH, SONAR_TIMEOUT_US);
  lastPingMs = millis();
  if (t == 0) return (digitalRead(Echo_F) == HIGH) ? 0 : -2;
  float d = t / 58.5;
  if (d < SONAR_MIN_CM) return -2;
  return (d > MAX_SONAR_CM) ? 0 : d;
}
bool pingDue(unsigned long now) { return now - lastPingMs >= PING_GAP_MS; }

// 前の首の向き（正面からの角度、+ が右）。動き終わるまでの時間を headReadyAt に入れる
void headTo(int theta, unsigned long now) {
  int a = constrain(SERVO_CENTER_F + SERVO_DIR_F * theta, SERVO_MIN_F, SERVO_MAX_F);
  servoF.write(a);
  headReadyAt = now + (unsigned long)abs(theta - headTheta) * SERVO_MS_PER_DEG + 60;
  headTheta = theta;
}
bool headReady(unsigned long now) { return timeUp(now, headReadyAt); }

//==================================================================
//  動き（旋回と直進。角度と距離は推定値で見る）
//==================================================================
void turnTo(float h, unsigned long now) { mvTargetH = wrap360(h); mv = MV_TURN; mvStartMs = now; }
void driveCm(float cm, int dir, int pwm, unsigned long now) {
  mvDist = cm; mvStartOdo = odoDist; mvDir = dir; mvPwm = pwm; mv = MV_DRIVE; mvStartMs = now;
}
bool motionDone() { return mv == MV_IDLE; }
void motionFinish(unsigned long now) { stopMotors(now); mv = MV_SETTLE; mvSettleUntil = now + SETTLE_MS; }
void updateMotion(unsigned long now) {
  switch (mv) {
    case MV_TURN: {
      float e = wrap180(mvTargetH - ph);
      if (fabs(e) <= TURN_TOL_DEG || now - mvStartMs > TURN_TIMEOUT_MS) { motionFinish(now); break; }
      int p = fabs(e) > TURN_SLOW_DEG ? PWM_TURN : PWM_TURN_SLOW;
      if (e > 0) setMotors(p, -p); else setMotors(-p, p);   // e>0 は時計回り（右）
      break;
    }
    case MV_DRIVE: {
      float rem = mvDist - (odoDist - mvStartOdo);
      if (rem <= 0.3 || now - mvStartMs > DRIVE_TIMEOUT_MS) { motionFinish(now); break; }
      setMotors(mvDir * mvPwm, mvDir * mvPwm);
      break;
    }
    case MV_SETTLE:
      if (timeUp(now, mvSettleUntil)) mv = MV_IDLE;
      break;
  }
}

//==================================================================
//  状態
//==================================================================
void setState(uint8_t s, unsigned long now) {
  st = s; stEnter = now; entry = true;
  static const char* const names[] = {"WAIT", "GO", "CRUISE", "ADVANCE", "FACE", "AIM", "AIM_TURN",
                                      "APPROACH", "COMPLETE", "BACK", "BACK_TURN"};
  Serial.print(F("# ")); Serial.print(now); Serial.print(F(" -> ")); Serial.print(names[s]);
  Serial.print(F(" pose=")); Serial.print(px, 1); Serial.print(','); Serial.print(py, 1);
  Serial.print(','); Serial.println(ph, 0);
}

// 下がってから、角なら右へ 90°、そうでなければ外周の向きへ戻る
void startBack(float cm, bool corner, unsigned long now) {
  backCm = cm; cornerAfter = corner;
  setState(S_BACK, now);
}

// 外周を走り出す（首を左へ）
void startCruise(unsigned long now) {
  cruiseStartOdo = odoDist;
  sideHits = 0;
  setState(S_CRUISE, now);
}

void updateMission(unsigned long now) {
  bool e = entry;
  entry = false;
  switch (st) {
    case S_WAIT:
      if (START_BY_SERIAL && !serialStarted) {
        while (Serial.available()) {
          if (Serial.read() == 's') { serialStarted = true; stEnter = now; Serial.print(F("# start by serial at ")); Serial.println(now); }
        }
        break;
      }
      if (now - stEnter >= START_DELAY_MS) { fromGo = true; setState(S_GO, now); }
      break;

    case S_GO:          // スタート直後: 首を正面にしてまっすぐ進む
    case S_APPROACH: {  // 缶に寄る
      if (e) {
        headTo(0, now);
        lastD = -1;
        apStartOdo = odoDist;
        if (st == S_GO) setMotors(PWM_GO, PWM_GO); else setMotors(PWM_APPROACH, PWM_APPROACH);
      }
      // 前が黒: 直前の距離が近ければ缶の円（完了）、そうでなければ縁
      if (pfCount >= BOUNDARY_CONFIRM) {
        bool isCan = (lastD > 0 && lastD <= DONE_CM);
        if (isCan && pfCount < CIRCLE_CONFIRM) break;   // 円は3回連続の黒で確かめる
        stopMotors(now);
        Serial.print(F("# black P:")); Serial.print(pf1); Serial.print(pf2);
        Serial.print(F(" lastD=")); Serial.print(lastD, 1);
        Serial.println(isCan ? F(" -> can") : F(" -> edge"));
        if (isCan) { setState(S_COMPLETE, now); break; }
        if (st == S_GO) startBack(CORNER_BACK_CM, true, now);                // 縁: 下がって右へ
        else startBack(odoDist - apStartOdo, false, now);                     // 缶を外した: 寄った分戻る
        break;
      }
      if (st == S_APPROACH && now - stEnter > APPROACH_TIMEOUT_MS) {
        stopMotors(now);
        Serial.println(F("# approach timeout"));
        startBack(odoDist - apStartOdo, false, now);
        break;
      }
      if (headReady(now) && pingDue(now)) {
        float d = ping();
        if (d > 0) lastD = d;
      }
      break;
    }

    case S_CRUISE:      // 外周を走る。首は左（外側）
      if (e) { headTo(HEAD_SIDE, now); setMotors(PWM_CRUISE, PWM_CRUISE); }
      if (pfCount >= BOUNDARY_CONFIRM) {          // 前が黒 = 角に来た
        stopMotors(now);
        Serial.print(F("# corner P:")); Serial.print(pf1); Serial.println(pf2);
        fromGo = false;
        startBack(CORNER_BACK_CM, true, now);
        break;
      }
      if (headReady(now) && pingDue(now)) {
        float d = ping();
        lastSide = d;                              // 【Rev.0.2】ログ用
        if (d < 0) break;                          // 測定中・応答なしは数えない
        if (d > 0 && d <= SIDE_CAN_CM) sideHits++; else sideHits = 0;
        if (sideHits >= SIDE_CONFIRM && odoDist - cruiseStartOdo >= IGNORE_CM) {
          Serial.print(F("# side can d=")); Serial.println(d, 1);
          cruiseH = ph;
          setState(S_ADVANCE, now);
        }
      }
      break;

    case S_ADVANCE:     // 缶の横まで少し進む
      if (e) driveCm(ADVANCE_CM, +1, PWM_CRUISE, now);
      if (pfCount >= BOUNDARY_CONFIRM) {          // 進む途中で角に来た
        stopMotors(now); mv = MV_IDLE;
        Serial.println(F("# corner while advance"));
        startBack(CORNER_BACK_CM, true, now);
        break;
      }
      if (motionDone()) setState(S_FACE, now);
      break;

    case S_FACE:        // 左へ 90°（缶のほうを向く）
      if (e) { turnTo(cruiseH - 90, now); headTo(-AIM_HALF, now); }
      if (motionDone()) setState(S_AIM, now);
      break;

    case S_AIM:         // 首を ±30° 振って、いちばん近い向きを探す
      if (e) {
        aimN = 2 * AIM_HALF / AIM_STEP + 1;
        aimIdx = 0; aimBest = 0; aimBestD = 999; aimFound = false;
        headTo(-AIM_HALF, now);
        aimPingStart = 0;
      }
      if (!headReady(now) || !pingDue(now)) break;
      {
        if (aimPingStart == 0) aimPingStart = now;
        float d = ping();
        if (d < 0 && now - aimPingStart < AIM_PING_MS) break;   // 応答するまで測り直す
        int th = -AIM_HALF + aimIdx * AIM_STEP;
        Serial.print(F("# aim ")); Serial.print(th); Serial.print(':'); Serial.println(d, 1);
        if (d > 0 && d <= AIM_MAX_CM && d < aimBestD) { aimBestD = d; aimBest = th; aimFound = true; }
        aimIdx++;
        aimPingStart = 0;
        if (aimIdx < aimN) { headTo(-AIM_HALF + aimIdx * AIM_STEP, now); break; }
        headTo(0, now);
        if (!aimFound) {                                         // 何もなかった: もとの向きに戻って続ける
          Serial.println(F("# aim none"));
          startBack(0, false, now);
        } else {
          Serial.print(F("# aim best ")); Serial.print(aimBest); Serial.print(':'); Serial.println(aimBestD, 1);
          setState(S_AIM_TURN, now);
        }
      }
      break;

    case S_AIM_TURN:    // いちばん近い向きへ向き直す
      if (e) turnTo(ph + aimBest, now);
      if (motionDone() && headReady(now)) { fromGo = false; setState(S_APPROACH, now); }
      break;

    case S_COMPLETE:    // 止まって LED とブザー
      if (e) { stopMotors(now); digitalWrite(ALARM_pin, HIGH); nDone++; Serial.print(F("# complete n=")); Serial.println(nDone); }
      if (now - stEnter >= STOP_SETTLE_MS + STOP_MS) {
        digitalWrite(ALARM_pin, LOW);
        if (fromGo) startBack(CORNER_BACK_CM, true, now);   // スタート直後の缶: 縁と同じに下がって右へ
        else startBack(odoDist - apStartOdo, false, now);    // 寄った分だけ下がる
      }
      break;

    case S_BACK:        // 下がる。後ろのフォトセンサが黒なら止める
      if (e) {
        if (backCm < 0.5) { setState(S_BACK_TURN, now); break; }
        driveCm(backCm, -1, PWM_BACK, now);
      }
      if (mv == MV_DRIVE && pbCount >= BOUNDARY_CONFIRM) {
        Serial.println(F("# back blocked"));
        motionFinish(now);
      }
      if (motionDone()) setState(S_BACK_TURN, now);
      break;

    case S_BACK_TURN:   // 角なら右へ 90°、そうでなければ外周の向きへ戻る
      if (e) {
        if (cornerAfter) { cruiseH = ph + 90; }
        turnTo(cruiseH, now);
        headTo(HEAD_SIDE, now);
      }
      if (motionDone()) startCruise(now);
      break;
  }
}

//==================================================================
void setup() {
  Serial.begin(115200);
  pinMode(M1_PWM, OUTPUT); pinMode(M1_IN1, OUTPUT); pinMode(M1_IN2, OUTPUT);
  pinMode(M2_PWM, OUTPUT); pinMode(M2_IN1, OUTPUT); pinMode(M2_IN2, OUTPUT);
  writeMotors();                 // ブレーキ
  pinMode(Trig_F, OUTPUT); digitalWrite(Trig_F, LOW);
  pinMode(Trig_B, OUTPUT); digitalWrite(Trig_B, LOW);
  pinMode(Echo_F, INPUT);
  pinMode(PF1_pin, INPUT); pinMode(PF2_pin, INPUT);
  pinMode(PB1_pin, INPUT); pinMode(PB2_pin, INPUT);
  pinMode(ALARM_pin, OUTPUT); digitalWrite(ALARM_pin, LOW);

  // サーボは1個ずつ正面へ（2個同時に動かすと5Vが下がるおそれ）
  servoF.attach(SERVO_F_pin, 800, 2200);   // パルス幅は sketch6 Rev.4 と同じ
  servoF.write(SERVO_CENTER_F);
  delay(400);
  servoB.attach(SERVO_B_pin, 800, 2200);
  servoB.write(SERVO_CENTER_B);
  delay(400);
  servoB.detach();               // 後ろの首は使わない（信号を止めて電流を減らす）

  Serial.println(F("robot_simple Rev.0.2 start"));
  if (START_BY_SERIAL) Serial.println(F("# send 's' to start (START_BY_SERIAL)"));
  unsigned long now = millis();
  lastOdoMs = lastMotorMs = now;
  setState(S_WAIT, now);
}

void loop() {
  unsigned long now = millis();
  readPhotos(now);
  updateMission(now);
  updateMotion(now);
  updateMotors(now);
  if (now - lastPrintMs >= PRINT_MS) {
    lastPrintMs = now;
    Serial.print(now); Serial.print(' ');
    Serial.print(st); Serial.print(' ');
    Serial.print(px, 0); Serial.print(','); Serial.print(py, 0); Serial.print(','); Serial.print(ph, 0);
    Serial.print(F(" P:")); Serial.print(pf1); Serial.print(pf2); Serial.print(pb1); Serial.print(pb2);
    Serial.print(F(" L:")); Serial.print(curL); Serial.print(F(" R:")); Serial.print(curR);
    Serial.print(F(" h:")); Serial.print(headTheta);
    Serial.print(F(" d:")); Serial.print(lastD, 1);
    Serial.print(F(" s:")); Serial.println(lastSide, 1);   // 【Rev.0.2】
  }
}
