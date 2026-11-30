/* ══════════════════════════════════════════════════════════════
   SRC LANDER PROJECT · 달 착륙선 (줄 하강 미션) · Arduino Nano
   PUMPKIN IDEA FACTORY MAKERSPACE · 생성 2026-11-30
   ──────────────────────────────────────────────────────────────
   이 코드가 하는 일
     1) 초음파(HC-SR04)로 바닥까지 거리(고도)를 잰다        ← 항법 N
     2) 줄에 매달려 내려오는 속도를 계산한다                ← 항법 N
     3) 고도가 LAND_DISTANCE_CM 이하가 되면 다리 4개를 편다  ← 제어 C
     4) 바닥에 닿아 멈추면 "착지(LANDED)" 를 알린다
     5) 다시 들어 올리면(RESET_DISTANCE_CM 초과) 다리를 접는다
   시리얼 출력 (115200)
     · $T,...  = 관제소로 가는 텔레메트리 (0.1초마다)
     · $EV,... = 사건 (DESC 하강 시작 · DEP 다리 전개 · LEGS_LOCKED · TD 착지 · SAFE · RESET)
     · 한글 줄 = 사람이 읽는 상태 (SHOW_TEXT 로 끄고 켬)
   배선 : 서보 D3 · D5 · D6 · D11  /  TRIG D9  /  ECHO D10
          Nano D1(TX) → 10kΩ → ● → 20kΩ → GND,   ● → ESP32-CAM GPIO3(U0R)
   ※ 업로드할 때는 ESP32-CAM 으로 가는 선(D1)을 잠깐 뽑는다.
   ══════════════════════════════════════════════════════════════ */
#include <Servo.h>

// ── 핀 설정 ──────────────────────────────
const int TRIG_PIN    = 9;
const int ECHO_PIN    = 10;
const int SERVO_PIN_1 = 3;
const int SERVO_PIN_2 = 5;
const int SERVO_PIN_3 = 6;
const int SERVO_PIN_4 = 11;

// ── 파라미터 (코드 생성기에서 바꾼 값) ───
const float LAND_DISTANCE_CM  = 20.0;   // 이 고도 이하 → 다리 전개
const float RESET_DISTANCE_CM = 50.0;  // 이 고도 초과 → 다리 접기 (다시 들어 올렸을 때)
const float TOUCH_CM          = 10.0;  // 이보다 가깝고 멈춰 있으면 착지
const int   ANGLE_CLOSE       = 0;     // 접힘 각도
const int   ANGLE_OPEN        = 180;    // 전개 각도
const int   DEPLOY_STEP_MS    = 5;     // 1° 움직일 때마다 기다리는 시간
// 예상 전개 시간: 180deg x 5ms = 900ms

// ── 초음파 · 시리얼 ──────────────────────
const float MAX_DIST_CM = 250.0;                           // 이 거리까지 측정
const unsigned long ECHO_TIMEOUT = MAX_DIST_CM * 58 + 500;    // µs (왕복 시간)
const unsigned long MEASURE_INTERVAL = 50;   // 초음파 측정 주기 (ms)
const unsigned long TEL_INTERVAL     = 100;  // $T 텔레메트리 주기 (ms)
const unsigned long TEXT_INTERVAL    = 500;  // 한글 상태 줄 주기 (ms)
const bool SHOW_TEXT = true;              // 시리얼 모니터에 한글 상태 보이기

// ── 착륙선 상태 ──────────────────────────
enum State { READY, DESCENT, DEPLOYING, LEGS_DOWN, LANDED };
const char *STATE_NAME[] = {"READY", "DESCENT", "DEPLOYING", "LEGS_DOWN", "LANDED"};
State state = READY;

// ── 변수 ─────────────────────────────────
Servo leg1, leg2, leg3, leg4;
int legAngle = ANGLE_CLOSE;
bool servoOn = false, safeSent = false;
unsigned long lastMeasure = 0, lastTel = 0, lastText = 0, stateTime = 0, lastValidTime = 0;
float dist = -1;          // 고도 (cm)
float speedMps = 0;       // 하강 속도 (m/s, 내려가면 +)
int downCount = 0, stillCount = 0;
unsigned long okCount = 0, failCount = 0;

// ── 상태 바꾸기 · 사건 알리기 ────────────
void setState(State s) { state = s; stateTime = millis(); }

void ev(const char *name, long a) {
  Serial.print(F("$EV,")); Serial.print(millis()); Serial.print(','); Serial.print(name);
  if (a >= 0) { Serial.print(','); Serial.print(a); }
  Serial.println();
}
void ev(const char *name) { ev(name, -1); }

// ── 초기화 ───────────────────────────────
void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
  attachLegs();                              // 다리를 접힘 각도로 하나씩 연결

  Serial.println(F("=== SRC LANDER PROJECT : 달 착륙선 ==="));
  Serial.print(F("다리 전개 ")); Serial.print(LAND_DISTANCE_CM, 0);
  Serial.print(F(" cm 이하 / 접기 ")); Serial.print(RESET_DISTANCE_CM, 0);
  Serial.print(F(" cm 초과 / 착지 ")); Serial.print(TOUCH_CM, 0); Serial.println(F(" cm 이하"));
  delay(300);
  sensorSelfTest();
  ev("BOOT");
  setState(READY);
}

// ── 메인 루프 ────────────────────────────
void loop() {
  if (millis() - lastMeasure >= MEASURE_INTERVAL) {
    lastMeasure = millis();
    if (measure()) decide();                 // 고도를 재고 → 할 일을 정한다
  }
  if (millis() - lastTel >= TEL_INTERVAL) sendTel();
  if (SHOW_TEXT && millis() - lastText >= TEXT_INTERVAL) printText();
}

// ── 판단 (상태 바꾸기) ───────────────────
void decide() {
  if (state == READY) {                      // 매달려 대기 → 내려가기 시작했나?
    if (speedMps > 0.04) { if (++downCount >= 3) { setState(DESCENT); ev("DESC", (long)dist); } }
    else downCount = 0;
  }
  if (state == READY || state == DESCENT) {  // 다리 펼 높이가 됐나?
    if (dist <= LAND_DISTANCE_CM) deployLegs();
  }
  else if (state == LEGS_DOWN) {             // 바닥에 닿아 멈췄나?
    if (dist <= TOUCH_CM && fabs(speedMps) < 0.03) {
      if (++stillCount >= 6) { setState(LANDED); ev("TD", (long)dist); }
    } else stillCount = 0;
    if (dist > RESET_DISTANCE_CM) resetLegs();
  }
  else if (state == LANDED) {
    if (!safeSent && millis() - stateTime > 3000) {   // 착지 3초 뒤 : 서보 신호 끊기 (떨림·전류 0)
      safeSent = true; ev("SAFE"); detachLegs();
    }
    if (dist > RESET_DISTANCE_CM) resetLegs();
  }
}

// ── 다리 동작 ────────────────────────────
void deployLegs() {
  ev("DEP", (long)dist);
  setState(DEPLOYING);
  if (!servoOn) attachLegs();
  sweepLegs(ANGLE_CLOSE, ANGLE_OPEN, DEPLOY_STEP_MS);
  setState(LEGS_DOWN);
  ev("LEGS_LOCKED", (long)dist);
  stillCount = 0;
  if (SHOW_TEXT) Serial.println(F(">>> 다리 전개 완료"));
}

void resetLegs() {
  ev("RESET", (long)dist);
  if (!servoOn) attachLegs();
  sweepLegs(legAngle, ANGLE_CLOSE, 2);
  setState(READY);
  safeSent = false; downCount = 0; stillCount = 0;
  if (SHOW_TEXT) Serial.println(F("<<< 다리 접음 - 다시 하강 준비"));
}

void attachLegs() {                          // 각도를 먼저 정하고 하나씩 연결 → 4개가 한꺼번에 튀지 않음
  Servo *legs[4] = {&leg1, &leg2, &leg3, &leg4};
  const int pins[4] = {SERVO_PIN_1, SERVO_PIN_2, SERVO_PIN_3, SERVO_PIN_4};
  for (int i = 0; i < 4; i++) { legs[i]->write(legAngle); legs[i]->attach(pins[i]); delay(150); }
  servoOn = true;
}

void detachLegs() {
  leg1.detach(); leg2.detach(); leg3.detach(); leg4.detach();
  servoOn = false;
}

void setAllLegs(int angle) {
  legAngle = angle;
  leg1.write(angle);
  leg2.write(angle);
  leg3.write(angle);
  leg4.write(angle);
}

void sweepLegs(int from, int to, int stepMs) {   // 다리를 1°씩 천천히 움직인다
  int step = (from < to) ? 1 : -1;
  for (int a = from; a != to + step; a += step) {
    setAllLegs(a);
    delay(stepMs);
    if (millis() - lastMeasure >= MEASURE_INTERVAL) { lastMeasure = millis(); measure(); }  // 움직이는 동안에도 고도 측정
    if (millis() - lastTel >= TEL_INTERVAL) sendTel();                                      // 관제소에 계속 보고
  }
}

// ── 항법 : 고도와 속도 ───────────────────
bool measure() {
  float d = getDistance();
  if (d < 0) { failCount++; return false; }
  okCount++;
  unsigned long now = millis();
  if (dist > 0 && lastValidTime > 0) {
    float dt = (now - lastValidTime) / 1000.0;
    if (dt > 0.01 && dt < 1.0) {
      float raw = (dist - d) / 100.0 / dt;          // 내려가면 + (m/s)
      speedMps = 0.7 * speedMps + 0.3 * raw;        // 흔들림을 줄이는 평균
    }
  }
  dist = d; lastValidTime = now;
  return true;
}

float getDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long t = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT);
  if (t == 0) return -1.0;
  float d = (t * 0.0343) / 2.0;
  if (d < 2 || d > MAX_DIST_CM) return -1.0;   // 사양 밖 값은 실패로 처리
  return d;
}

// ── 보고 (텔레메트리) ───────────────────
void sendTel() {   // $T,시간,상태,고도cm,속도m/s,Nano5V(mV),배터리(0),서보(0),다리각도
  lastTel = millis();
  Serial.print(F("$T,")); Serial.print(millis());
  Serial.print(','); Serial.print(STATE_NAME[state]);
  Serial.print(','); Serial.print(dist, 1);
  Serial.print(','); Serial.print(speedMps, 2);
  Serial.print(','); Serial.print(readVcc());
  Serial.print(F(",0,0,")); Serial.println(legAngle);
}

void printText() {
  lastText = millis();
  Serial.print(F("고도 "));
  if (dist < 0) Serial.print(F("---")); else Serial.print(dist, 1);
  Serial.print(F(" cm | 속도 ")); Serial.print(speedMps, 2);
  Serial.print(F(" m/s | ")); Serial.print(STATE_NAME[state]);
  Serial.print(F(" | 다리 ")); Serial.print(legAngle);
  Serial.print(F("도 | 측정 성공 ")); Serial.print(okCount);
  Serial.print(F(" / 실패 ")); Serial.println(failCount);
  okCount = 0; failCount = 0;
}

long readVcc() {                             // Nano 5V 레일 전압 (서보가 움직일 때 떨어지는지 확인)
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  delayMicroseconds(300);
  ADCSRA |= _BV(ADSC); while (bit_is_set(ADCSRA, ADSC));
  long r = ADC;
  return r ? 1125300L / r : 0;
}

// ── 부팅 시 초음파 자가진단 (10회 측정) ──
void sensorSelfTest() {
  Serial.println(F("[점검] 초음파 10회 측정..."));
  int ok = 0; float sum = 0, mn = 9999, mx = 0;
  for (int i = 0; i < 10; i++) {
    float d = getDistance();
    Serial.print(F("  ")); Serial.print(i + 1); Serial.print(F(": "));
    if (d < 0) Serial.println(F("무반향"));
    else {
      Serial.print(d, 1); Serial.println(F(" cm"));
      ok++; sum += d; if (d < mn) mn = d; if (d > mx) mx = d;
    }
    delay(60);
  }
  if (ok == 0) {
    Serial.println(F("[점검] 실패 - 한 번도 응답 없음"));
    Serial.println(F("  - VCC 5V, GND 연결 확인"));
    Serial.println(F("  - TRIG/ECHO 핀이 바뀌지 않았는지 확인"));
    Serial.println(F("  - 센서 앞 30cm~2m 에 평평한 물체를 두고 다시 리셋"));
  } else {
    Serial.print(F("[점검] 성공 ")); Serial.print(ok); Serial.print(F("/10  평균 "));
    Serial.print(sum / ok, 1); Serial.print(F(" cm  흔들림 "));
    Serial.print(mx - mn, 1); Serial.println(F(" cm"));
    if (ok < 8)      Serial.println(F("  ! 실패가 잦음 - 각도·거리·배선 접촉 확인"));
    if (mx - mn > 5) Serial.println(F("  ! 값이 흔들림 - 센서 고정, 서보 전원 노이즈 확인"));
    if (ok >= 8 && mx - mn <= 5) Serial.println(F("  센서 정상"));
  }
  Serial.println(F("------------------------------------"));
}