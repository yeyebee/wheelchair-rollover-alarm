/*
 * ============================================================
 *  휠체어 전도 경보 장치 펌웨어
 *  Arduino Nano + MPU6050 + 조도센서 + NeoPixel×14 + 부저 + SOS 버튼
 * ============================================================
 *
 *  핀맵·임계값 : config.h  (현장 조정은 이 파일만)
 *  IMU/영점보정 : imu.h, imu.cpp (EEPROM 저장, mpu6050_test 와 호환)
 *
 *  동작 요약
 *   야간등 : 조도가 기준 이하(밤) → NeoPixel 흰색 ON, 낮 → OFF
 *   전복   : tilt ≥ 60° 가 1초 유지 → 전복.  50° 미만 1초 유지 → 복원 (히스테리시스)
 *   경보   : 전복 또는 SOS → 빨강 점멸 + 부저 beep×2 패턴. 야간등보다 우선
 *   버튼   : 경보 중 → 누르는 즉시 해제 (SOS·전복 경보 모두)
 *            경보 아님 → 짧게 누르고 떼면 SOS 경보 시작
 *                        10초 이상 누름 → beep 3회 + 파랑 점멸 → 영점 보정 → EEPROM 저장
 *                        (누르는 동안 약 0.7초마다 픽셀이 하나씩 파랗게 차오름 = 진행 표시, 14개 = 10초)
 *            경보 중에만 보정 거부 (빨강 길게 1회). 전복 상태여도 경보만 꺼져 있으면 가능
 *            → 단말기를 어느 방향으로 붙였든, 출고 직후 "전복"으로 보고 있든 영점이 잡힘
 *   복원   : 전복 경보만 자동 해제. SOS로 켠 경보는 버튼으로만 해제
 *   시리얼 : 디버그·튜닝용. 연결 안 해도 동작
 *
 *  LED 신호 요약
 *   부팅      : 빨→초→파 순서로 켜짐 + 삐 2회 (자가 점검)
 *   센서 없음 : 빨강 빠른 점멸 (2초마다 재시도)
 *   보정값    : 초록 1회 = EEPROM 로드 / 노랑 1회 = 없음(자이로만 자동 보정)
 *   영점 보정 : 파랑 점멸 3회+삐 3회 → (1초 뒤) 파랑 유지 3초 → 초록 2회 성공 / 빨강 길게 실패
 * ============================================================
 */

#include <Wire.h>
#include <Adafruit_NeoPixel.h>
#include "config.h"
#include "imu.h"

Adafruit_NeoPixel strip(NEO_COUNT, PIN_NEOPIXEL, NEO_GRB + NEO_KHZ800);

// ------------------------------------------------------------
// 상태 변수
// ------------------------------------------------------------
// 전복
bool rolloverActive = false;        // 전복 조건 (히스테리시스·유지시간 적용 후)
unsigned long tiltSince = 0;

// 조도
int    lightAdc = -1;               // 필터링된 ADC (-1 = 아직 없음)
bool   isDark = false;
int8_t lightOverride = -1;          // -1 자동, 0 낮 강제, 1 밤 강제 (시리얼 'n')
unsigned long lightSince = 0;

// 경보
bool alarmActive     = false;
bool sosLatched      = false;       // 버튼으로 켠 SOS 경보
bool rolloverAcked   = false;       // 전복 경보를 버튼으로 해제함 (복원 전까지 재경보 안 함)
bool rolloverLatched = false;       // ALARM_LATCH_ROLLOVER=1 일 때 사용
bool prevRollover    = false;
unsigned long alarmStart = 0;

// 버튼
bool btnStable = false, btnLastRaw = false, btnConsumed = false;
unsigned long btnRawSince = 0, btnPressStart = 0;
enum BtnEvent { BTN_NONE, BTN_PRESS, BTN_SHORT, BTN_LONG };

// 타이머
unsigned long lastSample = 0, lastLight = 0, lastPrint = 0;

// 색상
#define C_OFF     0UL
#define C_RED     strip.Color(NEO_ALARM_BRIGHT, 0, 0)
#define C_WHITE   strip.Color(NEO_NIGHT_BRIGHT, NEO_NIGHT_BRIGHT, NEO_NIGHT_BRIGHT)
#define C_BLUE    strip.Color(0, 0, NEO_INFO_BRIGHT)
#define C_GREEN   strip.Color(0, NEO_INFO_BRIGHT, 0)
#define C_YELLOW  strip.Color(NEO_INFO_BRIGHT, NEO_INFO_BRIGHT / 2, 0)

// ------------------------------------------------------------
// 출력 기본 함수 (변화가 있을 때만 strip.show() 호출)
// ------------------------------------------------------------
void showFrame(const uint32_t *f) {
  static uint32_t last[NEO_COUNT];
  static bool init = false;
  bool same = init;
  for (uint8_t i = 0; same && i < NEO_COUNT; i++) if (f[i] != last[i]) same = false;
  if (same) return;
  init = true;
  for (uint8_t i = 0; i < NEO_COUNT; i++) { last[i] = f[i]; strip.setPixelColor(i, f[i]); }
  strip.show();
}

void fillAll(uint32_t c) {
  uint32_t f[NEO_COUNT];
  for (uint8_t i = 0; i < NEO_COUNT; i++) f[i] = c;
  showFrame(f);
}

void buzzer(bool on) {
  static bool last = false;
  if (on == last) return;
  last = on;
#if BUZZER_PASSIVE
  if (on) tone(PIN_BUZZER, BUZZER_TONE_HZ); else noTone(PIN_BUZZER);
#else
  digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
#endif
}

// 블로킹 안내 패턴 (부팅/보정 등 짧은 구간에서만 사용)
void blinkBeep(uint8_t times, uint32_t color, uint16_t onMs, uint16_t offMs, bool sound = true) {
  for (uint8_t i = 0; i < times; i++) {
    fillAll(color); if (sound) buzzer(true);  delay(onMs);
    fillAll(C_OFF); buzzer(false);            delay(offMs);
  }
}

// 블로킹 구간 뒤 타이머 재동기화 (now - last 가 unsigned 언더플로로 폭주하는 것 방지)
void resyncTimers() { lastSample = lastLight = lastPrint = millis(); }

// ------------------------------------------------------------
// 버튼: 디바운스 + 누름/짧게/길게 구분
//   BTN_PRESS : 누른 순간 (디바운스 직후) 1회
//   BTN_SHORT : 길게 누름 판정 전에 뗐을 때 (뗄 때 발생)
//   BTN_LONG  : BTN_LONG_PRESS_MS 이상 누른 순간 1회
//   btnConsume(): 이번 누름을 소비 → 이후 SHORT/LONG 발생 안 함
//                 (경보 해제에 쓴 누름이 계속 눌려 있어도 보정으로 이어지지 않게)
// ------------------------------------------------------------
BtnEvent pollButton(unsigned long now) {
  bool raw = (digitalRead(PIN_BUTTON) == LOW);
  if (raw != btnLastRaw) { btnLastRaw = raw; btnRawSince = now; }
  if (raw != btnStable && now - btnRawSince >= BTN_DEBOUNCE_MS) {
    btnStable = raw;
    if (btnStable) { btnPressStart = now; btnConsumed = false; return BTN_PRESS; }
    else if (!btnConsumed) return BTN_SHORT;
  }
  if (btnStable && !btnConsumed && now - btnPressStart >= BTN_LONG_PRESS_MS) {
    btnConsumed = true;
    return BTN_LONG;
  }
  return BTN_NONE;
}

void btnConsume() { btnConsumed = true; }

// 현재 누르고 있는 시간(ms). 소비된 누름이면 0
unsigned long btnHeldMs(unsigned long now) {
  return (btnStable && !btnConsumed) ? (now - btnPressStart) : 0;
}

// ------------------------------------------------------------
// 전복 판정: 60° 이상 1초 → 전복, 50° 미만 1초 → 복원
// ------------------------------------------------------------
void updateRollover(unsigned long now) {
  bool cond = rolloverActive ? (imu.tilt < TILT_RESTORE_DEG) : (imu.tilt >= TILT_ROLL_DEG);
  if (!cond) { tiltSince = 0; return; }
  if (tiltSince == 0) tiltSince = now;
  if (now - tiltSince >= ROLL_HOLD_MS) {
    rolloverActive = !rolloverActive;
    tiltSince = 0;
    Serial.println(rolloverActive ? F("## 전복 감지") : F("## 자세 복원"));
  }
}

// ------------------------------------------------------------
// 조도: 히스테리시스 + 유지시간
// ------------------------------------------------------------
void updateLight(unsigned long now) {
  int v = analogRead(PIN_LIGHT);
#if LIGHT_INVERT
  v = 1023 - v;
#endif
  lightAdc = (lightAdc < 0) ? v : (lightAdc * 7 + v) / 8;   // 1차 IIR

  if (lightOverride >= 0) { isDark = (lightOverride == 1); lightSince = 0; return; }

  bool wantDark = isDark ? (lightAdc < LIGHT_BRIGHT_ADC) : (lightAdc <= LIGHT_DARK_ADC);
  if (wantDark == isDark) { lightSince = 0; return; }
  if (lightSince == 0) lightSince = now;
  if (now - lightSince >= LIGHT_DWELL_MS) {
    isDark = wantDark;
    lightSince = 0;
    Serial.println(isDark ? F("## 밤 → 야간등 ON") : F("## 낮 → 야간등 OFF"));
  }
}

// ------------------------------------------------------------
// 경보 로직
//   경보 ON  = SOS 소스 || 전복 소스   (두 소스는 독립)
//     SOS 소스  : 경보 아닐 때 버튼 짧게 → ON.  버튼으로만 OFF
//     전복 소스 : 전복 감지 → ON.  복원(50° 미만 1초) → OFF (ALARM_LATCH_ROLLOVER=0)
//                 버튼으로 해제하면 복원될 때까지 재경보 없음(acked),
//                 복원 후 다시 60° 넘으면 새 전복으로 다시 ON
//   버튼
//     경보 중   : 누르는 즉시 해제 (SOS·전복 소스 모두 끔). 그 누름은 소비됨
//     경보 아님 : 뗄 때(10초 전) SOS 경보 시작. 10초 이상 → 영점 보정
//   복원은 전복 소스만 끈다 → SOS로 켠 경보는 복원돼도 유지 (사람이 꺼야 함)
// ------------------------------------------------------------
void updateAlarm(BtnEvent ev, unsigned long now) {
  if (rolloverActive && !prevRollover)  { rolloverLatched = true;  rolloverAcked = false; }
  if (!rolloverActive && prevRollover)  { rolloverAcked = false;
#if !ALARM_LATCH_ROLLOVER
                                          rolloverLatched = false;
#endif
                                        }
  prevRollover = rolloverActive;

  if ((ev == BTN_PRESS || ev == BTN_SHORT) && alarmActive) {
    sosLatched = false; rolloverAcked = true; rolloverLatched = false;
    if (ev == BTN_PRESS) btnConsume();      // 계속 쥐고 있어도 보정으로 안 넘어감
    Serial.println(F("## 버튼: 경보 해제"));
  } else if (ev == BTN_SHORT && !alarmActive) {
    sosLatched = true;
    Serial.println(F("## 버튼: SOS 경보"));
  }

#if ALARM_LATCH_ROLLOVER
  bool rollAlarm = rolloverLatched;
#else
  bool rollAlarm = rolloverActive && !rolloverAcked;
#endif
  bool next = sosLatched || rollAlarm;
  if (next && !alarmActive)  { alarmStart = now; Serial.println(F("!!!! ALARM ON")); }
  if (!next && alarmActive)  Serial.println(F("## ALARM OFF"));
  alarmActive = next;
}

// ------------------------------------------------------------
// 출력: 우선순위  경보 > 버튼 진행표시 > 야간등
// ------------------------------------------------------------
void updateOutputs(unsigned long now) {
  digitalWrite(PIN_LED_ONBOARD, alarmActive ? HIGH : LOW);

  if (alarmActive) {
    unsigned long t = (now - alarmStart) % ALARM_PERIOD_MS;
    bool on = (t < ALARM_BEEP_MS) ||
              (t >= ALARM_BEEP_MS + ALARM_GAP_MS && t < 2 * ALARM_BEEP_MS + ALARM_GAP_MS);
    buzzer(on);
    fillAll(on ? C_RED : C_OFF);
    return;
  }
  buzzer(false);

  uint32_t base = isDark ? C_WHITE : C_OFF;
  uint32_t f[NEO_COUNT];
  unsigned long held = btnHeldMs(now);
  uint8_t n = (held > 0) ? min((unsigned long)NEO_COUNT, held / BTN_PROGRESS_STEP_MS) : 0;
  for (uint8_t i = 0; i < NEO_COUNT; i++) f[i] = (i < n) ? C_BLUE : base;
  showFrame(f);
}

// ------------------------------------------------------------
// 영점 보정 (버튼 10초 / 시리얼 'z' 공용)
//   현재 자세의 중력 방향을 기준으로 저장 → 장착 방향 무관, 전복 상태여도 가능
//   경보 중에만 거부 (버튼으로 경보를 끄면 바로 가능)
// ------------------------------------------------------------
void runZeroCalibration(const __FlashStringHelper *src) {
  Serial.print(F("## 영점 보정 요청 (")); Serial.print(src); Serial.println(')');
  if (alarmActive) {
    Serial.println(F("## 거부: 경보 중. 버튼으로 경보를 끈 뒤 다시 시도"));
    blinkBeep(1, C_RED, 600, 100);
    resyncTimers();
    return;
  }
  blinkBeep(3, C_BLUE, 100, 100);       // "손 떼고 움직이지 마세요"
  delay(1000);
  fillAll(C_BLUE);                      // 보정 중
  bool ok = imuCalibrateZero(true);
  if (ok) blinkBeep(2, C_GREEN, 120, 120);
  else    blinkBeep(1, C_RED, 800, 100);
  resyncTimers();
}

// ------------------------------------------------------------
// 시리얼 (디버그)
// ------------------------------------------------------------
void printHelp() {
  Serial.println(F("명령: z=영점 보정(저장, 장착 방향 무관)  b=가속도 바이어스 보정(칩 면 위·수평, 저장)"));
  Serial.println(F("      c=자이로만 보정(저장)  x=EEPROM 초기화  s=버튼 누름 흉내"));
  Serial.println(F("      n=조도 강제(자동→밤→낮→자동)  p=보정값 출력  h=도움말"));
}

void printStatus() {
  Serial.print(F("tilt:"));   Serial.print(imu.tilt, 1);
  Serial.print(F("\troll:")); Serial.print(imu.roll, 1);
  Serial.print(F("\tpitch:"));Serial.print(imu.pitch, 1);
  Serial.print(F("\t|a|:"));  Serial.print(imu.accMag, 2);
  Serial.print(F("\tlight:"));Serial.print(lightAdc);
  Serial.print(F("\tdark:")); Serial.print(isDark ? 1 : 0);
  if (lightOverride >= 0) Serial.print(F("(강제)"));
  Serial.print(F("\troll_over:")); Serial.print(rolloverActive ? 1 : 0);
  Serial.print(F("\talarm:"));
  if (!alarmActive) Serial.print(F("OFF"));
  else if (sosLatched) Serial.print(F("SOS"));
  else Serial.print(F("ROLLOVER"));
  Serial.print(F("\tbtn:")); Serial.print(btnStable ? 1 : 0);
  Serial.println();
}

// 반환값 true = 수 초 블로킹되는 보정 명령을 실행했음 (호출 측은 이번 루프를 건너뛸 것)
bool handleSerial(BtnEvent &ev) {
  if (!Serial.available()) return false;
  char ch = Serial.read();
  switch (ch) {
    case 'z': case 'Z': runZeroCalibration(F("serial")); return true;
    case 'b': case 'B': imuCalibrateBias(true); resyncTimers(); return true;
    case 'c': case 'C': imuCalibrateGyro(true); resyncTimers(); return true;
    case 'x': case 'X': imuClearCal(); imuCalibrateGyro(false); resyncTimers(); return true;
    case 's': case 'S':
      ev = alarmActive ? BTN_PRESS : BTN_SHORT;   // 경보 중이면 누름 즉시 해제, 아니면 짧게 누름
      Serial.println(F("## (시리얼) 버튼 누름"));
      break;
    case 'n': case 'N':
      lightOverride = (lightOverride == -1) ? 1 : (lightOverride == 1 ? 0 : -1);
      Serial.print(F("## 조도 강제: "));
      Serial.println(lightOverride == -1 ? F("자동") : (lightOverride == 1 ? F("밤") : F("낮")));
      break;
    case 'p': case 'P': imuPrintCal(); break;
    case 'h': case 'H': case '?': printHelp(); break;
    default: break;   // 개행 등 무시
  }
  return false;
}

// ------------------------------------------------------------
void setup() {
  pinMode(PIN_LED_ONBOARD, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  digitalWrite(PIN_LED_ONBOARD, LOW);
  digitalWrite(PIN_BUZZER, LOW);

  Serial.begin(SERIAL_BAUD);
  Serial.println(F("\n=== 휠체어 전도 경보 장치 ==="));

  strip.begin();
  strip.show();

  // 자가 점검: 빨→초→파 + 삐 2회 (배선 확인용)
  fillAll(C_RED);   delay(150);
  fillAll(C_GREEN); delay(150);
  fillAll(C_BLUE);  delay(150);
  fillAll(C_OFF);
  blinkBeep(2, C_OFF, 60, 80);

  Wire.begin();
  Wire.setClock(400000);

  // 센서가 인식될 때까지 재시도 (빨강 빠른 점멸)
  while (!imuBegin()) {
    imuScanI2C();
    blinkBeep(10, C_RED, 100, 100, false);
  }

  if (imuLoadCal()) {
    Serial.println(F("EEPROM: 저장된 보정값 로드"));
    imuPrintCal();
    blinkBeep(1, C_GREEN, 300, 100, false);
  } else {
    Serial.println(F("EEPROM: 보정값 없음 → 자이로만 자동 보정. 장착 후 버튼 10초 또는 'z' 로 영점 저장"));
    blinkBeep(1, C_YELLOW, 300, 100, false);
    imuCalibrateGyro(false);
  }

  Serial.print(F("전복 ")); Serial.print(TILT_ROLL_DEG, 0);
  Serial.print(F("deg / 복원 ")); Serial.print(TILT_RESTORE_DEG, 0);
  Serial.print(F("deg / 유지 ")); Serial.print(ROLL_HOLD_MS); Serial.println(F("ms"));
  Serial.print(F("조도 밤≤")); Serial.print(LIGHT_DARK_ADC);
  Serial.print(F(" / 낮≥")); Serial.print(LIGHT_BRIGHT_ADC);
  Serial.print(F(" / 유지 ")); Serial.print(LIGHT_DWELL_MS); Serial.println(F("ms"));
  printHelp();
  Serial.println();

  resyncTimers();
}

void loop() {
  unsigned long now = millis();

  BtnEvent ev = pollButton(now);
  bool blocked = handleSerial(ev);        // 시리얼 's' 는 버튼 누름으로 주입. z/b/c/x 는 블로킹
  if (ev == BTN_LONG) { runZeroCalibration(F("button")); blocked = true; }
  if (blocked) return;                    // now 가 수 초 전 값이라 dt 가 폭주함 → 이번 루프 건너뜀

  if (now - lastSample >= SAMPLE_MS) {
    float dt = (now - lastSample) / 1000.0;
    lastSample = now;
    if (imuUpdate(dt)) {
      updateRollover(now);
    } else {
      static unsigned long lastErr = 0;
      if (now - lastErr > 1000) { lastErr = now; Serial.println(F("[ERR] I2C 읽기 실패")); }
    }
  }

  if (now - lastLight >= LIGHT_SAMPLE_MS) {
    lastLight = now;
    updateLight(now);
  }

  updateAlarm(ev, now);
  updateOutputs(now);

  if (now - lastPrint >= PRINT_MS) {
    lastPrint = now;
    printStatus();
  }
}
