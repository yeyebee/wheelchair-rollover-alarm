/*
 * ============================================================
 *  Arduino Nano + GY-521 (MPU6050) 테스트 / 전복 감지 스케치
 * ============================================================
 *
 *  배선 (Arduino Nano, ATmega328P)
 *  ------------------------------------------------------------
 *   GY-521   →   Nano
 *   VCC      →   5V      (모듈에 3.3V LDO 내장. 3V3 핀도 가능)
 *   GND      →   GND
 *   SCL      →   A5      (I2C SCL, 하드웨어 고정)
 *   SDA      →   A4      (I2C SDA, 하드웨어 고정)
 *   INT      →   D2      (선택. 본 스케치는 폴링이므로 미연결 가능)
 *   AD0      →   미연결 또는 GND → I2C 주소 0x68 / 5V → 0x69
 *   XDA/XCL  →   미연결 (보조 I2C, 사용 안 함)
 *
 *   출력(선택)
 *   D13      →   온보드 LED : 전복 감지 시 점등
 *   D8       →   부저(+) 또는 릴레이 : 전복 감지 시 HIGH
 *
 *  라이브러리: 외부 라이브러리 없음 (AVR 코어 내장 Wire.h / EEPROM.h만 사용,
 *              MPU6050 레지스터 직접 접근)
 *
 *  시리얼 모니터: 115200 baud
 *  명령: 'c' → 자이로 오프셋 재캘리브레이션 (정지 상태) → EEPROM 저장
 *        'z' → 장착 0점 보정: 현재 자세(최종 장착·수평·정지)를 tilt 0°로 삼아
 *              가속도 3축 오프셋 + 자이로 오프셋 계산 → EEPROM 저장
 *        'x' → EEPROM 보정값 삭제 (기본값 복귀, 자이로는 즉시 재캘리브레이션)
 *        'r' → 전복 상태 수동 리셋 (LATCH 모드일 때)
 *
 *  부팅 시 EEPROM에 유효한 보정값(매직+버전+체크섬)이 있으면 자동 로드하고
 *  자이로 자동 캘리브레이션을 생략한다(정지 상태 불필요). 없으면 예전처럼
 *  자이로만 자동 캘리브레이션하되 저장은 하지 않는다(사용자 명령 c/z만 저장).
 * ============================================================
 */

#include <Wire.h>
#include <EEPROM.h>

// ------------------------------------------------------------
// 사용자 설정
// ------------------------------------------------------------
#define MPU_ADDR          0x68   // AD0=LOW. AD0=HIGH면 0x69

#define PIN_LED           13     // 온보드 LED
#define PIN_ALARM         8      // 부저/릴레이 출력

// 전복 판정 각도 (수직축 기준 기울기, 단위 deg)
#define TILT_WARN_DEG      25.0  // 경고 시작
#define TILT_WARN_HYST_DEG  4.0  // 경고 해제 히스테리시스 (WARN - HYST 아래로 내려와야 NORMAL 복귀)
#define TILT_ROLL_DEG      45.0  // 전복 판정
#define TILT_HYST_DEG       8.0  // 전복 해제 히스테리시스 (ROLL - HYST 아래로 내려와야 해제)

// 노이즈/충격 오탐 방지: 임계값을 이 시간(ms) 이상 연속 초과해야 확정
#define HOLD_MS           400

// 전복 확정 후 자동 해제 여부
//   true  : 자세가 복귀돼도 'r' 입력 전까지 ALARM 유지 (실제 전복 사고용)
//   false : 자세 복귀 시 자동 해제 (테스트 편의)
#define LATCH_ALARM       false

// 상보 필터 계수 (자이로 비중). 0.98 ~ 0.995 권장
#define CF_ALPHA          0.98

// 시리얼 출력 주기 (ms)
#define PRINT_MS          100

// 센서 샘플 주기 (ms) — 10ms = 100Hz
#define SAMPLE_MS         10

// 캘리브레이션(c/z) 평균 샘플 수. 10ms 간격이므로 300 ≈ 3초
#define CAL_SAMPLES       300

// ------------------------------------------------------------
// EEPROM 보정값 저장 (ATmega328P EEPROM 1KB 중 앞 28바이트 사용)
// ------------------------------------------------------------
#define CAL_EEPROM_ADDR   0        // 저장 시작 주소
#define CAL_MAGIC         0xA55A   // 유효성 확인용 매직 (2바이트)
#define CAL_VERSION       1        // CalData 레이아웃을 바꾸면 올릴 것 (구버전은 무시됨)

struct CalData {
  uint16_t magic;        // CAL_MAGIC
  uint8_t  version;      // CAL_VERSION
  float    gyroOff[3];   // 자이로 오프셋 x/y/z (raw LSB)
  float    accOff[3];    // 가속도 오프셋 x/y/z (raw LSB)
  uint8_t  checksum;     // 위 필드 전체 바이트의 XOR (부분 쓰기/비트 오류 검출)
};

// ------------------------------------------------------------
// MPU6050 레지스터
// ------------------------------------------------------------
#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_ACCEL_XOUT_H  0x3B
#define REG_PWR_MGMT_1    0x6B
#define REG_WHO_AM_I      0x75

// 스케일: ±2g → 16384 LSB/g, ±250 dps → 131 LSB/(deg/s)
const float ACC_LSB_PER_G    = 16384.0;
const float GYRO_LSB_PER_DPS = 131.0;

// ------------------------------------------------------------
// 상태 변수
// ------------------------------------------------------------
int16_t rawAx, rawAy, rawAz, rawTemp, rawGx, rawGy, rawGz;

// 보정 오프셋 (raw LSB 단위). 보정값 = raw - 오프셋
float gyroOffX = 0, gyroOffY = 0, gyroOffZ = 0;
float accOffX  = 0, accOffY  = 0, accOffZ  = 0;

float roll   = 0;  // X축 기준 회전 (좌우 기울기), deg
float pitch  = 0;  // Y축 기준 회전 (앞뒤 기울기), deg
float tilt   = 0;  // 수직축(중력) 대비 총 기울기, deg  <- 전복 판정 기준
float accMag = 1;  // 가속도 벡터 크기 (g). 1.0 근처가 정상

enum State { ST_NORMAL, ST_WARN, ST_ROLLOVER };
State state = ST_NORMAL;
unsigned long overThreshSince  = 0;  // 임계 초과 시작 시각
unsigned long underThreshSince = 0;  // 임계 복귀 시작 시각

unsigned long lastSample = 0;
unsigned long lastPrint  = 0;

// ------------------------------------------------------------
// I2C 유틸
// ------------------------------------------------------------
void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}

uint8_t readReg(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1, (uint8_t)true);
  return Wire.available() ? Wire.read() : 0xFF;
}

// 가속도 6B + 온도 2B + 자이로 6B = 14바이트 연속 읽기
bool readRaw() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14, (uint8_t)true) != 14) return false;

  rawAx   = (Wire.read() << 8) | Wire.read();
  rawAy   = (Wire.read() << 8) | Wire.read();
  rawAz   = (Wire.read() << 8) | Wire.read();
  rawTemp = (Wire.read() << 8) | Wire.read();
  rawGx   = (Wire.read() << 8) | Wire.read();
  rawGy   = (Wire.read() << 8) | Wire.read();
  rawGz   = (Wire.read() << 8) | Wire.read();
  return true;
}

// 오프셋 적용된 가속도(g). 각도 계산은 반드시 이 함수를 거친다
// (updateAttitude / initAttitude 양쪽이 같은 보정값을 쓰도록 한 곳에 모음)
void accelG(float &ax, float &ay, float &az) {
  ax = (rawAx - accOffX) / ACC_LSB_PER_G;
  ay = (rawAy - accOffY) / ACC_LSB_PER_G;
  az = (rawAz - accOffZ) / ACC_LSB_PER_G;
}

// ------------------------------------------------------------
// I2C 버스 스캔 (센서 미인식 시 진단용)
// ------------------------------------------------------------
void scanI2C() {
  Serial.print(F("   I2C 스캔: "));
  uint8_t found = 0;
  for (uint8_t a = 0x08; a < 0x78; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.print(F("0x")); Serial.print(a, HEX); Serial.print(' ');
      found++;
    }
  }
  if (found == 0) Serial.print(F("응답 장치 없음 (VCC/GND/SDA=A4/SCL=A5 확인)"));
  else if (found == 1) Serial.print(F("<- 이 주소가 0x68/0x69가 아니면 MPU_ADDR 수정"));
  Serial.println();
}

// ------------------------------------------------------------
// EEPROM 저장 / 로드
// ------------------------------------------------------------
uint8_t calChecksum(const CalData &d) {
  const uint8_t *p = (const uint8_t *)&d;
  uint8_t x = 0;
  for (size_t i = 0; i < offsetof(CalData, checksum); i++) x ^= p[i];
  return x;
}

void printCal() {
  Serial.print(F("   gyro off gx/gy/gz = "));
  Serial.print(gyroOffX, 1); Serial.print(' ');
  Serial.print(gyroOffY, 1); Serial.print(' ');
  Serial.print(gyroOffZ, 1); Serial.println(F(" LSB"));
  Serial.print(F("   acc  off ax/ay/az = "));
  Serial.print(accOffX, 0); Serial.print(' ');
  Serial.print(accOffY, 0); Serial.print(' ');
  Serial.print(accOffZ, 0); Serial.print(F(" LSB ("));
  Serial.print(accOffX / ACC_LSB_PER_G, 3); Serial.print(' ');
  Serial.print(accOffY / ACC_LSB_PER_G, 3); Serial.print(' ');
  Serial.print(accOffZ / ACC_LSB_PER_G, 3); Serial.println(F(" g)"));
}

void saveCal() {
  CalData d;
  d.magic      = CAL_MAGIC;
  d.version    = CAL_VERSION;
  d.gyroOff[0] = gyroOffX; d.gyroOff[1] = gyroOffY; d.gyroOff[2] = gyroOffZ;
  d.accOff[0]  = accOffX;  d.accOff[1]  = accOffY;  d.accOff[2]  = accOffZ;
  d.checksum   = calChecksum(d);
  EEPROM.put(CAL_EEPROM_ADDR, d);   // 바뀐 바이트만 기록 (EEPROM 수명 보호)
  Serial.println(F(">> EEPROM 저장 완료 (다음 부팅부터 자동 로드)"));
}

// 유효하면 전역 오프셋에 반영하고 true
bool loadCal() {
  CalData d;
  EEPROM.get(CAL_EEPROM_ADDR, d);
  if (d.magic != CAL_MAGIC) return false;           // 저장된 적 없음 (0xFFFF) 또는 삭제됨
  if (d.version != CAL_VERSION) {
    Serial.println(F("EEPROM: 보정값 버전 불일치 → 무시"));
    return false;
  }
  if (d.checksum != calChecksum(d)) {
    Serial.println(F("EEPROM: 보정값 체크섬 오류 → 무시"));
    return false;
  }
  gyroOffX = d.gyroOff[0]; gyroOffY = d.gyroOff[1]; gyroOffZ = d.gyroOff[2];
  accOffX  = d.accOff[0];  accOffY  = d.accOff[1];  accOffZ  = d.accOff[2];
  return true;
}

// 보정값 삭제: 저장 영역을 소거 상태(0xFF)로 되돌리고 RAM 오프셋도 0으로
void clearCal() {
  for (size_t i = 0; i < sizeof(CalData); i++) EEPROM.update(CAL_EEPROM_ADDR + i, 0xFF);
  gyroOffX = gyroOffY = gyroOffZ = 0;
  accOffX  = accOffY  = accOffZ  = 0;
  Serial.println(F(">> EEPROM 초기화: 보정값 삭제, 기본값(오프셋 0) 복귀"));
}

// ------------------------------------------------------------
// 초기화 / 캘리브레이션
// ------------------------------------------------------------
bool mpuInit() {
  uint8_t who = readReg(REG_WHO_AM_I);
  Serial.print(F("WHO_AM_I = 0x")); Serial.println(who, HEX);
  // 정품 MPU6050은 0x68. 일부 호환칩(MPU6500 등)은 0x70/0x71/0x72 반환
  if (who == 0xFF) {
    Serial.println(F("[ERR] 센서 응답 없음. 배선(A4/A5/VCC/GND) 및 주소(AD0) 확인"));
    return false;
  }
  if (who != 0x68) {
    Serial.println(F("[WARN] WHO_AM_I가 0x68이 아님 - 호환칩일 수 있음. 계속 진행"));
  }

  writeReg(REG_PWR_MGMT_1, 0x80);   // 디바이스 리셋
  delay(100);
  writeReg(REG_PWR_MGMT_1, 0x01);   // 슬립 해제, 클럭 = X 자이로 PLL (안정성 ↑)
  delay(10);
  writeReg(REG_SMPLRT_DIV,   0x09); // 1kHz / (1+9) = 100 Hz
  writeReg(REG_CONFIG,       0x03); // DLPF 44Hz(accel) / 42Hz(gyro)
  writeReg(REG_GYRO_CONFIG,  0x00); // ±250 dps
  writeReg(REG_ACCEL_CONFIG, 0x00); // ±2 g
  delay(50);
  return true;
}

// roll/pitch로 수직축 대비 총 기울기 계산: cos(tilt) = cos(roll) * cos(pitch)
float tiltFromRollPitch() {
  float c = cos(roll * DEG_TO_RAD) * cos(pitch * DEG_TO_RAD);
  if (c > 1.0) c = 1.0; else if (c < -1.0) c = -1.0;
  return acos(c) * RAD_TO_DEG;
}

// 현재(오프셋 적용) 가속도로 roll/pitch/tilt 초기화 → 필터 수렴 시간 단축
// 캘리브레이션 직후와 EEPROM 로드 직후에 호출
void initAttitude() {
  if (!readRaw()) return;
  float ax, ay, az;
  accelG(ax, ay, az);
  accMag = sqrt(ax * ax + ay * ay + az * az);
  roll   = atan2(ay, az) * RAD_TO_DEG;
  pitch  = atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEG;
  tilt   = tiltFromRollPitch();
}

// 정지 상태에서 CAL_SAMPLES개 평균으로 오프셋 계산
//   withAccel=false : 자이로 오프셋만 ('c')
//   withAccel=true  : 자이로 + 가속도 오프셋 = 장착 0점 보정 ('z')
//   save=true       : 결과를 EEPROM에 저장
//
// 가속도 오프셋 방식 (한 자세 보정):
//   장착 자세(수평·정지)에서 측정한 평균 (mx,my,mz)가 (0,0,+1g)이 되도록
//   accOff = (mx, my, mz - 1g) 로 둔다. 이후 보정값 = raw - accOff.
//   한 자세만 사용하므로 진짜 바이어스, 축별 스케일 오차, 장착 기울기가
//   전부 오프셋 하나에 섞여 들어간다(6자세 보정처럼 분리 불가). 대신
//   "장착 자세 = tilt 0°, |a| = 1.00 g"가 정확히 보장되고, 수십 도 단위의
//   전복을 판정하는 본 용도에서는 이 정도 오차는 허용한다.
//   단, 장착 기울기가 크면(≈10° 이상) 가산 보정만으로는 기울였을 때 각도가
//   왜곡되므로 기계적으로 수평에 가깝게 고정하는 것이 우선이다.
bool calibrate(bool withAccel, bool save) {
  if (withAccel) Serial.println(F(">> 장착 0점 보정(가속도+자이로): 센서를 최종 장착 자세로 두고 움직이지 마세요..."));
  else           Serial.println(F(">> 자이로 캘리브레이션: 센서를 움직이지 마세요..."));
  // 보정 전 상태 (직전 루프의 필터 값) — 보정 후와 비교용
  Serial.print(F(">> 보정 전: |a| = ")); Serial.print(accMag, 2);
  Serial.print(F(" g, tilt = "));        Serial.print(tilt, 1);   Serial.println(F(" deg"));

  long sgx = 0, sgy = 0, sgz = 0;   // 300 × 32767 < 2^31 이므로 long으로 충분
  long sax = 0, say = 0, saz = 0;
  uint16_t ok = 0;
  for (uint16_t i = 0; i < CAL_SAMPLES; i++) {
    if (readRaw()) {
      sgx += rawGx; sgy += rawGy; sgz += rawGz;
      sax += rawAx; say += rawAy; saz += rawAz;
      ok++;
    }
    delay(SAMPLE_MS);   // 센서 출력 100Hz에 맞춰 매번 새 샘플
  }
  if (ok < CAL_SAMPLES / 2) {
    Serial.println(F("[ERR] 캘리브레이션 실패 (I2C 읽기 부족). 오프셋 변경 없음"));
    return false;
  }

  if (withAccel) {
    float mx = (float)sax / ok, my = (float)say / ok, mz = (float)saz / ok;
    float gxg = mx / ACC_LSB_PER_G, gyg = my / ACC_LSB_PER_G, gzg = mz / ACC_LSB_PER_G;
    Serial.print(F(">> 보정 전 평균 a = "));
    Serial.print(gxg, 3); Serial.print(' ');
    Serial.print(gyg, 3); Serial.print(' ');
    Serial.print(gzg, 3); Serial.print(F(" g, |a| = "));
    Serial.println(sqrt(gxg * gxg + gyg * gyg + gzg * gzg), 3);

    // 이 스케치의 roll/pitch 수식은 센서 Z축(칩 면)이 위를 향한 장착을 전제한다.
    // Z가 아래/옆을 향한 상태에서 보정하면 수식상 수평은 맞춰지지만 기울였을 때
    // 각도가 엉뚱하게 나오므로 거부한다.
    if (mz < 0.5 * ACC_LSB_PER_G) {
      Serial.println(F("[ERR] 센서 Z축이 위를 향하지 않음(뒤집힘/옆으로 장착). 칩 면이 위로 가게 장착 후 다시 'z'. 오프셋 변경 없음"));
      return false;
    }
    // 장착 기울기 추정 (오프셋이 섞여 있어 참고용)
    float mountTilt = atan2(sqrt(gxg * gxg + gyg * gyg), gzg) * RAD_TO_DEG;
    if (mountTilt > 10.0) {
      Serial.print(F("[WARN] 장착 기울기 약 "));
      Serial.print(mountTilt, 1);
      Serial.println(F("deg 추정. 가산 보정 한계 → 가능하면 기계적으로 수평에 가깝게 고정"));
    }
    accOffX = mx;
    accOffY = my;
    accOffZ = mz - ACC_LSB_PER_G;   // 보정 후 az = +1g
  }

  gyroOffX = (float)sgx / ok;
  gyroOffY = (float)sgy / ok;
  gyroOffZ = (float)sgz / ok;

  printCal();
  initAttitude();            // 새 오프셋 기준으로 각도 즉시 재설정
  // 보정 후 상태 (새 오프셋을 적용한 현재 샘플). 'z' 직후 정지 상태라면 |a| ≈ 1.00, tilt ≈ 0
  Serial.print(F(">> 보정 후: |a| = ")); Serial.print(accMag, 2);
  Serial.print(F(" g, tilt = "));        Serial.print(tilt, 1);   Serial.println(F(" deg"));
  if (save) saveCal();
  return true;
}

// ------------------------------------------------------------
// 자세 계산
// ------------------------------------------------------------
void updateAttitude(float dt) {
  float ax, ay, az;
  accelG(ax, ay, az);                                 // 가속도 오프셋 적용 (g)
  float gx = (rawGx - gyroOffX) / GYRO_LSB_PER_DPS;  // deg/s
  float gy = (rawGy - gyroOffY) / GYRO_LSB_PER_DPS;

  accMag = sqrt(ax * ax + ay * ay + az * az);

  // 가속도 기반 각도 (저주파 신뢰)
  float accRoll  = atan2(ay, az) * RAD_TO_DEG;
  float accPitch = atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEG;

  // 상보 필터: 자이로 적분(고주파) + 가속도(저주파 보정)
  // 충격/진동으로 |a|가 1g에서 크게 벗어나면 가속도 보정 비중을 낮춤
  float alpha = CF_ALPHA;
  if (accMag < 0.7 || accMag > 1.3) alpha = 0.999;

  roll  = alpha * (roll  + gx * dt) + (1.0 - alpha) * accRoll;
  pitch = alpha * (pitch + gy * dt) + (1.0 - alpha) * accPitch;

  // 수직축 대비 총 기울기 (방향 무관). 전복 판정에 사용
  tilt = tiltFromRollPitch();
}

// ------------------------------------------------------------
// 전복 상태 머신
// ------------------------------------------------------------
// NORMAL <-> WARN 판정 (히스테리시스 적용)
//   NORMAL → WARN : tilt >= WARN
//   WARN → NORMAL : tilt <  WARN - WARN_HYST   (경계에서 깜빡임 방지)
State warnOrNormal(State cur) {
  if (cur == ST_WARN) return (tilt < TILT_WARN_DEG - TILT_WARN_HYST_DEG) ? ST_NORMAL : ST_WARN;
  return (tilt >= TILT_WARN_DEG) ? ST_WARN : ST_NORMAL;
}

void updateRolloverState(unsigned long now) {
  bool overRoll  = tilt >= TILT_ROLL_DEG;
  bool underRoll = tilt <  (TILT_ROLL_DEG - TILT_HYST_DEG);

  switch (state) {
    case ST_NORMAL:
    case ST_WARN:
      if (overRoll) {
        if (overThreshSince == 0) overThreshSince = now;
        if (now - overThreshSince >= HOLD_MS) {
          state = ST_ROLLOVER;
          underThreshSince = 0;
          Serial.println(F("!!!!!!!!!! ROLLOVER DETECTED !!!!!!!!!!"));
        }
      } else {
        overThreshSince = 0;
        state = warnOrNormal(state);
      }
      break;

    case ST_ROLLOVER:
      if (LATCH_ALARM) break;  // 수동 리셋('r')만 허용
      if (underRoll) {
        if (underThreshSince == 0) underThreshSince = now;
        if (now - underThreshSince >= HOLD_MS) {
          state = warnOrNormal(ST_NORMAL);   // 복귀 직후 25° 이상이면 WARN, 아니면 NORMAL
          overThreshSince = 0;
          Serial.println(F(">> 자세 복귀, 알람 해제"));
        }
      } else {
        underThreshSince = 0;
      }
      break;
  }

  bool alarm = (state == ST_ROLLOVER);
  digitalWrite(PIN_LED,   alarm ? HIGH : LOW);
  digitalWrite(PIN_ALARM, alarm ? HIGH : LOW);
}

void resetAlarm() {
  state = ST_NORMAL;
  overThreshSince = underThreshSince = 0;
  Serial.println(F(">> 알람 수동 리셋"));
}

// ------------------------------------------------------------
// 출력
// ------------------------------------------------------------
void printStatus() {
  // 시리얼 플로터 호환을 위해 "라벨:값" 탭 구분
  Serial.print(F("roll:"));    Serial.print(roll, 1);
  Serial.print(F("\tpitch:")); Serial.print(pitch, 1);
  Serial.print(F("\ttilt:"));  Serial.print(tilt, 1);
  Serial.print(F("\t|a|:"));   Serial.print(accMag, 2);
  Serial.print(F("\tT:"));     Serial.print(rawTemp / 340.0 + 36.53, 1);
  Serial.print(F("\tstate:"));
  switch (state) {
    case ST_NORMAL:   Serial.print(F("NORMAL"));   break;
    case ST_WARN:     Serial.print(F("WARN"));     break;
    case ST_ROLLOVER: Serial.print(F("ROLLOVER")); break;
  }
  Serial.println();
}

// ------------------------------------------------------------
void setup() {
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_ALARM, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  digitalWrite(PIN_ALARM, LOW);

  Serial.begin(115200);
  Serial.println(F("\n=== Nano + GY-521(MPU6050) 전복 감지 테스트 ==="));

  Wire.begin();
  Wire.setClock(400000);  // Fast mode. 선이 길거나 불안정하면 100000으로

  // 센서가 인식될 때까지 2초마다 재시도 (LED 빠른 점멸 = 센서 미인식)
  // 배선을 고치거나 센서를 꽂으면 리셋 없이 자동으로 진행됨
  while (!mpuInit()) {
    scanI2C();
    for (uint8_t i = 0; i < 20; i++) {
      digitalWrite(PIN_LED, !digitalRead(PIN_LED));
      delay(100);
    }
  }
  digitalWrite(PIN_LED, LOW);

  // 보정값: EEPROM에 유효한 값이 있으면 로드(정지 상태 불필요),
  // 없으면 자이로만 자동 캘리브레이션 (저장은 하지 않음 → 움직이는 중 부팅해도
  // 잘못된 값이 영구 저장되지 않음. 저장은 사용자 명령 c/z 로만)
  if (loadCal()) {
    Serial.print(F("EEPROM: 저장된 보정값 로드 (v"));
    Serial.print(CAL_VERSION);
    Serial.println(')');
    printCal();
    initAttitude();
  } else {
    Serial.println(F("EEPROM: 유효한 보정값 없음 → 자이로 자동 캘리브레이션 (가속도 오프셋 0)"));
    Serial.println(F("        최종 장착 후 수평·정지 상태에서 'z' 를 입력해 0점 보정을 저장하세요"));
    calibrate(false, false);
  }

  Serial.print(F("임계값: WARN "));      Serial.print(TILT_WARN_DEG, 0);
  Serial.print(F("deg(해제 "));          Serial.print(TILT_WARN_DEG - TILT_WARN_HYST_DEG, 0);
  Serial.print(F(") / ROLLOVER "));      Serial.print(TILT_ROLL_DEG, 0);
  Serial.print(F("deg(해제 "));          Serial.print(TILT_ROLL_DEG - TILT_HYST_DEG, 0);
  Serial.print(F("), HOLD "));           Serial.print(HOLD_MS);
  Serial.println(F("ms"));
  Serial.println(F("명령: c=자이로 캘리브레이션(저장), z=장착 0점 보정(저장), x=EEPROM 초기화, r=알람 리셋\n"));

  lastSample = lastPrint = millis();
}

void loop() {
  unsigned long now = millis();

  // 시리얼 명령
  if (Serial.available()) {
    char ch = Serial.read();
    bool blocked = false;   // 캘리브레이션으로 수 초 멈췄는지
    switch (ch) {
      case 'c': case 'C': calibrate(false, true); blocked = true; break;
      case 'z': case 'Z': calibrate(true,  true); blocked = true; break;
      case 'x': case 'X': clearCal(); calibrate(false, false); blocked = true; break;  // 삭제 후 부팅 직후와 같은 상태로
      case 'r': case 'R': resetAlarm(); break;
      default: break;     // 개행 등 무시
    }
    if (blocked) {
      // 위에서 읽은 now 는 수 초 전 값이라 now - lastSample 이 음수(unsigned 언더플로)가 되어
      // dt 가 폭주한다 → 타이머만 갱신하고 이번 루프는 건너뛴다
      lastSample = lastPrint = millis();
      return;
    }
  }

  // 센서 샘플링
  if (now - lastSample >= SAMPLE_MS) {
    float dt = (now - lastSample) / 1000.0;
    lastSample = now;

    if (readRaw()) {
      updateAttitude(dt);
      updateRolloverState(now);
    } else {
      Serial.println(F("[ERR] I2C 읽기 실패"));
    }
  }

  // 주기 출력
  if (now - lastPrint >= PRINT_MS) {
    lastPrint = now;
    printStatus();
  }
}
