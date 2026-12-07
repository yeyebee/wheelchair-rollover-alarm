// ============================================================
//  MPU6050 드라이버 / 기울기 계산 / 보정 / EEPROM
//
//  기울기 계산 방식
//   - 센서 좌표계에서 중력 방향 단위벡터 gEst 를 상보 필터로 추정한다
//       예측: 자이로 회전으로 중력 방향이 몸체 기준으로 어떻게 도는지  dg/dt = g × ω
//       보정: 가속도 방향으로 천천히 끌어당김 (충격 중에는 비중 축소)
//   - tilt = acos( gEst · gRef ).  gRef 는 영점 때 저장한 중력 방향
//   - 센서가 어느 방향으로 붙어 있든 영점을 잡은 자세가 0° 가 된다
// ============================================================
#include <Wire.h>
#include <EEPROM.h>
#include <stddef.h>
#include "config.h"
#include "imu.h"

// ------------------------------------------------------------
// 레지스터 / 스케일
// ------------------------------------------------------------
#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_ACCEL_XOUT_H  0x3B
#define REG_PWR_MGMT_1    0x6B
#define REG_WHO_AM_I      0x75

static const float ACC_LSB_PER_G    = 16384.0;  // ±2g
static const float GYRO_LSB_PER_DPS = 131.0;    // ±250 dps

// ------------------------------------------------------------
// EEPROM 보정값
// ------------------------------------------------------------
#define CAL_EEPROM_ADDR   0
#define CAL_MAGIC         0xA55A
#define CAL_VERSION       2

struct CalData {               // v2 (40바이트)
  uint16_t magic;
  uint8_t  version;
  float    gyroOff[3];         // 자이로 오프셋, raw LSB
  float    accOff[3];          // 가속도 바이어스, raw LSB
  float    gRef[3];            // 영점 자세의 중력 방향 단위벡터 (센서 좌표계)
  uint8_t  checksum;           // 위 필드 전체 바이트 XOR
};
struct CalDataV1 {             // v1 = mpu6050_test 레이아웃 (gRef 없음)
  uint16_t magic;
  uint8_t  version;
  float    gyroOff[3];
  float    accOff[3];
  uint8_t  checksum;
};

// ------------------------------------------------------------
// 상태
// ------------------------------------------------------------
ImuState imu = {0, 0, 0, 1.0, 0};

static int16_t rawAx, rawAy, rawAz, rawTemp, rawGx, rawGy, rawGz;
static float gyroOff[3] = {0, 0, 0};
static float accOff[3]  = {0, 0, 0};
static float gRef[3]    = {0, 0, 1};   // 기본: 칩 면이 위 = 수평
static float gEst[3]    = {0, 0, 1};   // 현재 중력 방향 추정 (단위벡터)

// ------------------------------------------------------------
// 벡터 유틸
// ------------------------------------------------------------
static float vnorm(const float v[3]) { return sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }
static bool  vnormalize(float v[3]) {
  float n = vnorm(v);
  if (n < 1e-6) return false;
  v[0] /= n; v[1] /= n; v[2] /= n;
  return true;
}
static float vdot(const float a[3], const float b[3]) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

// ------------------------------------------------------------
// I2C 유틸
// ------------------------------------------------------------
static void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}

static uint8_t readReg(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1, (uint8_t)true);
  return Wire.available() ? Wire.read() : 0xFF;
}

// 가속도 6B + 온도 2B + 자이로 6B = 14바이트 연속 읽기
static bool readRaw() {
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

// 바이어스 적용된 가속도 (g)
static void accelG(float a[3]) {
  a[0] = (rawAx - accOff[0]) / ACC_LSB_PER_G;
  a[1] = (rawAy - accOff[1]) / ACC_LSB_PER_G;
  a[2] = (rawAz - accOff[2]) / ACC_LSB_PER_G;
}

// gEst 로부터 출력값 갱신
static void updateOutputsFromEst() {
  float c = vdot(gEst, gRef);
  if (c > 1.0) c = 1.0; else if (c < -1.0) c = -1.0;
  imu.tilt  = acos(c) * RAD_TO_DEG;
  imu.roll  = atan2(gEst[1], gEst[2]) * RAD_TO_DEG;
  imu.pitch = atan2(-gEst[0], sqrt(gEst[1] * gEst[1] + gEst[2] * gEst[2])) * RAD_TO_DEG;
}

// 현재 가속도로 추정치 초기화 (보정 직후 / 로드 직후 → 필터 수렴 시간 0)
static void resetEstimate() {
  if (readRaw()) {
    float a[3];
    accelG(a);
    imu.accMag  = vnorm(a);
    imu.rawTemp = rawTemp;
    if (imu.accMag > 0.5 && imu.accMag < 1.5) {
      gEst[0] = a[0]; gEst[1] = a[1]; gEst[2] = a[2];
      vnormalize(gEst);
      updateOutputsFromEst();
      return;
    }
  }
  gEst[0] = gRef[0]; gEst[1] = gRef[1]; gEst[2] = gRef[2];
  updateOutputsFromEst();
}

// ------------------------------------------------------------
// EEPROM
// ------------------------------------------------------------
static uint8_t xorBytes(const void *p, size_t n) {
  const uint8_t *b = (const uint8_t *)p;
  uint8_t x = 0;
  for (size_t i = 0; i < n; i++) x ^= b[i];
  return x;
}

void imuPrintCal() {
  Serial.print(F("   gyro off = "));
  Serial.print(gyroOff[0], 1); Serial.print(' ');
  Serial.print(gyroOff[1], 1); Serial.print(' ');
  Serial.print(gyroOff[2], 1); Serial.println(F(" LSB"));
  Serial.print(F("   acc bias = "));
  Serial.print(accOff[0] / ACC_LSB_PER_G, 3); Serial.print(' ');
  Serial.print(accOff[1] / ACC_LSB_PER_G, 3); Serial.print(' ');
  Serial.print(accOff[2] / ACC_LSB_PER_G, 3); Serial.println(F(" g"));
  Serial.print(F("   zero ref = "));
  Serial.print(gRef[0], 3); Serial.print(' ');
  Serial.print(gRef[1], 3); Serial.print(' ');
  Serial.print(gRef[2], 3); Serial.println(F(" (센서 좌표계 중력 방향)"));
}

static void saveCal() {
  CalData d;
  d.magic   = CAL_MAGIC;
  d.version = CAL_VERSION;
  for (uint8_t k = 0; k < 3; k++) { d.gyroOff[k] = gyroOff[k]; d.accOff[k] = accOff[k]; d.gRef[k] = gRef[k]; }
  d.checksum = xorBytes(&d, offsetof(CalData, checksum));
  EEPROM.put(CAL_EEPROM_ADDR, d);   // 바뀐 바이트만 기록
  Serial.println(F(">> EEPROM 저장 완료 (다음 부팅부터 자동 로드)"));
}

bool imuLoadCal() {
  uint16_t magic; uint8_t ver;
  EEPROM.get(CAL_EEPROM_ADDR, magic);
  if (magic != CAL_MAGIC) return false;
  EEPROM.get(CAL_EEPROM_ADDR + 2, ver);

  if (ver == 2) {
    CalData d;
    EEPROM.get(CAL_EEPROM_ADDR, d);
    if (d.checksum != xorBytes(&d, offsetof(CalData, checksum))) {
      Serial.println(F("EEPROM: 보정값 체크섬 오류 → 무시"));
      return false;
    }
    for (uint8_t k = 0; k < 3; k++) { gyroOff[k] = d.gyroOff[k]; accOff[k] = d.accOff[k]; gRef[k] = d.gRef[k]; }
    if (!vnormalize(gRef)) { gRef[0] = 0; gRef[1] = 0; gRef[2] = 1; }
  } else if (ver == 1) {
    CalDataV1 d;
    EEPROM.get(CAL_EEPROM_ADDR, d);
    if (d.checksum != xorBytes(&d, offsetof(CalDataV1, checksum))) {
      Serial.println(F("EEPROM: v1 보정값 체크섬 오류 → 무시"));
      return false;
    }
    for (uint8_t k = 0; k < 3; k++) { gyroOff[k] = d.gyroOff[k]; accOff[k] = d.accOff[k]; }
    gRef[0] = 0; gRef[1] = 0; gRef[2] = 1;      // v1 영점은 "칩 면 위 = 수평" 전제였음
    Serial.println(F("EEPROM: v1(mpu6050_test) 보정값 → v2로 이전"));
    saveCal();
  } else {
    Serial.println(F("EEPROM: 보정값 버전 불일치 → 무시"));
    return false;
  }
  resetEstimate();
  return true;
}

void imuClearCal() {
  for (size_t i = 0; i < sizeof(CalData); i++) EEPROM.update(CAL_EEPROM_ADDR + i, 0xFF);
  for (uint8_t k = 0; k < 3; k++) { gyroOff[k] = 0; accOff[k] = 0; }
  gRef[0] = 0; gRef[1] = 0; gRef[2] = 1;
  resetEstimate();
  Serial.println(F(">> EEPROM 초기화: 보정값 삭제, 기본값(바이어스 0, 기준 = 칩 면 위) 복귀"));
}

// ------------------------------------------------------------
// 초기화
// ------------------------------------------------------------
uint8_t imuWhoAmI() { return readReg(REG_WHO_AM_I); }

bool imuBegin() {
  uint8_t who = imuWhoAmI();
  Serial.print(F("WHO_AM_I = 0x")); Serial.println(who, HEX);
  if (who == 0xFF) {
    Serial.println(F("[ERR] MPU6050 응답 없음. 배선(A4/A5/VCC/GND), 주소(AD0) 확인"));
    return false;
  }
  if (who != 0x68) Serial.println(F("[WARN] WHO_AM_I가 0x68이 아님 - 호환칩일 수 있음. 계속 진행"));

  writeReg(REG_PWR_MGMT_1, 0x80);   delay(100);   // 리셋
  writeReg(REG_PWR_MGMT_1, 0x01);   delay(10);    // 슬립 해제, 클럭 = X 자이로 PLL
  writeReg(REG_SMPLRT_DIV,   0x09);               // 1kHz/(1+9) = 100 Hz
  writeReg(REG_CONFIG,       0x03);               // DLPF 44Hz(acc) / 42Hz(gyro)
  writeReg(REG_GYRO_CONFIG,  0x00);               // ±250 dps
  writeReg(REG_ACCEL_CONFIG, 0x00);               // ±2 g
  delay(50);
  return true;
}

void imuScanI2C() {
  Serial.print(F("   I2C 스캔: "));
  uint8_t found = 0;
  for (uint8_t a = 0x08; a < 0x78; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.print(F("0x")); Serial.print(a, HEX); Serial.print(' '); found++; }
  }
  if (found == 0)      Serial.print(F("응답 장치 없음 (VCC/GND/SDA=A4/SCL=A5 확인)"));
  else if (found == 1) Serial.print(F("<- 0x68/0x69가 아니면 config.h MPU_ADDR 수정"));
  Serial.println();
}

// ------------------------------------------------------------
// 보정 공통: 정지 상태에서 CAL_SAMPLES개 평균 (raw LSB)
// ------------------------------------------------------------
static bool sampleMean(float mg[3], float ma[3]) {
  long sg[3] = {0, 0, 0}, sa[3] = {0, 0, 0};   // 300 × 32767 < 2^31
  uint16_t ok = 0;
  for (uint16_t i = 0; i < CAL_SAMPLES; i++) {
    if (readRaw()) {
      sg[0] += rawGx; sg[1] += rawGy; sg[2] += rawGz;
      sa[0] += rawAx; sa[1] += rawAy; sa[2] += rawAz;
      ok++;
    }
    delay(SAMPLE_MS);
  }
  if (ok < CAL_SAMPLES / 2) {
    Serial.println(F("[ERR] 보정 실패 (I2C 읽기 부족). 변경 없음"));
    return false;
  }
  for (uint8_t k = 0; k < 3; k++) { mg[k] = (float)sg[k] / ok; ma[k] = (float)sa[k] / ok; }
  return true;
}

static void printBefore() {
  Serial.print(F(">> 보정 전: |a| = ")); Serial.print(imu.accMag, 2);
  Serial.print(F(" g, tilt = "));        Serial.print(imu.tilt, 1); Serial.println(F(" deg"));
}
static void printAfter(bool save) {
  imuPrintCal();
  resetEstimate();
  Serial.print(F(">> 보정 후: |a| = ")); Serial.print(imu.accMag, 2);
  Serial.print(F(" g, tilt = "));        Serial.print(imu.tilt, 1); Serial.println(F(" deg"));
  if (save) saveCal();
}

// 영점: 현재 자세의 중력 방향을 기준으로 저장. 장착 방향 무관 (옆/거꾸로도 가능)
bool imuCalibrateZero(bool save) {
  Serial.println(F(">> 영점 보정: 장착 자세에서 움직이지 마세요 (약 3초)"));
  printBefore();
  float mg[3], ma[3];
  if (!sampleMean(mg, ma)) return false;

  float a[3];
  for (uint8_t k = 0; k < 3; k++) a[k] = (ma[k] - accOff[k]) / ACC_LSB_PER_G;
  float mag = vnorm(a);
  Serial.print(F(">> 평균 a = "));
  Serial.print(a[0], 3); Serial.print(' '); Serial.print(a[1], 3); Serial.print(' ');
  Serial.print(a[2], 3); Serial.print(F(" g, |a| = ")); Serial.println(mag, 3);
  if (mag < 0.5 || mag > 1.5) {
    Serial.println(F("[ERR] 가속도 크기 비정상 (움직임 또는 센서 이상). 변경 없음"));
    return false;
  }
  for (uint8_t k = 0; k < 3; k++) { gRef[k] = a[k] / mag; gyroOff[k] = mg[k]; }
  printAfter(save);
  return true;
}

// 가속도 바이어스: 칩 면이 위를 향한 수평 상태(벤치)에서. 측정 평균이 (0,0,+1g)가 되도록 바이어스 설정
//   한 자세 보정이라 바이어스·스케일 오차·벤치 기울기가 섞이지만 수십 도 단위 판정에는 충분
//   기준 방향(gRef)도 (0,0,1)로 초기화 → 장착 후 다시 영점('z' / 버튼 10초)을 잡아야 한다
bool imuCalibrateBias(bool save) {
  Serial.println(F(">> 가속도 바이어스 보정: 칩 면이 위를 향한 수평 상태에서 움직이지 마세요 (약 3초)"));
  printBefore();
  float mg[3], ma[3];
  if (!sampleMean(mg, ma)) return false;

  Serial.print(F(">> 평균 raw a = "));
  Serial.print(ma[0] / ACC_LSB_PER_G, 3); Serial.print(' ');
  Serial.print(ma[1] / ACC_LSB_PER_G, 3); Serial.print(' ');
  Serial.print(ma[2] / ACC_LSB_PER_G, 3); Serial.println(F(" g"));
  if (ma[2] < 0.5 * ACC_LSB_PER_G) {
    Serial.println(F("[ERR] 센서 Z축이 위를 향하지 않음. 칩 면이 위로 가게 수평으로 놓고 다시 시도. 변경 없음"));
    return false;
  }
  accOff[0] = ma[0];
  accOff[1] = ma[1];
  accOff[2] = ma[2] - ACC_LSB_PER_G;
  for (uint8_t k = 0; k < 3; k++) gyroOff[k] = mg[k];
  gRef[0] = 0; gRef[1] = 0; gRef[2] = 1;
  printAfter(save);
  return true;
}

bool imuCalibrateGyro(bool save) {
  Serial.println(F(">> 자이로 보정: 움직이지 마세요 (약 3초)"));
  float mg[3], ma[3];
  if (!sampleMean(mg, ma)) return false;
  for (uint8_t k = 0; k < 3; k++) gyroOff[k] = mg[k];
  printAfter(save);
  return true;
}

// ------------------------------------------------------------
// 갱신: 중력 방향 벡터 상보 필터
// ------------------------------------------------------------
bool imuUpdate(float dt) {
  if (!readRaw()) return false;
  if (dt > 0.05) dt = 0.05;   // 블로킹 구간 뒤 큰 dt 로 자이로 적분이 폭주하지 않도록 상한

  float a[3];
  accelG(a);
  float w[3] = {                                   // rad/s
    (rawGx - gyroOff[0]) / GYRO_LSB_PER_DPS * DEG_TO_RAD,
    (rawGy - gyroOff[1]) / GYRO_LSB_PER_DPS * DEG_TO_RAD,
    (rawGz - gyroOff[2]) / GYRO_LSB_PER_DPS * DEG_TO_RAD };

  imu.accMag  = vnorm(a);
  imu.rawTemp = rawTemp;

  // 예측: 몸체가 ω로 회전하면 몸체 기준 중력 방향은 dg/dt = g × ω
  float cx = gEst[1] * w[2] - gEst[2] * w[1];
  float cy = gEst[2] * w[0] - gEst[0] * w[2];
  float cz = gEst[0] * w[1] - gEst[1] * w[0];
  gEst[0] += cx * dt; gEst[1] += cy * dt; gEst[2] += cz * dt;

  // 보정: 가속도 방향으로 천천히 수렴. 충격/진동(|a|가 1g에서 크게 벗어남)이면 비중 축소
  float alpha = CF_ALPHA;
  if (imu.accMag < 0.7 || imu.accMag > 1.3) alpha = 0.999;
  if (imu.accMag > 0.01) {
    for (uint8_t k = 0; k < 3; k++) gEst[k] = alpha * gEst[k] + (1.0 - alpha) * (a[k] / imu.accMag);
  }
  if (!vnormalize(gEst)) { gEst[0] = gRef[0]; gEst[1] = gRef[1]; gEst[2] = gRef[2]; }

  updateOutputsFromEst();
  return true;
}

float imuTempC() { return imu.rawTemp / 340.0 + 36.53; }
