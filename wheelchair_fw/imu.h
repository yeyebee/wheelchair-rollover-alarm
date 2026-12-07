#pragma once
// ============================================================
//  MPU6050 (GY-521) 드라이버 + 기울기 계산 + 보정(EEPROM)
//  - 외부 라이브러리 없음 (Wire.h, EEPROM.h)
//  - 기울기 = "현재 중력 방향"과 "영점 때 저장한 중력 방향(gRef)" 사이 각도
//    → 단말기를 어느 방향으로 장착해도 영점만 잡으면 그 자세가 0°
//  - EEPROM v2. mpu6050_test 가 저장한 v1도 읽어서 v2로 이전한다
// ============================================================
#include <Arduino.h>

struct ImuState {
  float   tilt;     // 영점 자세 대비 기울기, deg (방향 무관)  ← 전복 판정 기준
  float   roll;     // 센서 좌표계 기준 참고값, deg (Z축이 위인 장착에서만 직관적)
  float   pitch;    // 센서 좌표계 기준 참고값, deg
  float   accMag;   // 가속도 벡터 크기 (g). 정지 상태 1.00 근처가 정상
  int16_t rawTemp;
};
extern ImuState imu;

uint8_t imuWhoAmI();                 // 0x68 정상, 0xFF 응답 없음
bool    imuBegin();                  // 센서 초기화. 응답 없으면 false
bool    imuUpdate(float dt);         // 샘플 읽고 tilt 갱신. I2C 실패 시 false

// 보정 (모두 약 3초 블로킹, 정지 상태 필요)
bool    imuCalibrateZero(bool save); // 영점: 현재 자세의 중력 방향을 기준으로 저장 + 자이로 오프셋. 장착 방향 무관
bool    imuCalibrateBias(bool save); // 가속도 바이어스: 칩 면이 위를 향한 수평 상태에서(공장/벤치). 기준도 수평으로 초기화
bool    imuCalibrateGyro(bool save); // 자이로 오프셋만

bool    imuLoadCal();                // EEPROM에 유효한 보정값 있으면 적용하고 true
void    imuClearCal();               // EEPROM 보정값 삭제 + 기본값(바이어스 0, 기준 Z축 위)
void    imuPrintCal();
void    imuScanI2C();
float   imuTempC();
