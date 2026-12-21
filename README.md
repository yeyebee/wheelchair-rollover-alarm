# 휠체어 전도 경보 단말기

Arduino Nano와 MPU6050으로 만든 휠체어 부착형 전도 경보 단말기 펌웨어다. 영점 기준으로 **60° 이상 기울어진 채 1초**가 지나면 NeoPixel 14개를 빨갛게 깜빡이고 부저를 울린다. 어두워지면 같은 NeoPixel이 흰색 야간등이 되고, 버튼 하나로 SOS 경보, 경보 해제, 영점 보정을 한다.

[제작 기록](docs/blog-post.md) · [결선·동작 카드](docs/card.html) (HTML 파일을 내려받아 브라우저에서 실행) · [펌웨어 설명](wheelchair_fw/README.md)

[1분 요약 영상](https://youtu.be/5TRJGkoTCkE) · [작동 영상](https://youtu.be/-nW2Quo8z0o) (1분 34초) · [개발 영상](https://youtu.be/sdBwM7w_iKw) (3분 42초)

![휠체어 프레임에 붙인 전도 경보 단말기. 야간등이 흰색으로 켜져 있다](docs/photo-installed.jpg)

[![동작 카드의 시뮬레이터](docs/card-sim.png)](docs/card.html)

| 기능 | 동작 |
| --- | --- |
| 야간등 | 조도 300 이하가 3초 이어지면 흰색 14개 ON, 450 이상이 3초 이어지면 OFF |
| 전복 경보 | 60° 이상 1초 → 빨강 점멸 + 부저 "삐삐". 50° 미만 1초 → 자동 해제 |
| SOS | 경보가 아닐 때 버튼을 짧게 누르면 같은 경보. 버튼으로만 꺼진다 |
| 경보 해제 | 경보 중 버튼을 누르는 순간 해제 |
| 영점 보정 | 버튼 10초 → 삐 3회 → 지금 자세가 0°. 단말기를 어느 방향으로 붙여도 된다 |

경보는 야간등보다 우선한다. 경보 시나리오 전체와 LED 신호는 [펌웨어 설명](wheelchair_fw/README.md)에 있다.

![시제품의 동작 여섯 장면](docs/photo-states.jpg)

*작동 영상에서 뽑은 장면. ① 버튼으로 낸 SOS 경보 ② 같은 경보가 켜진 등받이 뒤 LED 바 ③ 휠체어를 옆으로 눕혔을 때의 전복 경보 ④ 버튼을 누르고 있는 동안의 파랑 진행 표시 ⑤ 단말기 윗면을 손으로 가리자 켜진 야간등 ⑥ 등받이 뒤 LED 바의 야간등*

## 배선

| 부품 | Nano 핀 | 연결 방법 |
| --- | --- | --- |
| MPU6050 (GY-521) | SDA → **A4**, SCL → **A5** | VCC는 5V, 주소 `0x68` |
| 조도 센서 | 신호 → **A0** | 어두울수록 값이 낮아지는 분압. 반대면 `LIGHT_INVERT 1` |
| SOS 버튼 | **D2** ↔ 버튼 ↔ GND | 내부 풀업 사용 |
| NeoPixel 14개 | DIN → 330 Ω → **D6** | 5V–GND 사이에 470~1000 µF |
| 부저 | (+) → **D8**, (−) → GND | 능동 부저 기준. 수동이면 `BUZZER_PASSIVE 1` |

핀과 기준값은 모두 [config.h](wheelchair_fw/config.h)에 있다.

## 빌드 · 업로드

보드는 Arduino Nano(ATmega328P), 라이브러리는 **Adafruit NeoPixel** 하나가 필요하다.

```bash
arduino-cli lib install "Adafruit NeoPixel"
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328 wheelchair_fw
arduino-cli upload -p COM3 --fqbn arduino:avr:nano:cpu=atmega328 wheelchair_fw
```

구형 부트로더 보드는 `cpu=atmega328old`를 쓴다. 사용량은 플래시 20,100바이트(65%), RAM 633바이트(30%)다. 시리얼 모니터는 115200 baud이며 연결하지 않아도 동작한다.

## 저장소 구조

```
wheelchair_fw/        펌웨어. config.h(핀·기준값), imu.cpp(센서·영점·EEPROM), README(상세 설명)
mpu6050_test/         센서만 연결해 확인하는 테스트 스케치
docs/blog-post.md     제작 기록
docs/card.html        결선 카드와 동작 시뮬레이터 (브라우저로 연다)
docs/card-sim.png     시뮬레이터 화면
docs/photo-*.jpg      시제품 사진 (설치 모습, 동작 장면, 브레드보드 단계)
```

## 한계

- 60°와 1초는 요구 사양에서 온 값이다. 실제 휠체어에서 턱이나 경사로로 인한 오경보는 현장에서 보고 조정해야 한다.
- 배터리와 충전 회로는 이 저장소의 범위 밖이다.
- 인증받은 안전 장치가 아니라 시제품의 제어 펌웨어다.
