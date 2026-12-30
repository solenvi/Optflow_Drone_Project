# Optflow_Drone_Project

I assume no responsibility for any issues that may arise from the use of this code. Please use it for reference purposes only.

광류(Optical Flow) 센서와 레이저 거리 센서로 위치를 유지하는 쿼드콥터 (MultiWii 2.1 개조).

- **비행제어기**: Arduino Nano (MultiWii 2.1, `2026_New_Optflow/MultiWii_2.1_r1129_Test`)
- **센서 처리 보드**: Arduino Pro Mini 5V/16MHz (`2026_New_Optflow/Atk_3901`)
  - 광류 센서 ATK-PMW3901 (SPI) + 거리 센서 VL53L1X (I2C)
  - Nano 의 핀이 부족해서 센서 처리를 Pro Mini 가 맡고, 결과를 Serial 로 Nano 에 보냄

## 배선도

```
                    ┌──────────────────────────┐
 ATK-PMW3901  SPI   │      Arduino Pro Mini    │
   (광류 센서)  ──────│ D10 CS                   │
                    │ D11 MOSI  D12 MISO       │
                    │ D13 SCK                  │
                    │                          │
 VL53L1X      I2C   │ A4 SDA                   │
   (거리 센서)  ──────│ A5 SCL                   │
                    │                    TX D1 │────┐
                    └──────────────────────────┘    │  115200bps
                                                    │  (스위치 권장, 아래 참고)
                                                    │
                    ┌──────────────────────────┐    │
                    │       Arduino Nano       │    │
  PC (USB) ─────────│ USB                RX D0 │◄───┘
                    │                    TX D1 │──→ USB (점검 출력 / MultiWiiConf)
                    │                          │
  수신기 PPM ───────►│ D2  (INT0)               │
                    │                          │
 GY-86        I2C   │ A4 SDA                   │
 (MPU6050 +   ──────│ A5 SCL                   │
  MS5611, HMC5883L) │                          │
                    │ D9  ──► ESC 1 (뒤 오른쪽)  │
                    │ D10 ──► ESC 2 (앞 오른쪽)  │
                    │ D11 ──► ESC 3 (뒤 왼쪽)   │
                    │ D3  ──► ESC 4 (앞 왼쪽)   │
                    │                          │
    배터리 전압분배 ──►│ A3                       │
                    │ D8  ──► 부저 / LED        │
                    │ D7  ──► 고도 표시 LED      │
                    │ D13 ──► 상태 LED (내장)    │
                    └──────────────────────────┘

  GND 는 Pro Mini, Nano, 센서, 수신기, ESC 모두 공통으로 연결
```

기체 배치 (위에서 본 모습, QUAD X):

```
      앞
  4 (D3)   2 (D10)
      \   /
       \ /
       / \
      /   \
  3 (D11)  1 (D9)
      뒤
```

## 핀 맵

### Arduino Nano (비행제어기)

| 핀 | 용도 | 관련 코드 |
|---|---|---|
| D0 (RX) | Pro Mini 광류·거리 데이터 수신 (MSP 패킷) | `Serial.ino`, `OpticalFlow.ino` |
| D1 (TX) | USB 출력 (MultiWiiConf 응답, `OF_DEBUG_TX` 점검 출력) | `Serial.ino` |
| D2 | 수신기 PPM 입력 (INT0) | `RX.ino`, `def.h` |
| D3 | 모터 4 (앞 왼쪽) | `Output.ino` |
| D7 | 고도 표시 LED: 거리 80~110cm 일 때 켜짐 | `Sonar.ino` |
| D8 | 부저 / LED (배터리 경고 등) | `def.h` `POWERPIN` |
| D9 | 모터 1 (뒤 오른쪽) | `Output.ino` |
| D10 | 모터 2 (앞 오른쪽) | `Output.ino` |
| D11 | 모터 3 (뒤 왼쪽) | `Output.ino` |
| D13 | 상태 LED (내장) | `def.h` `LEDPIN` |
| A3 | 배터리 전압 (분배 저항 경유) | `def.h` `V_BATPIN` |
| A4 / A5 | I2C SDA / SCL: GY-86 (MPU6050, MS5611, HMC5883L) | `Sensors.ino` |
| D4, D5, D6, D12, A0~A2, A6, A7 | 사용 안 함 (D4~D6 은 예전 PWM 방식에서 쓰던 핀) | |

PPM 채널 순서: ROLL, PITCH, THROTTLE, YAW, AUX1, AUX2, AUX3, AUX4 (`config.h`)
AUX2 다이얼은 광류 보정 크기(`aux2_tmp`) 조절에 사용.

### Arduino Pro Mini (센서 처리)

| 핀 | 용도 |
|---|---|
| D1 (TX) | Nano D0 으로 광류·거리 데이터 송신 |
| D10 | PMW3901 CS |
| D11 / D12 / D13 | PMW3901 SPI MOSI / MISO / SCK |
| A4 / A5 | VL53L1X I2C SDA / SCL |

## Pro Mini → Nano 데이터 형식

MultiWii 의 MSP 형식, 20ms 마다 12바이트, 115200bps.

```
'$' 'M' '<' | 길이=6 | 명령=230 | deltaX(int16) deltaY(int16) 거리(uint16, cm) | 체크섬
```

- 숫자는 리틀엔디안, 체크섬 = 길이 ^ 명령 ^ 데이터 6바이트 (XOR)
- Nano 는 체크섬이 틀린 패킷을 버리고, 100ms 동안 패킷이 없으면 광류 보정과 거리(`sonarAlt`)를 0 으로 처리

## 주의 사항

- **Pro Mini TX ↔ Nano RX 선에 스위치(또는 점퍼)를 두세요.** Nano 의 RX 는 USB 와 같은 핀이라,
  Nano 업로드나 MultiWiiConf 사용 시에는 이 선을 끊어야 합니다.
  비행 전에는 반드시 다시 연결하세요. 끊겨 있으면 시동 전 상태 LED(D13)가 1초 주기로 천천히 깜빡입니다.
- **Nano 에서 SoftwareSerial 은 쓰지 마세요.** `RX.ino` 의 `ISR(PCINT0_vect)` 와 충돌해 컴파일이 안 되고,
  수신 중 인터럽트를 막아서 PPM 값이 튈 수 있습니다.
- **센서 점검은 메인 전원을 연결한 상태에서 하세요.** Pro Mini 에 USB 전원만 넣으면 전원이 부족해
  거리 값이 0 으로 나올 수 있습니다.
- **Pro Mini 는 5V/16MHz 버전 기준입니다.** 3.3V/8MHz 버전은 115200bps 통신 오차가 커서 맞지 않습니다.

## 광류 설정 (`config.h`)

| 설정 | 설명 |
|---|---|
| `OF_SWAP_XY` | 센서가 90도 돌아가 장착된 경우 앞뒤/좌우 축 교환 |
| `OF_SIGN_FWD`, `OF_SIGN_RIGHT` | 앞으로/오른쪽으로 밀었을 때 vF, vR 이 + 가 되도록 1 또는 -1 |
| `OF_GYRO_COMP_ROLL`, `OF_GYRO_COMP_PITCH` | 기울기(자이로) 보정 % (0 = 끔) |
| `OF_DEBUG_TX` | 시동 꺼진 상태에서 Nano USB 로 `OF vF vR aR aP alt` 출력 (점검 후 끌 것) |

센서 방향을 바꿔 달았다면 프로펠러를 뺀 상태에서 `OF_DEBUG_TX` 로 방향을 다시 점검하세요.
Pro Mini 쪽 센서 값만 보려면 `Atk_3901.ino` 의 `DEBUG_TEXT` 를 1 로 바꿔 시리얼 모니터로 확인합니다 (비행 시에는 0).
