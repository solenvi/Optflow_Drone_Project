#include <Arduino.h>

#include <ComponentObject.h>
#include <RangeSensor.h>
#include <SparkFun_VL53L1X.h>
#include <vl53l1x_class.h>
#include <vl53l1_error_codes.h>
#include <Bitcraze_PMW3901.h>

#include <Wire.h>
#include "SparkFun_VL53L1X.h"

SFEVL53L1X distanceSensor;
Bitcraze_PMW3901 flow(10);

// ------------------------------------------------------------------
// 광류 데이터 전송 방식: Serial (Pro Mini TX -> Nano RX)
//
// Nano(MultiWii)의 MSP 프로토콜 형식으로 보내므로, Nano 쪽은 기존 MSP 파서가
// 인터럽트로 받아서 체크섬까지 검사함 (pulseIn 대기 없음).
//
// 패킷 (12 바이트):
//   '$' 'M' '<' | 길이(6) | 명령(MSP_SET_OPTFLOW) | deltaX(int16) deltaY(int16) range(uint16, cm) | 체크섬
//   - 숫자는 리틀엔디안 (하위 바이트 먼저)
//   - 체크섬 = 길이 ^ 명령 ^ 데이터 6바이트 (XOR)
//
// 통신 속도는 Nano 의 SERIAL0_COM_SPEED (config.h) 와 같아야 함.
// ------------------------------------------------------------------
#define OPTFLOW_BAUD       115200
#define MSP_SET_OPTFLOW    230      // Nano 의 Serial.ino 와 같은 값이어야 함

// 1 로 바꾸면 패킷 대신 사람이 읽을 수 있는 글자로 출력 (시리얼 모니터로 센서 점검할 때만 사용)
// 비행 시에는 반드시 0
#define DEBUG_TEXT         0

// 광류 출력 주기. 예전 코드는 거리 센서(100ms)를 기다리느라 약 100ms마다 출력했음.
// 이제 거리 센서를 기다리지 않고 FLOW_PERIOD_MS 마다 광류를 출력함.
#define FLOW_PERIOD_MS   20
// 예전 100ms 기준과 같은 출력 크기를 유지하기 위한 배율 (비행제어기의 aux2_tmp 튜닝 값을 그대로 쓰기 위함)
#define FLOW_SCALE       (100 / FLOW_PERIOD_MS)
// 예전 PWM 방식과 같은 출력 범위 유지
#define FLOW_LIMIT       200

int16_t deltaX,deltaY;
unsigned int distance = 0;      // cm
unsigned long lastFlowTime = 0;

#if DEBUG_TEXT
  #define LOG(msg) Serial.println(msg)
#else
  #define LOG(msg)
#endif

static void sendOptflowPacket(int16_t dx, int16_t dy, uint16_t range) {
    uint8_t payload[6] = {
        lowByte(dx),    highByte(dx),
        lowByte(dy),    highByte(dy),
        lowByte(range), highByte(range)
    };
    uint8_t checksum = sizeof(payload) ^ MSP_SET_OPTFLOW;

    Serial.write('$'); Serial.write('M'); Serial.write('<');
    Serial.write((uint8_t)sizeof(payload));
    Serial.write((uint8_t)MSP_SET_OPTFLOW);
    for (uint8_t i = 0; i < sizeof(payload); i++) {
        Serial.write(payload[i]);
        checksum ^= payload[i];
    }
    Serial.write(checksum);
}

void setup(void) {

    Serial.begin(OPTFLOW_BAUD);

    pinMode(LED_BUILTIN, OUTPUT);  // 삭제하면 출력값이 나오지 않음 : 이유?

    if (!flow.begin()) {
      LOG("Initialization of the flow sensor failed");
      while(1) { }
    }

    Wire.begin();

    while (!Serial);   // 버그 수정: ';' 누락으로 아래 if 문이 while 몸체가 되어 begin()이 호출되지 않았음

    if (distanceSensor.begin() == 0) { // Begin returns 0 on a good init
        LOG("Sensor online!");
    } else {
        LOG("Initialization of the distance sensor failed");
    }

    // distanceSensor.setDistanceModeShort();
    distanceSensor.setDistanceModeLong();
    // timing budget default 50,  70 : 정확도 증진, 속도는 저하
    distanceSensor.setTimingBudgetInMs(50);
    // measure periodically. Intermeasurement period must be >/= timing budget.
    distanceSensor.setIntermeasurementPeriod(100);
    distanceSensor.startRanging(); // Start once

    flow.readMotionCount(&deltaX, &deltaY);   // setup 동안 쌓인 이동량 버림
    lastFlowTime = millis();
}

void loop(void) {

    if (millis() - lastFlowTime < FLOW_PERIOD_MS) return;
    lastFlowTime += FLOW_PERIOD_MS;

    // Get motion count since last call
    flow.readMotionCount(&deltaX, &deltaY);

    deltaX = constrain((int32_t)deltaX * FLOW_SCALE, -FLOW_LIMIT, FLOW_LIMIT);
    deltaY = constrain(-(int32_t)deltaY * FLOW_SCALE, -FLOW_LIMIT, FLOW_LIMIT);

    // 버그 수정: 측정이 끝날 때까지 기다리지 않음 (기다리면 광류 갱신이 약 10Hz로 떨어짐)
    if (distanceSensor.checkForDataReady()) {
        //byte rangeStatus = distanceSensor.getRangeStatus();

        //Get the result of the measurement from the sensor
        distance = distanceSensor.getDistance();
        distanceSensor.clearInterrupt();

        distance = distance / 10;     // mm -> cm (Serial 패킷으로 Nano 에 전송)
    }

#if DEBUG_TEXT
    Serial.print(deltaX);Serial.print("\t");
    Serial.print(deltaY);Serial.print("\t");
    Serial.println(distance);
#else
    sendOptflowPacket(deltaX, deltaY, distance);
#endif
}
