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

// 광류 출력 주기. 예전 코드는 거리 센서(100ms)를 기다리느라 약 100ms마다 출력했음.
// 이제 거리 센서를 기다리지 않고 FLOW_PERIOD_MS 마다 광류를 출력함.
#define FLOW_PERIOD_MS   20
// 예전 100ms 기준과 같은 출력 크기를 유지하기 위한 배율 (비행제어기의 aux2_tmp 튜닝 값을 그대로 쓰기 위함)
#define FLOW_SCALE       (100 / FLOW_PERIOD_MS)

int16_t deltaX,deltaY;
unsigned int distance = 0;
unsigned long lastFlowTime = 0;

void setup(void) {
  
    Serial.begin(115200);
        
    pinMode(5,OUTPUT);    // deltaX
    pinMode(6,OUTPUT);    // deltaY
    pinMode(9,OUTPUT);    // range
    pinMode(LED_BUILTIN, OUTPUT);  // 삭제하면 출력값이 나오지 않음 : 이유?

    if (!flow.begin()) {
      Serial.println("Initialization of the flow sensor failed");
      while(1) { }
    }
    
    Wire.begin();
    
    while (!Serial);   // 버그 수정: ';' 누락으로 아래 if 문이 while 몸체가 되어 begin()이 호출되지 않았음

    if (distanceSensor.begin() == 0) { // Begin returns 0 on a good init
        Serial.println("Sensor online!");
    } else {
        Serial.println("Initialization of the distance sensor failed");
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

    deltaX = constrain((int32_t)deltaX * FLOW_SCALE, -200, 200);
    int outX = map(deltaX, -200, 200, 0, 255);

    deltaY = constrain(-(int32_t)deltaY * FLOW_SCALE, -200, 200);
    int outY = map(deltaY, -200, 200, 0, 255);

    analogWrite(5, outX);
    analogWrite(6, outY);

    // 버그 수정: 측정이 끝날 때까지 기다리지 않음 (기다리면 광류 갱신이 약 10Hz로 떨어짐)
    if (distanceSensor.checkForDataReady()) {
        //byte rangeStatus = distanceSensor.getRangeStatus();

        //Get the result of the measurement from the sensor
        distance = distanceSensor.getDistance();
        distanceSensor.clearInterrupt();

        distance = distance / 10;
        // 버그 수정: analogWrite는 8비트라서 255cm 초과 값이 0부터 다시 시작했음
        if (distance > 255) distance = 255;
        analogWrite(9, distance);
    }

    Serial.print(deltaX);Serial.print("\t");
    Serial.print(deltaY);Serial.print("\t");
    Serial.println(distance);
}
