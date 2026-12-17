
#define SERIAL_SUM_PPM         ROLL,PITCH,THROTTLE,YAW,AUX1,AUX2,AUX3,AUX4     //For PPM

// MINTHROTTLE 값으로 시동 시 4개의 모터 회전 여부가 결정됨
// 송신기 값과 달라도 됨. MINCMD 보다는 높게해야 시동시 모터회전함
#define MINTHROTTLE 1050    //1110 for FB9
 
#define MAXTHROTTLE 1900    //1900 for FB9

#define MINCOMMAND  1000

#define I2C_SPEED 400000L   //400kHz fast mode, it works only with some WMP clones

#define GY_86               // Chinese 10 DOF with  MPU6050 HMC5883L MS5611, LLC

#define YAW_DIRECTION 1
#define DEADBAND 6           // 스틱 중립 ±6us 를 0 으로 (중립 오차로 인한 요 회전, 광류 보정 꺼짐 방지)

#define SONAR_BARO_FUSION              //mix sonar value with baro
#define SONAR_BARO_FUSION_LC  130      //130 for FB9   //cm, low cut, below = full sonar
#define SONAR_BARO_FUSION_HC  300      //200    //300       //cm, high cut, above = full baro
#define SONAR_BARO_FUSION_RATIO 0.0    //0.0-1.0 amount of each sensor value, 0 = proportionnel between LC and HC

// ---- 광류 위치 유지 튜닝 : A / B 중 하나만 켜고 비교 ----
// A : 이전 방식 ( OF_DEADBAND 를 작게 해서 P 를 간접적으로 약하게 함 ) - 움찔거림 있음
//#define OF_DEADBAND     2     // 5  15  50
//#define OF_P_PERCENT  100     // 즉시 반응 보정(P) 크기 %
//#define OF_I_PERCENT  100     // 위치 누적 보정(I) 크기 % ( 100 = 예전과 같음 )
//#define OF_FILTER       1     // 광류 평균 필터 1 = 끔
// B : 현재 방식 ( OF_DEADBAND 는 원래 목적대로, P 를 직접 정하고 필터로 튀는 값 완화 ) - 비행 확인: 움찔거림 없음
#define OF_DEADBAND     8
#define OF_P_PERCENT   70     // 50 -> 70 ( 50 은 덜 붙잡는 느낌 )
#define OF_I_PERCENT  150     // 100 -> 150
#define OF_FILTER       2     // 2 / 4 / 8 : 클수록 부드럽지만 반응 느림
//#define OF_I_LIMIT  20000     // 위치 누적 한계 ( I 100% 에서 최대 2도, 32000 이하로 )
#define OF_ROTATE_I
//#define OF_DEBUG_TX      // 벤치 점검용: 시동 꺼진 상태에서 광류 값을 Nano USB 로 출력 (점검 후 반드시 끌 것)
#define OF_SWAP_XY            // 센서가 90도 돌아가 장착됨: 앞으로 밀 때 vR 이 변해서 축 교환 (벤치 점검 결과)
#define OF_SIGN_FWD    -1     // 기체를 앞으로 밀었을 때 OF 출력의 vF 가 + 가 되도록 ( 1 / -1 )
#define OF_SIGN_RIGHT  -1     // 기체를 오른쪽으로 밀었을 때 vR 가 + 가 되도록 ( 1 / -1 )
#define OF_GYRO_COMP_ROLL   0 // 기울기 보정 % ( 0 = 끔 )
#define OF_GYRO_COMP_PITCH  0
#define OF_YAW_COMP         0 // 카메라 위치 보정 ( 카메라가 중심에서 앞쪽 10cm ), 고도 100cm 기준 %, 0 = 끔
//#define NAV_SLEW_RATE 50   // 출력 신호가 입력 신호에 따라가는 비율 - 너무 높으면 Overshoot

#define ALLOW_ARM_DISARM_VIA_TX_YAW

#define SERIAL0_COM_SPEED 115200

#define MAG_DECLINIATION  0.0f

//#define MPU6050_LPF_256HZ       // for FB 13 // Less Stable for FB9 - Baro 시 Drop or Up
//#define MPU6050_LPF_188HZ
//#define MPU6050_LPF_98HZ      // Good for FB9
#define MPU6050_LPF_42HZ      // Good more Stable for FB9
//#define MPU6050_LPF_20HZ      // slightly Unstable
//#define MPU6050_LPF_10HZ      // Oscillation - Unstable !!!

#define VBAT              // uncomment this line to activate the vbat code
#define VBATSCALE     127 // change this value if readed Battery voltage is different than real voltage
#define VBATNOMINAL   126 // 12,6V full battery nominal voltage
#define VBATLEVEL1_3S 107 // 10,7V
#define VBATLEVEL2_3S 103 // 10,3V
#define VBATLEVEL3_3S 99  // 9.9V
#define VBATLEVEL4_3S 93  // 9.3V - if vbat ever goes below this value, permanent alarm is triggered
#define NO_VBAT       16 // Avoid beeping without any battery

//#define MOTOR_STOP

#define MIDRC 1500

#define ESC_CALIB_LOW  MINCOMMAND
#define ESC_CALIB_HIGH 2000
//#define ESC_CALIB_CANNOT_FLY  // for PWM, not for PPM

#define VBATFREQ 6       // to read battery voltage - keep equal to PSENSORFREQ unless you know what you are doing
