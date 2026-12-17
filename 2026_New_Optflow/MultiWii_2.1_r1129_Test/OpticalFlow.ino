/* Optical flow	sensor reading and calculations	*/
/* (c) alexmos 2012	*/

#ifdef OPTFLOW

static int16_t sum_dx  = 0, sum_dy = 0; // sensor's row data accumulators

// ---- Pro Mini 로부터 Serial(MSP 패킷)로 받은 광류 데이터 ----
// 패킷은 Serial.ino 의 MSP 파서가 받아서 체크섬 검사 후 Optflow_receive() 를 호출함
#define OF_RX_TIMEOUT_MS  100     // 이 시간 동안 패킷이 없으면 광류 보정값을 0 으로 (센서 끊김 대비)

static int16_t  of_rx_dx = 0, of_rx_dy = 0;   // Pro Mini 가 보낸 이동량 (-200 ~ 200)
static uint16_t of_rx_range = 0;              // Pro Mini 가 보낸 거리 (cm) - Sonar.ino 에서 사용
static uint32_t of_rx_time = 0;               // 마지막 패킷 수신 시각 (ms)
static uint8_t  of_rx_ok = 0;                 // 한 번이라도 수신했는지

// ---- 광류 P / I 이득과 필터 ( config.h 에서 설정, 없으면 예전과 같은 동작 ) ----
#ifndef OF_P_PERCENT
  #define OF_P_PERCENT   100      // 즉시 반응 보정(P) 크기 %
#endif
#ifndef OF_I_PERCENT
  #define OF_I_PERCENT   100      // 위치 누적 보정(I) 크기 % ( 100 = 예전 I / 1000 )
#endif
#ifndef OF_I_LIMIT
  #define OF_I_LIMIT     20000    // 위치 누적 한계 ( 20000 x I 100% = 최대 2도 )
#endif
#ifndef OF_FILTER
  #define OF_FILTER      1        // 광류 평균 필터 : 1 = 끔, 2 / 4 / 8 = 클수록 부드럽지만 반응 느림
#endif
static int32_t of_filt_dx = 0, of_filt_dy = 0;   // 필터 상태 ( x16 고정소수점 )

inline void initOptflow() {     // 5, 6번 핀은 더 이상 사용하지 않음 (Serial 수신으로 변경)
}

uint8_t Optflow_dataOk() {      // 최근 OF_RX_TIMEOUT_MS 안에 Pro Mini 패킷을 받았는지
  return of_rx_ok && (millis() - of_rx_time) < OF_RX_TIMEOUT_MS;
}

void Optflow_receive() {        // Serial.ino 의 evaluateCommand() 에서 호출 (MSP_SET_OPTFLOW)
  int16_t dx  = read16();
  int16_t dy  = read16();
  of_rx_range = read16();

  // 평균 필터 ( 지수 이동 평균, 패킷 1개마다 1번 ) : 순간적으로 튀는 값이 P 항에 바로 들어가지 않게 함
  if (!Optflow_dataOk()) {                 // 데이터가 끊겼다 다시 들어오면 필터를 새 값으로 시작
    of_filt_dx = (int32_t)dx << 4;
    of_filt_dy = (int32_t)dy << 4;
  } else {
    of_filt_dx += (((int32_t)dx << 4) - of_filt_dx) / OF_FILTER;
    of_filt_dy += (((int32_t)dy << 4) - of_filt_dy) / OF_FILTER;
  }
  of_rx_dx    = of_filt_dx / 16;
  of_rx_dy    = of_filt_dy / 16;

  of_rx_time  = millis();
  of_rx_ok    = 1;
}
   
// ------------------------------------------------------------------
// 광류 위치 유지 ( 기체 좌표계 기준 )
//
// 광류 센서는 기체에 붙어 있으므로 측정값은 처음부터 "기체 기준" (앞/뒤, 좌/우) 속도임.
// 따라서 나침반 heading 으로 회전시키지 않고 그대로 롤/피치 보정에 사용함.
// ( 예전 코드는 GPS 코드를 참고해 heading 으로 회전시켰는데, GPS 는 지구 기준(위도/경도)
//   이라 회전이 필요하지만 광류는 필요 없음. 회전시키면 기체가 바라보는 방향에 따라
//   보정 방향이 틀어지고, 특히 남쪽(180도) 근처에서는 앞뒤/좌우 보정이 모두 반대가 됨 )
//
// 부호 설정: 아래 값은 예전 코드가 heading = 0 일 때와 같은 동작. 기체 장착 방향에 따라
// 반대일 수 있으므로 반드시 OF_DEBUG_TX 로 벤치 점검 후 비행할 것.
//   OF_SIGN_FWD   : 기체를 앞으로 밀었을 때 vF 가 + 가 되도록 ( 1 또는 -1 )
//   OF_SIGN_RIGHT : 기체를 오른쪽으로 밀었을 때 vR 가 + 가 되도록 ( 1 또는 -1 )
//   OF_SWAP_XY    : 앞으로 밀었는데 vR 이 변하면 (센서가 90도 돌아간 장착) 정의할 것. 축을 바꾼 뒤 부호를 다시 점검
// ------------------------------------------------------------------
#ifndef OF_SIGN_FWD
  #define OF_SIGN_FWD     1
#endif
#ifndef OF_SIGN_RIGHT
  #define OF_SIGN_RIGHT  -1
#endif
// 기체 기울기(자이로) 보정, 단위 % ( 0 = 사용 안 함 )
// 기체가 제자리에서 기울기만 해도 바닥이 움직이는 것처럼 보이는 것을 빼 줌.
// 튜닝: 프로펠러 없이 기체를 제자리에서 롤/피치로 흔들면서 vF, vR 이 0 근처가 되도록 조정
#ifndef OF_GYRO_COMP_ROLL
  #define OF_GYRO_COMP_ROLL   0
#endif
#ifndef OF_GYRO_COMP_PITCH
  #define OF_GYRO_COMP_PITCH  0
#endif
// 카메라 위치(레버암) 보정 : 카메라가 기체 중심에서 앞쪽에 있으면, 기체가 제자리에서 요(YAW) 회전만 해도
// 카메라는 옆으로 이동하므로 좌우로 움직인 것처럼 읽힘. 이 값을 요 각속도로 빼 줌.
//   - 가짜 좌우 속도 = 요 각속도 x 카메라 거리 / 고도  이므로 고도(sonarAlt)로 나눠서 자동 조정
//   - 단위 : 고도 100cm 기준 % ( 0 = 끔 ), 부호는 벤치 점검으로 결정
//   - 롤/피치 회전은 앞쪽 카메라를 위아래로만 움직이므로 보정 필요 없음
#ifndef OF_YAW_COMP
  #define OF_YAW_COMP  0
#endif
#define OF_YAW_COMP_MIN_ALT  30     // 이보다 낮은 고도(cm)에서는 30cm 로 계산 ( 0 으로 나누기 / 과보정 방지 )

/* PID calculations. Outputs optflow_angle[ROLL],  optflow_angle[PITCH] */
inline void Optflow_update() {
  static int16_t optflowErrorI[2] = { 0, 0 };   // [ROLL] = 오른쪽 이동량 누적, [PITCH] = 앞쪽 이동량 누적
  static int16_t prevHeading = 0;
  static int8_t optflowUse = 0;
  int8_t axis;

  // Read sensors ( 모드와 상관없이 읽음 : 벤치 점검 출력용 )
  Optflow_read();                     // optflow_pos[ROLL] = 오른쪽 속도, optflow_pos[PITCH] = 앞쪽 속도

  #ifdef OF_DEBUG_TX
    Optflow_debugTx();
  #endif

  // enable OPTFLOW only in LEVEL mode and if GPS is not used
  if(f.ANGLE_MODE ==  1 && optflowMode == 1) {
    // init first time mode enabled
    if(!optflowUse) {
      optflowErrorI[0] = 0; optflowErrorI[1] = 0;
      prevHeading = heading;
      optflowUse = 1;
      return;
    }

    // 기수 방향(yaw)이 바뀌면 누적 위치(I)도 같이 회전시켜, 처음 위치로 돌아가도록 함
    #ifdef OF_ROTATE_I
      int16_t dif = heading - prevHeading;
      if (dif <= - 180) dif += 360;
      else if (dif >= + 180) dif -= 360;

      if(abs(dif) > 5) { // rotate by 5-degree steps
        rotate16(optflowErrorI, dif * 10);
        prevHeading = heading;
      }
    #endif

    // Use sensor only inside DEADBAND - 즉, Roll과 Pitch 스틱이 중립 위치인 경우
    if(abs(rcCommand[ROLL]) < OF_DEADBAND && abs(rcCommand[PITCH]) < OF_DEADBAND) {
      for(axis=0; axis<2; axis++) {      // axis : ROLL(0), PITCH(1) - 측정값과 보정값의 축이 같음
        // 스틱이 중립에서 멀수록 보정을 약하게
        int16_t vel = (int32_t)optflow_pos[axis] * (OF_DEADBAND - abs(rcCommand[axis])) / OF_DEADBAND;

        optflowErrorI[axis] = constrain((int32_t)optflowErrorI[axis] + vel, -OF_I_LIMIT, OF_I_LIMIT);   // 위치 (속도 누적)

        // 움직이는 반대 방향으로 기울임 : 앞으로 흐르면 PITCH 를 뒤로(-), 오른쪽으로 흐르면 ROLL 을 왼쪽으로(-)
        optflow_angle[axis] = -(int16_t)((int32_t)vel * OF_P_PERCENT / 100);
      }
    } else {
      optflow_angle[0] = 0; optflow_angle[1] = 0;
    }

    // Apply I-term unconditionally ( OF_I_PERCENT 100 = 예전과 같은 이득 : I / 1000 )
    for(axis=0; axis<2; axis++) {
      optflow_angle[axis] = constrain(optflow_angle[axis] - (int16_t)((int32_t)optflowErrorI[axis] * OF_I_PERCENT / 100000), -300, 300);
    }

  } else if(optflowUse) { // switch mode off
    optflow_angle[0] = 0; optflow_angle[1] = 0;
    optflowUse = 0;
  }
}

inline void	Optflow_read() {

  int16_t dx = 0, dy = 0;
  if (Optflow_dataOk()) {   // 최근 데이터만 사용
    dx = of_rx_dx;
    dy = of_rx_dy;
  }

  // 예전 PWM 방식과 같은 크기를 유지하기 위한 변환 ( aux2_tmp 튜닝 값을 그대로 사용 )
  // 예전: map(pulseIn(), 0, 2000, 0, 255) - 65  =  delta * 0.325  =  delta * 13 / 40
  #ifdef OF_SWAP_XY      // 센서가 90도 돌아가 장착된 경우 : 앞뒤 <-> 좌우 축 교환
    int16_t fwd   = OF_SIGN_FWD   * (int16_t)((int32_t)dy * 13 / 40);   // 앞쪽 속도 (Pro Mini deltaY)
    int16_t right = OF_SIGN_RIGHT * (int16_t)((int32_t)dx * 13 / 40);   // 오른쪽 속도 (Pro Mini deltaX)
  #else
    int16_t fwd   = OF_SIGN_FWD   * (int16_t)((int32_t)dx * 13 / 40);   // 앞쪽 속도 (Pro Mini deltaX)
    int16_t right = OF_SIGN_RIGHT * (int16_t)((int32_t)dy * 13 / 40);   // 오른쪽 속도 (Pro Mini deltaY)
  #endif

  // 기울기(자이로) 보정
  fwd   -= (int16_t)((int32_t)gyroData[PITCH] * OF_GYRO_COMP_PITCH / 100);
  right -= (int16_t)((int32_t)gyroData[ROLL]  * OF_GYRO_COMP_ROLL  / 100);

  // 카메라 위치(레버암) 보정 : 요 회전 시 생기는 가짜 좌우 속도 제거 ( 고도가 높을수록 작아짐 )
  #if OF_YAW_COMP != 0
    int16_t alt = sonarAlt < OF_YAW_COMP_MIN_ALT ? OF_YAW_COMP_MIN_ALT : sonarAlt;
    right -= (int16_t)((int32_t)gyroData[YAW] * OF_YAW_COMP / alt);
  #endif

  optflow_pos[PITCH] = aux2_tmp * fwd;
  optflow_pos[ROLL]  = aux2_tmp * right;

}

#ifdef OF_DEBUG_TX
// 벤치 점검용 : 시동 꺼진 상태에서만 100ms 마다 Nano TX(USB)로 글자 출력
// 형식 : "OF vF vR aR aP alt"   vF/vR = 앞/오른쪽 속도, aR/aP = 롤/피치 보정값, alt = 거리(cm)
// MultiWii 의 송신 버퍼(인터럽트)를 사용하므로 루프를 멈추지 않음
// 주의 : 켜 놓으면 MultiWiiConf 통신과 섞이므로 점검이 끝나면 config.h 에서 다시 끌 것
static void ofDebugInt(int16_t v) {
  char buf[8];
  itoa(v, buf, 10);
  for (char *p = buf; *p; p++) serialize8(*p);
  serialize8(' ');
}

inline void Optflow_debugTx() {
  static uint32_t last = 0;
  if (f.ARMED) return;
  if (millis() - last < 100) return;
  last = millis();
  if (serialTxFree() < 40) return;      // 송신 버퍼가 차 있으면 이번 출력은 건너뜀
  serialize8('O'); serialize8('F'); serialize8(' ');
  ofDebugInt(optflow_pos[PITCH]);
  ofDebugInt(optflow_pos[ROLL]);
  ofDebugInt(optflow_angle[ROLL]);
  ofDebugInt(optflow_angle[PITCH]);
  ofDebugInt(sonarAlt);
  serialize8('\r'); serialize8('\n');
  UartSendData();
}
#endif

inline void rotate16(int16_t *V, int16_t delta) {
  int16_t tmp = V[0];
  V[0]-= (int16_t)( ((int32_t)delta) * V[1] / 573);
  V[1]+= (int16_t)( ((int32_t)delta) * tmp / 573); 
}

#endif
