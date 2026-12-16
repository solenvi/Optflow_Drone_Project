
#ifdef SONAR     // -> Lidar로 변경

// 거리 값은 Pro Mini(Atk_3901)가 광류와 같은 Serial 패킷으로 보냄
// 패킷 수신은 OpticalFlow.ino 의 Optflow_receive() 에서 처리 (of_rx_range, of_rx_time)
#ifndef OPTFLOW
  #error "SONAR 는 OPTFLOW 의 Serial 수신 코드를 사용하므로 OPTFLOW 도 켜야 함"
#endif

#define SONAR_MAX_CM  255   // 예전 PWM 방식의 최대값과 같게 유지 (고도 융합 동작이 바뀌지 않도록)

void initSonar() {     // 4번 핀은 더 이상 사용하지 않음 (Serial 수신으로 변경)
}

inline void sonarUpdate() {

  // 최근 패킷이 없으면 0 (예전 PWM 방식에서 신호가 끊겼을 때와 같은 동작)
  if (Optflow_dataOk()) {
    sonarAlt = (of_rx_range > SONAR_MAX_CM) ? SONAR_MAX_CM : of_rx_range;
  } else {
    sonarAlt = 0;
  }

  if ( sonarAlt > 80 && sonarAlt < 110 ) {
    digitalWrite (7, HIGH);
  } else {
    digitalWrite (7, LOW);
  }

}

#endif
