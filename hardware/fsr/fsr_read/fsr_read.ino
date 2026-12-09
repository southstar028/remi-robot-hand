// 힘센서(FSR 400) 4개 값 읽기 — 아두이노 나노 (11/13, 아직 실물 미시험)
//
// 연결 (센서마다 똑같이):
//   센서 한쪽 다리 → 5V
//   다른 쪽 다리 → 아날로그 핀, 그리고 같은 줄에서 10kΩ 저항을 거쳐 GND
//   핀: A0 검지 · A1 중지 · A2 약지 · A3 엄지
//
// 보기: 아두이노 IDE → 도구 → 시리얼 플로터(또는 모니터), 115200
//   숫자 0~1023. 안 누르면 0 근처, 세게 누를수록 커짐 (힘과 정비례는 아님 → 주방저울로 보정표 만들기)
//   출력 예: Index:12,Middle:0,Ring:3,Thumb:250

const int PINS[4] = {A0, A1, A2, A3};
const char *NAMES[4] = {"Index", "Middle", "Ring", "Thumb"};

void setup() {
  Serial.begin(115200);
}

void loop() {
  for (int i = 0; i < 4; i++) {
    if (i > 0) Serial.print(',');
    Serial.print(NAMES[i]);
    Serial.print(':');
    Serial.print(analogRead(PINS[i]));
  }
  Serial.println();
  delay(20);  // 1초에 약 50번
}
