// REMI bring-up: XIAO ESP32-C3 = USB(PC) <-> 서보 버스(UART 1Mbps) 중계기
// 이걸 올리면 PC에서 rustypot / Feetech FD 로 서보를 직접 제어할 수 있다.
//
// Arduino IDE 설정
//   보드: XIAO_ESP32C3  (Boards Manager: "esp32 by Espressif Systems")
//   Tools > USB CDC On Boot: Enabled   <- 이거 안 켜면 PC에 COM 포트가 안 뜬다
// 보드 설정(Seeed 위키): XIAO를 보드에 꽂는 UART 모드 = 앞면 2핀 점퍼캡 "없음"(기본값)
// 핀: XIAO D7 = RX, D6 = TX (보드 TX/RX와 교차 연결 — 꽂으면 자동)

const uint32_t BUS_BAUD = 1000000;  // SCS0009 기본 1Mbps
uint8_t buf[256];

void setup() {
  Serial.begin(BUS_BAUD);                        // USB CDC (속도값은 무시됨)
  Serial1.begin(BUS_BAUD, SERIAL_8N1, D7, D6);   // RX=D7, TX=D6
}

void loop() {
  int n = Serial.available();
  if (n > 0) {
    n = Serial.readBytes(buf, min(n, (int)sizeof(buf)));
    Serial1.write(buf, n);
  }
  n = Serial1.available();
  if (n > 0) {
    n = Serial1.readBytes(buf, min(n, (int)sizeof(buf)));
    Serial.write(buf, n);
  }
}
