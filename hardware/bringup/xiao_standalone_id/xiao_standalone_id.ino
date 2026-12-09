// REMI 플랜 B: PC 중계가 안 될 때 XIAO 혼자 서보 스캔 / ID 변경 / 중립(512) 이동
// 라이브러리: Arduino Library Manager에서 "SCServo" 설치 (Seeed 위키 예제와 같은 SCServo.h)
// 사용: 시리얼 모니터(115200, 줄끝=Newline)에 명령 입력
//   s        -> ID 0~20 스캔
//   i 1 3    -> ID 1 을 3 으로 변경  (⚠️ 버스에 서보 1개만 꽂고 할 것)
//   c 3      -> ID 3 을 중립(512)으로 이동 후 유지
// ⚠️ 컴파일은 아침에 실제로 확인 필요 (SCSCL 클래스 = SCS 시리즈용)
#include <SCServo.h>

SCSCL sc;

void setup() {
  Serial.begin(115200);
  Serial1.begin(1000000, SERIAL_8N1, D7, D6);
  sc.pSerial = &Serial1;
  delay(1000);
  Serial.println("REMI standalone: s | i <old> <new> | c <id>");
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line == "s") {
    for (int id = 0; id <= 20; id++) {
      if (sc.Ping(id) != -1) { Serial.print("found ID "); Serial.println(id); }
    }
    Serial.println("scan done");
  } else if (line.startsWith("i ")) {
    int a, b;
    if (sscanf(line.c_str(), "i %d %d", &a, &b) == 2) {
      sc.unLockEprom(a);
      sc.writeByte(a, SCSCL_ID, b);
      sc.LockEprom(b);
      Serial.print("ID "); Serial.print(a); Serial.print(" -> "); Serial.println(b);
    }
  } else if (line.startsWith("c ")) {
    int id = line.substring(2).toInt();
    sc.EnableTorque(id, 1);
    sc.WritePos(id, 512, 0, 300);   // 0~1023 중 512 = 중립, 느린 속도
    Serial.print("center ID "); Serial.println(id);
  }
}
