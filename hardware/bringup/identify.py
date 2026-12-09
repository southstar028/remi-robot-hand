"""어느 자리의 서보가 몇 번 ID인지 확인 — 지정한 서보 하나만 ±10° 살짝 3번 흔든다.
  python identify.py 1
움직인 혼이 설명서상 그 ID 자리(검지면 ID 1 / ID 2 위치)인지 눈으로 비교."""
import sys, time
import numpy as np
from servo_bus import connect, OFFSET_DEG

if len(sys.argv) < 2:
    sys.exit("사용법: python identify.py <ID>   예) python identify.py 2")
sid = int(sys.argv[1])
c = connect()
if not c.ping(sid):
    sys.exit(f"ID {sid} 응답 없음")
base = OFFSET_DEG.get(sid, 0.0)
c.write_torque_enable(sid, 1)
c.write_goal_speed(sid, 2)
try:
    for _ in range(3):
        c.write_goal_position(sid, np.deg2rad(base + 10)); time.sleep(0.8)
        c.write_goal_position(sid, np.deg2rad(base - 10)); time.sleep(0.8)
finally:
    c.write_goal_position(sid, np.deg2rad(base)); time.sleep(0.8)
    c.write_torque_enable(sid, 2)
print(f"ID {sid} 흔들기 끝 — 방금 움직인 혼 위치를 확인하세요")
