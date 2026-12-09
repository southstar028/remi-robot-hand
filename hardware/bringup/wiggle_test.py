"""3단계: 손가락 하나 살살 굽혔다 펴기 (조립 직후 확인용).
  python wiggle_test.py Index        (기본 ±25°)
  python wiggle_test.py Index 45     (각도 지정, 최대 90)
공식 FingerTest 는 ±90°/최대속도 — 첫 테스트로는 위험해서 기본 ±25°/느리게로 낮췄다.
움직이는 것 확인 후 AMP_DEG 를 조금씩 올린다. 걸리는 소리 나면 바로 Ctrl+C."""
import sys, time
import numpy as np
from servo_bus import connect, FINGERS, OFFSET_DEG

name = sys.argv[1] if len(sys.argv) > 1 else "Index"
AMP_DEG = float(sys.argv[2]) if len(sys.argv) > 2 else 25   # python wiggle_test.py Index 45
if not 0 < AMP_DEG <= 90:
    sys.exit("각도는 0 초과 ~ 90 이하 (공식 테스트 최대 ±90°)")
m1, m2 = FINGERS[name]
c = connect()
missing = [sid for sid in (m1, m2) if not c.ping(sid)]
if missing:
    sys.exit(f"{name}(ID {m1}·{m2}) 중 ID {missing} 응답 없음 — 이 손가락 서보가 허브에 꽂혔는지·어댑터 전원 확인 → python scan_servos.py")
for sid in (m1, m2):
    c.write_torque_enable(sid, 1)
    c.write_goal_speed(sid, 2)

def go(a1, a2):
    c.write_goal_position(m1, np.deg2rad(OFFSET_DEG.get(m1, 0.0) + a1))
    c.write_goal_position(m2, np.deg2rad(OFFSET_DEG.get(m2, 0.0) + a2))

try:
    for _ in range(3):
        go(+AMP_DEG, -AMP_DEG); time.sleep(1.5)   # 굽힘 (두 서보 반대 방향)
        go(0, 0);               time.sleep(1.5)   # 중립
    print("OK")
finally:
    go(0, 0); time.sleep(1.0)
    for sid in (m1, m2):
        c.write_torque_enable(sid, 2)
