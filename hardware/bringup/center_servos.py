"""2단계: 지정 서보를 중립(0°)으로 보내고 유지 — 손가락 조립할 때 켜 두는 스크립트.
  python center_servos.py 1 2        (검지 서보 두 개)
Ctrl+C 로 종료하면 토크를 끈다.
공식 AmazingHand_Hand_FingerMiddlePos.py 와 같은 동작 (속도만 느리게)."""
import sys, time
import numpy as np
from servo_bus import connect, read_pos, OFFSET_DEG

ids = [int(x) for x in sys.argv[1:]] or [1, 2]

c = connect()
for sid in ids:
    c.write_torque_enable(sid, 1)   # 1=On, 2=Off, 3=Free (공식 예제 주석 기준)
    c.write_goal_speed(sid, 2)      # 느리게 (공식 예제 최대=6)
try:
    while True:
        for sid in ids:
            c.write_goal_position(sid, np.deg2rad(OFFSET_DEG.get(sid, 0.0)))
        status = []
        for sid in ids:
            p = read_pos(c, sid)
            status.append(f"ID {sid}: " + ("응답 없음" if p is None else f"{np.rad2deg(p):6.1f}°"))
        print("  |  ".join(status) + "   (목표 0°, Ctrl+C 종료)", end="\r", flush=True)
        time.sleep(0.5)
except KeyboardInterrupt:
    for sid in ids:
        c.write_torque_enable(sid, 2)
    print("토크 OFF")
