"""손가락 하나를 원하는 굽힘 각도로 보내고 유지.
  python pose.py Thumb open      → 펴기  (공식 OpenFinger 와 같은 −30°)
  python pose.py Thumb close     → 닫기  (+90°)
  python pose.py Thumb 0         → 중립
  python pose.py Thumb 45        → 원하는 각도 (−30 ~ 90)
각도 부호: + 굽힘(손바닥 쪽), − 펴기. Ctrl+C 로 종료하면 토크를 끈다."""
import sys, time
import numpy as np
from servo_bus import connect, FINGERS, OFFSET_DEG

if len(sys.argv) < 3:
    sys.exit("사용법: python pose.py <Index|Middle|Ring|Thumb> <open|close|각도>")
name, arg = sys.argv[1], sys.argv[2].lower()
deg = {"open": -30.0, "close": 90.0}.get(arg)
if deg is None:
    deg = float(arg)
if not -30 <= deg <= 90:
    sys.exit("각도는 −30(펴기) ~ 90(닫기) 사이")
m1, m2 = FINGERS[name]
c = connect()
missing = [sid for sid in (m1, m2) if not c.ping(sid)]
if missing:
    sys.exit(f"{name}(ID {m1}·{m2}) 중 ID {missing} 응답 없음 — 허브 연결·어댑터 전원 확인")
for sid in (m1, m2):
    c.write_torque_enable(sid, 1)
    c.write_goal_speed(sid, 2)
c.write_goal_position(m1, np.deg2rad(OFFSET_DEG.get(m1, 0.0) + deg))   # 두 서보 대칭 → 부호 반대
c.write_goal_position(m2, np.deg2rad(OFFSET_DEG.get(m2, 0.0) - deg))
print(f"{name} {deg:+.0f}° 유지 중 — Ctrl+C 로 종료(토크 OFF)")
try:
    while True:
        time.sleep(0.5)
except KeyboardInterrupt:
    for sid in (m1, m2):
        c.write_torque_enable(sid, 2)
    print("토크 OFF")
