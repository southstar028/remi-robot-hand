"""잡기 시험 1회 — 손가락 4개를 같은 굽힘 각도로 닫고, 정해진 시간 유지 후 편다.
  python grasp.py            (닫기 70°, 유지 5초)
  python grasp.py 80 5       (닫기 80°, 유지 5초)
  python grasp.py 70 8 5     (Enter 후 5초 기다렸다 닫기 — 촬영용)
유지 시간 안에 받침을 치우고 3초 버티면 성공 (실험 규칙 기준). 8개 서보 전부 연결 후 실행.
Ctrl+C 로 중단하면 펴고 토크를 끈다."""
import sys, time
import numpy as np
from servo_bus import connect, FINGERS, OFFSET_DEG

close_deg = float(sys.argv[1]) if len(sys.argv) > 1 else 70.0
hold_s = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
delay_s = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0   # python grasp.py 70 8 5 → Enter 후 5초 뒤 닫기
if not 0 <= delay_s <= 30:
    sys.exit("대기 시간은 0 ~ 30초")
if not 0 <= close_deg <= 90:
    sys.exit("닫기 각도는 0 ~ 90")
if not 0 < hold_s <= 8:
    sys.exit("유지 시간은 8초 이하 (서보 과열 방지)")

c = connect()
ids = [sid for pair in FINGERS.values() for sid in pair]
missing = [sid for sid in ids if not c.ping(sid)]
if missing:
    sys.exit(f"ID {missing} 응답 없음 — 8개 전부 연결·어댑터 전원 확인 → python scan_servos.py")
for sid in ids:
    c.write_torque_enable(sid, 1)
    c.write_goal_speed(sid, 3)


def hand(deg):
    for m1, m2 in FINGERS.values():
        c.write_goal_position(m1, np.deg2rad(OFFSET_DEG.get(m1, 0.0) + deg))   # 두 서보 대칭 → 부호 반대
        c.write_goal_position(m2, np.deg2rad(OFFSET_DEG.get(m2, 0.0) - deg))


try:
    hand(-30); time.sleep(1.5)
    input("물체를 받침대에 놓고 Enter → 손이 닫힙니다 ")
    for t in range(int(delay_s), 0, -1):          # 양손이 바쁠 때(촬영 등) 닫히기 전 대기
        print(f"{t}초 뒤 닫힘", flush=True); time.sleep(1)
    hand(close_deg)
    for t in range(int(hold_s), 0, -1):
        print(f"유지 {t}초 — 받침 치우기", flush=True); time.sleep(1)
    print("성공/실패를 기록하세요")
except KeyboardInterrupt:
    print("\n중단")
finally:
    hand(-30); time.sleep(1.5)
    for sid in ids:
        c.write_torque_enable(sid, 2)
    print("펴기 · 토크 OFF")
