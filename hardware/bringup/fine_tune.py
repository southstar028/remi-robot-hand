"""4단계: 중립 미세조정 (조립설명서 Step 3 Fine tuning, p.23) — 대화형.
  python fine_tune.py Index
손가락을 '닫힘'(중립 ±90°, 공식 FingerTest 와 같은 자세)으로 천천히 보내고 붙잡고 있는다.
닫힌 상태에서 두 혼이 서보 몸통 중앙선(세로)과 일직선인지 보고, 그 자리에서 보정값을 바꾼다:
  2 +3   → ID 2 보정을 +3° 더함 (바로 움직임)
  1 -2   → ID 1 보정을 −2° 더함
  q      → 끝내기 (최종 보정값 출력 → servo_bus.py 의 OFFSET_DEG 에 옮겨 적기)
대칭 장착이라 +/− 방향이 직관적이지 않다 → 넣어 보고 나빠지면 반대로 (설명서 권장)."""
import sys, time
import numpy as np
from servo_bus import connect, read_pos, FINGERS, OFFSET_DEG

name = sys.argv[1] if len(sys.argv) > 1 else "Index"
CLOSE_DEG = 90
MAX_OFFSET = 20   # 이보다 크게 어긋나면 혼을 톱니 한 칸 다시 끼우는 게 맞다
m1, m2 = FINGERS[name]
off = {m1: OFFSET_DEG.get(m1, 0.0), m2: OFFSET_DEG.get(m2, 0.0)}
c = connect()
missing = [sid for sid in (m1, m2) if not c.ping(sid)]
if missing:
    sys.exit(f"{name}(ID {m1}·{m2}) 중 ID {missing} 응답 없음 — 이 손가락 서보가 허브에 꽂혔는지·어댑터 전원 확인 → python scan_servos.py")
for sid in (m1, m2):
    c.write_torque_enable(sid, 1)
    c.write_goal_speed(sid, 2)   # 느리게


def go(a1, a2):
    c.write_goal_position(m1, np.deg2rad(off[m1] + a1))
    c.write_goal_position(m2, np.deg2rad(off[m2] + a2))


def show():
    p1, p2 = read_pos(c, m1), read_pos(c, m2)
    s1 = "응답 없음" if p1 is None else f"{np.rad2deg(p1):6.1f}°"
    s2 = "응답 없음" if p2 is None else f"{np.rad2deg(p2):6.1f}°"
    print(f"  ID {m1}: 보정 {off[m1]:+.1f}° 위치 {s1}  |  ID {m2}: 보정 {off[m2]:+.1f}° 위치 {s2}")


print(f"[{name}] 닫는 중... 두 혼이 서보 중앙선과 세로 일직선인지 확인하세요.")
print(f"  입력 예: '{m1} +3' / '{m2} -2' / q(끝)")
try:
    go(+CLOSE_DEG, -CLOSE_DEG)
    time.sleep(2.0)
    while True:
        show()
        cmd = input("> ").strip()
        if cmd.lower() in ("q", "quit", "exit"):
            break
        try:
            sid_s, delta_s = cmd.split()
            sid, delta = int(sid_s), float(delta_s)
        except ValueError:
            print(f"  형식: '<ID> <+/-각도>'  (이 손가락 ID = {m1}, {m2})")
            continue
        if sid not in off:
            print(f"  이 손가락 ID는 {m1}, {m2} 입니다")
            continue
        if abs(off[sid] + delta) > MAX_OFFSET:
            print(f"  ⚠️ 보정 {MAX_OFFSET}° 초과 — 혼을 톱니 한 칸 다시 끼우는 게 맞습니다")
            continue
        off[sid] += delta
        go(+CLOSE_DEG, -CLOSE_DEG)
        time.sleep(1.0)
except KeyboardInterrupt:
    pass
finally:
    go(0, 0); time.sleep(1.5)
    for sid in (m1, m2):
        c.write_torque_enable(sid, 2)
    print("\n중립 복귀 · 토크 OFF")
    print(f"최종 보정값 → servo_bus.py OFFSET_DEG 에 추가:  {m1}: {off[m1]:.1f}, {m2}: {off[m2]:.1f}")
