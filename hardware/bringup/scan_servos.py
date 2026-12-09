"""1단계: 버스에 붙은 서보 ID·전압 확인.  python scan_servos.py
⚠️ 새 서보는 전부 같은 ID(보통 1)일 수 있다 → 처음엔 서보 1개만 꽂고 실행.
rustypot 1.11.0 의 scan() 사용 (응답한 ID: 모델번호)."""
import numpy as np
from servo_bus import connect, first

c = connect()
found = c.scan(list(range(0, 21)))
if not found:
    print("응답 없음 — 전원·COM 포트·XIAO 펌웨어(중계)·점퍼 확인")
for sid in sorted(found):
    pos = np.rad2deg(first(c.read_present_position(sid)))
    raw_v = first(c.read_present_voltage(sid))
    volt = raw_v / 10 if raw_v > 20 else raw_v   # 원시값은 0.1V 단위, 이미 V로 오면 그대로
    temp = first(c.read_present_temperature(sid))
    warn = "  ⚠️ 전압 과다! 바로 전원 뽑기" if volt > 7.4 else ""
    print(f"ID {sid:2d}  model {found[sid]}  위치 {pos:7.1f}°  전압 {volt:.1f}V  온도 {temp}°C{warn}")
