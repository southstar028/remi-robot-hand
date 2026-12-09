"""서보 ID 바꾸기.  python set_id.py 1 3   (ID 1 → 3)
⚠️ 반드시 버스에 그 서보 1개만 꽂고 실행 (같은 ID 여러 개면 전부 바뀜).
바꾼 뒤 마스킹테이프에 새 ID 적어 붙이기.
배치(오른손): 검지 1·2 / 중지 3·4 / 약지 5·6 / 엄지 7·8"""
import sys
from servo_bus import connect

old, new = int(sys.argv[1]), int(sys.argv[2])
c = connect()
if not c.ping(old):
    sys.exit(f"ID {old} 응답 없음")
c.write_lock(old, False)     # EEPROM 잠금 해제
c.write_id(old, new)
c.write_lock(new, True)      # 새 ID로 다시 잠금
print("확인:", c.scan([new]) or "응답 없음 — 전원 껐다 켜고 scan_servos.py 로 재확인")
