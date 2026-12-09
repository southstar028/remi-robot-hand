"""REMI bring-up 공통 설정. COM 포트만 여기서 바꾸면 된다 (장치 관리자 > 포트)."""
import os

from rustypot import Scs0009PyController

# XIAO 포트: 환경변수 REMI_PORT가 있으면 그걸 쓰고, 없으면 아래 값 (윈도우 장치 관리자 > 포트 / 맥은 /dev/cu.usbmodem…)
PORT = os.environ.get("REMI_PORT", "COM10")
BAUD = 1_000_000

# 오른손: 손가락당 서보 2개. (설명서 ID1 자리 서보, 설명서 ID2 자리 서보) 순서 = 공식 배치.
# 2026-10-13 와셔 재조립 때 ID를 설명서 자리대로 다시 부여 → 공식 (1,2) 복귀.
# (10/12엔 손가락마다 반대로 등록돼 (2,1)로 뒤집어 썼었음)
FINGERS = {
    "Index":  (1, 2),
    "Middle": (3, 4),
    "Ring":   (5, 6),
    "Thumb":  (7, 8),
}


# 서보별 중립 보정값(°) — fine_tune.py 로 찾은 값을 여기 적는다. 예: {1: 3.0, 2: -2.0}
# center_servos.py · wiggle_test.py · fine_tune.py 가 모두 이 값을 쓴다.
# 2026-10-13 와셔 재조립·ID 재부여 후 Step 3 미세조정 결과(눈대중 정렬). 10/12 값은 폐기.
OFFSET_DEG = {
    1: -7.0, 2: 5.0,    # Index
    3: 0.0,  4: 0.0,    # Middle
    5: 0.0,  6: 7.0,    # Ring
    7: 0.0, 8: 8.0,     # Thumb (11/20 혼 7·8 교체·나사 고정 후 미세조정, 이전 7: -6.0, 8: 3.0)
}


def connect():
    return Scs0009PyController(serial_port=PORT, baudrate=BAUD, timeout=0.5)


def first(v):
    """rustypot 1.11+ 는 read_* 결과를 리스트로 준다 → 첫 값만."""
    if isinstance(v, (list, tuple)):
        return v[0] if v else None
    return v


def read_pos(c, sid):
    """현재 위치(rad). 응답 없으면 None. rustypot 버전에 따라 리스트로 올 수 있어 둘 다 처리."""
    try:
        v = c.read_present_position(sid)
    except Exception:
        return None
    if isinstance(v, (list, tuple)):
        v = v[0] if v else None
    return v
