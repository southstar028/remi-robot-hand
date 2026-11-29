"""엄지 받침 회전 구조 v2 (코드 CAD) — 받침 v2 + 축 핀 + 부싱 + 고정 브래킷 + 웜 + SCS0009 + 멈춤 핀, 그리고 간섭 검사

  python sim/design/thumb_mech_v2.py

방식 A · 3 mm 띄움 · 웜기어 1:40 (11/20 결정). 길이 mm.
좌표: 돌아가는 부품은 "엄지 덩어리 원래 좌표"(띄우기 전)로 만들고, 고정 부품은 "손 좌표"(띄운 뒤 실제 위치)로 만든다.
  → 간섭 검사(thumb_interference.sweep)가 돌아가는 쪽만 LIFT 만큼 올려서 맞춘다.

[돌아가는 쪽] 받침 v2 = 판(두 조각을 서보 바깥으로 돌아가는 다리로 이음) + 허브(축 귀, 안에 부싱 2개) + 웜휠(허브 끝에 붙은 부채꼴)
[고정 쪽]     축 핀(지름 6, 받침 허브를 관통해 브래킷에 고정) · 부싱 igus GFM-0608-04 형(안 6 / 바깥 8 / 턱 12×1 / 길이 4) ×2
              · 고정 브래킷(축 핀 보스 + 멈춤 핀 + 웜 귀 2개 + 서보 받침 + 손목 받침에 붙는 발) · 웜 · SCS0009
멈춤: 웜휠을 부채꼴(SECTOR)로 만들고 빈 자리에 고정 멈춤 핀 → 받침이 약 +1° ~ −91° 에서 멈춤 (0 ~ −90° 사용)
아직 실제 톱니·나사 구멍 없음 — 차지하는 공간과 배치만. 손목 받침에 브래킷 고정용 나사 구멍을 새로 내야 함 (위치 확인 필요)
결과: cad/thumb_mech_v2_moving.step · thumb_mech_v2_fixed.step · results/thumb_mech_v2_check.csv
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cad_step                  # noqa: E402
import thumb_base_cad as tb      # noqa: E402
import thumb_interference as ti  # noqa: E402
import thumb_worm_teeth as wt    # noqa: E402

HERE = Path(__file__).resolve().parent
LIFT = 3.0
P = np.array(tb.PIVOT)                       # 회전 중심 (엄지 원래 좌표)
A = np.array(tb.AXIS)                        # 축 (손가락 쪽)
D = -A                                       # 축을 따라 아래(손목·손바닥 앞쪽)로
E2 = np.array([0.0, 1.0, 0.0])
E1 = np.cross(E2, A)                         # 축에 수직, 손바닥 앞(+x)·위 쪽
S_PLATE = (P[2] - (tb.FRAME_BOTTOM_Z - tb.PLATE_T)) / A[2]   # 판 아랫면이 축과 만나는 곳 (축 위 거리)

HUB_D, HUB_L = 12.0, 12.0                    # 허브 바깥 지름 · 길이 (판 아랫면부터)
COLLAR_D, COLLAR_L = 16.0, 6.0               # 허브-판 이음 보강 고리 (11/23 v2c)
FLARE = True                                 # v2f: 고리 대신 판 아래에서 나팔처럼 퍼지는 한 덩어리 기둥 (겹쳐 보이던 이음 정리)
FLARE_D, FLARE_L = 15.0, 4.0                 # 판에 붙는 쪽 지름 · 허브 지름(12)까지 줄어드는 길이 (v2h: 18 → 15, 패드 작게)
PAD_EXTRA = 0.5                              # 패드 반지름 = 목 단면(타원) 긴 반지름 + 이만큼
# v2h: 엄지 자체 관절(부싱 턱 지름 12 · 짐벌 · 와셔 지름 8 · 나사 지름 4.2) 자리를 관통 구멍 대신 위에서 판 계단 홈으로
#      (반지름, 바닥 높이 = 판 아랫면 z0 기준 mm). 나사 끝이 판 아랫면보다 0.2 내려와서 마지막 칸만 1 mm 더 깊음 → 아래에서 구멍 안 보임
POCKET = [(6.5, 1.7), (4.5, 1.1), (2.5, -1.0)]
TEETH = True                                 # 웜·웜휠 실제 톱니 (11/23 v2d). False = 외형만
BUSHINGS = False                             # v2e: 부싱 빼고 허브가 핀에 바로 (겹쳐 보이는 면 없앰)
LEVEL = True                                 # v2i: 웜 서보·브래킷 겉 블록을 손 좌표(수평)로. 웜 축(E2 = y)은 원래 수평이라
                                             #      서보를 웜 축 둘레로 30° 돌려 눕혀도 맞물림 그대로. 기운 건 축 핀 구멍·웜휠 자리만
WORM_SHAFT, WORM_SHAFT_D = True, 3.0        # v2l: 웜 축(서보 ↔ 웜 연결), 지름 3 — 브래킷 벽 구멍 지름 4 와 틈 0.5. 서보 출력축 실제 모양·연결 방식은 확인 필요
WALL = 2.0                                  # v2j: 웜휠 둘레 브래킷 벽 두께
LOW_LEDGE_Z = 10.0                           # v2j: 손바닥 쪽 낮은 턱 윗면 높이 (손 좌표, 띄운 뒤). 판이 돌며 내려오는 가장 낮은 곳 11.1
SERVO_FLAT = True                           # v2i: 서보를 옆으로 눕힘 (긴 변 25 mm 가로, 짧은 변 12 mm 세로) — 세우면 위 모서리가 약지 집을 때 엄지 아래 마디에 닿음
BOXY = True                                  # v2e: 브래킷을 네모 블록으로 (볼록 껍질 덩어리 대신)
WHEEL_TWIST, WORM_DIR = +1, -1               # thumb_worm_teeth.mesh_check 로 고른 조합 (겹침 0.74 mm³ 일정)
BUSH_ID, BUSH_OD, BUSH_FD, BUSH_FT, BUSH_L = 6.0, 8.0, 12.0, 1.0, 4.0
PIN_D = 6.0
M, Z = 0.5, 40                               # 웜휠 모듈 · 톱니 (1:40)
WHEEL_T = 4.0
SECTOR = (-80.0, 169.0)                      # 웜휠 부채꼴 (휠 좌표 각도, E1 = 0°). 맞물림은 0~90° 구간
STOP_R, STOP_D, STOP_AT = 9.0, 3.0, 179.5    # 멈춤 핀: 축에서 거리 · 지름 · 각도
WORM_OD, WORM_L = 7.0, 14.0
SERVO = (12.1, 23.2, 25.25)
SERVO_GAP = 4.0
BRK_T = 6.0                                  # 브래킷 축 보스 두께
CLEAR = 0.5
BRIDGE = None   # 두 조각 잇는 다리 (x, y) 점 목록. v2 첫 시도 [(-12,-1.5),(-12,-5.5),(27,-5.5),(27,12),(23,12),(23,-1.5)] 는 실패


def on_axis(s, lifted=False):
    return P + s * D + (np.array([0, 0, LIFT]) if lifted else 0)


def cyl(r, s0, s1, offset=np.zeros(3), lifted=False):
    import cadquery as cq
    p0 = on_axis(s0, lifted) + offset
    return cq.Solid.makeCylinder(r, s1 - s0, cq.Vector(*p0), cq.Vector(*D))


def radial(deg):
    t = math.radians(deg)
    return math.cos(t) * E1 + math.sin(t) * E2


def build_moving(thumb):
    """받침 v2 (엄지 원래 좌표)"""
    import cadquery as cq
    old = tb.PLATE_T
    body, _, _ = tb.build()                                   # v1 판 두 조각 (+ v1 축 귀)
    z0, z1 = tb.FRAME_BOTTOM_Z - tb.PLATE_T, tb.FRAME_BOTTOM_Z
    s_end = S_PLATE + HUB_L
    if FLARE:   # 판 아랫면(z0)에서 끝나는 한 덩어리: 굵은 목(지름 18) → 나팔(원뿔) → 허브(지름 12)
        below = cq.Solid.makeBox(300, 300, 300, cq.Vector(-150, -150, z0 - 300))
        neck = cyl(FLARE_D / 2, S_PLATE - 8.0, S_PLATE + 1.0)
        cone = cq.Solid.makeCone(FLARE_D / 2, HUB_D / 2, FLARE_L, cq.Vector(*on_axis(S_PLATE + 1.0)), cq.Vector(*D))
        hub = neck.fuse(cone).fuse(cyl(HUB_D / 2, S_PLATE + 1.0 + FLARE_L - 0.01, s_end)).intersect(below)
    else:
        hub = cyl(HUB_D / 2, S_PLATE - 1.0, s_end)
    # 웜휠 부채꼴 (허브 끝 WHEEL_T 구간)
    r_tip = M * Z / 2 + M
    q = on_axis(s_end - WHEEL_T)
    if TEETH:      # 실제 톱니 (thumb_worm_teeth.py — 헬리컬 근사)
        wheel = wt.wheel_solid(cq, q, E1, D, M, Z, WHEEL_T, SECTOR, WORM_OD, WHEEL_TWIST)
    else:          # 외형만 (부채꼴 원판)
        wp = cq.Workplane(cq.Plane(origin=cq.Vector(*q), xDir=cq.Vector(*E1), normal=cq.Vector(*D)))
        # Plane normal = D → 평면의 y축 = D × E1 = −E2 이므로 각도 부호를 뒤집어 E1→E2 방향 각도로 맞춤
        pts = [(0, 0)] + [(r_tip * math.cos(math.radians(t)), -r_tip * math.sin(math.radians(t)))
                          for t in np.linspace(SECTOR[0], SECTOR[1], 60)]
        wheel = wp.polyline(pts).close().extrude(WHEEL_T)
    solid = body.union(cq.Workplane().add(hub)).union(wheel)
    # 보강 고리(칼라): 허브가 판에 붙는 곳을 굵게 (v2b 는 이 목이 단면 6 mm² 로 가늘었음). 판 윗면 위로는 안 나오게 자름
    collar = cq.Workplane().add(cyl(COLLAR_D / 2, S_PLATE - COLLAR_L / 2, S_PLATE + COLLAR_L / 2)).intersect(
        cq.Workplane().add(cq.Solid.makeBox(300, 300, 300, cq.Vector(-150, -150, z1 - 300))))
    if not FLARE:                                              # v2f 는 나팔 기둥이 고리 역할
        solid = solid.union(collar)
    else:   # 판이 기둥 윗면을 다 덮도록 판 두께 안에서 둥근 패드 (기둥 윗면이 판 밖으로 삐져나와 따로 보이지 않게)
        c0 = on_axis(S_PLATE)
        r_pad = FLARE_D / 2 / A[2] + PAD_EXTRA                 # 30° 기운 목의 단면(타원) 긴 반지름 + 여유
        solid = solid.union(cq.Workplane("XY", origin=(c0[0], c0[1], z0)).circle(r_pad).extrude(z1 - z0))
    if BRIDGE:                                                 # 두 조각 잇는 다리 (v2 첫 시도: 서보 자리에 잘리고 손목 받침에 걸려서 끔)
        solid = solid.union(cq.Workplane("XY", origin=(0, 0, z0)).polyline(BRIDGE).close().extrude(tb.PLATE_T))
    if BUSHINGS:
        solid = solid.cut(cq.Workplane().add(cyl(BUSH_OD / 2, S_PLATE - 5, s_end + 1)))      # 부싱 자리 (지름 8 관통)
        # 부싱 턱 자리 (지름 12 + 틈, 깊이 턱 두께 + 틈) — 아래쪽(허브 끝)만. 위쪽 부싱은 턱 없는 민짜라 홈 없음
        fr = BUSH_FD / 2 + CLEAR
        solid = solid.cut(cq.Workplane().add(cyl(fr, s_end - 0.01, s_end + BUSH_FT + CLEAR)))
    else:   # v2e: 부싱 없이 허브가 축 핀에 바로 (구멍 = 핀 + 0.2)
        solid = solid.cut(cq.Workplane().add(cyl(PIN_D / 2 + 0.1, S_PLATE - 5, s_end + 1)))
    # 판을 지나는 엄지 부품(서보·짐벌 나사 등) 자리 다시 뚫기 — 다리가 서보에 걸리지 않게
    for nm, shp, bb in thumb:
        if nm.startswith("Finger_Frame") or bb[2] >= z1 or bb[5] <= z0 - HUB_L:
            continue
        s = shp if hasattr(shp, "Center") else cq.Shape.cast(shp)
        c = s.Center()
        k = 1 + CLEAR / 10
        solid = solid.cut(cq.Workplane().add(s.transformGeometry(
            cq.Matrix([[k, 0, 0, -c.x * (k - 1)], [0, k, 0, -c.y * (k - 1)], [0, 0, k, -c.z * (k - 1)]]))))
    # 엄지 자체 부싱·짐벌 나사·와셔 자리: 세로축 (28.08, 24.5) 둘레 지름 13 원통으로 깔끔하게 (부품 키워 빼기만으론 1 mm³ 남음)
    if FLARE:   # v2h: 위에서 판 계단 홈 (아래로 뚫리지 않음)
        for r, hb in POCKET:
            solid = solid.cut(cq.Workplane("XY", origin=(tb.PIVOT[0], tb.PIVOT[1], z0 + hb)).circle(r)
                              .extrude(z1 - z0 - hb + 0.5))
    else:
        solid = solid.cut(cq.Workplane("XY", origin=(tb.PIVOT[0], tb.PIVOT[1], z0 - 1)).circle(BUSH_FD / 2 + CLEAR)
                          .extrude(z1 - z0 + 1.5))      # 판 두께만 (허브 쪽으로 깊게 파지 않게)
    solids = sorted(solid.val().Solids(), key=lambda x: -x.Volume())
    tb.PLATE_T = old
    return solids


def frame_box(q, u, v, w):
    """회전축 틀(E1, E2, A) 기준 상자 — q = 원점(손 좌표), u/v/w = (최소, 최대) mm"""
    import cadquery as cq
    b = cq.Solid.makeBox(u[1] - u[0], v[1] - v[0], w[1] - w[0], cq.Vector(u[0], v[0], w[0]))
    return b.moved(cq.Location(cq.Plane(origin=cq.Vector(*q), xDir=cq.Vector(*E1), normal=cq.Vector(*A))))


def hand_box(c, x, y, z):
    """손 좌표(수평) 상자 — c = 기준점, x/y/z = (최소, 최대) mm"""
    import cadquery as cq
    return cq.Solid.makeBox(x[1] - x[0], y[1] - y[0], z[1] - z[0], cq.Vector(c[0] + x[0], c[1] + y[0], c[2] + z[0]))


def level_blocks(q, cdist, s_brk0, s_brk1):
    """v2i 브래킷 겉 블록 (수평). 기준점 = 웜 가운데 wc, y = 웜 축(검지 쪽)
    몸통 = 축 보스(축 핀 둘레 +3) · 멈춤 핀 보스 · 웜 둘레(+3) 를 다 덮는 수평 상자"""
    sx, sy, sz = SERVO
    if SERVO_FLAT:
        sx, sz = sz, sx                                        # 눕힘: x 폭 = 25.25, z 높이 = 12.1
    wc = q + cdist * E1
    pts = []
    for s in (s_brk0, s_brk1):
        for k in range(16):
            pts.append(on_axis(s, True) + (PIN_D / 2 + 3) * radial(360 * k / 16))
            pts.append(on_axis(s, True) + STOP_R * radial(STOP_AT) + (STOP_D / 2 + 2) * radial(360 * k / 16))
    for dx in (-1, 1):
        for dz in (-1, 1):
            pts.append(wc + np.array([dx, 0, dz]) * (WORM_OD / 2 + 3))
    P = np.array(pts) - wc
    lo, hi = P.min(0), P.max(0)
    # v2j: 웜휠이 도는 원판 양옆(y)으로 벽 WALL 만큼 넓힘 — 안 넓히면 기운 원통 자리가 수평 상자 옆면을 뚫고 나가 구멍이 남
    #      (x·위쪽으로는 안 넓힘: 수평 판이 기운 축으로 돌며 최대 약 6 mm 내려와서 상자 윗면과 부딪힘)
    r_wall = M * Z / 2 + M + CLEAR + WALL
    y_body = (min(-(WORM_L / 2 + 4.5), q[1] - wc[1] - r_wall), max(WORM_L / 2 + 3.0, q[1] - wc[1] + r_wall))
    y_srv0 = -(WORM_L / 2 + SERVO_GAP + sy)
    xs = (-sx / 2 - 2.0, sx / 2 + 2.0)                         # 서보 둘레 x 범위
    return [
        hand_box(wc, (lo[0], hi[0]), y_body, (lo[2], hi[2])),                                   # 몸통
        hand_box(wc, xs, (y_srv0 - 1.0, y_body[0]), (-sz / 2 - 2.5, -sz / 2)),                 # 서보 받침(아래)
        hand_box(wc, xs, (y_body[0] - 3.0, -(WORM_L / 2 + 1.5)), (-sz / 2 - 2.5, WORM_OD / 2 + 3)),   # 서보 앞 벽
        # v2j: 손바닥 쪽(−x) 낮은 턱 — 웜휠 낮은 쪽(z 3~6)이 몸통 옆면을 뚫는 걸 막음. 높이는 LOW_LEDGE_Z 까지만(돌며 내려오는 판 z 11.1)
        hand_box(wc, (q[0] - r_wall - wc[0], lo[0] + 1.0), y_body, (lo[2], LOW_LEDGE_Z - wc[2])),
    ]


def boxy_bracket(q, cdist, s_end, s_brk0, s_brk1, parts):
    """v2e 고정 브래킷: 회전축 틀에 맞춘 네모 블록들 + 둥근 홈·구멍 (볼록 껍질 덩어리 대신)
    틀 좌표: u = E1(웜 쪽) · v = E2(검지 쪽) · w = A(손가락 쪽), 원점 = 웜휠 가운데"""
    import cadquery as cq
    sx, sy, sz = SERVO
    w_of = lambda s: (s_end - WHEEL_T / 2) - s                   # 축 위 거리 s → w
    w_lo = w_of(s_brk1)
    v_srv0, v_srv1 = -(WORM_L / 2 + SERVO_GAP + sy), -(WORM_L / 2 + SERVO_GAP)
    if LEVEL:
        blocks = level_blocks(q, cdist, s_brk0, s_brk1)
    else:
      blocks = [
        frame_box(q, (-16.0, cdist + 6.5), (-(WORM_L / 2 + 4.5), WORM_L / 2 + 3.0), (w_lo, 4.0)),       # 몸통: 축 보스 + 웜 감싸기
        frame_box(q, (cdist - sx / 2 - 0.5, cdist + 6.5), (v_srv0 - 1.0, -(WORM_L / 2 + 4.5)), (-sz / 2 - 2.5, -sz / 2)),  # 서보 받침
        frame_box(q, (cdist - sx / 2 - 0.5, cdist + 6.5), (-(WORM_L / 2 + 4.5) - 3.0, -(WORM_L / 2 + 1.5)), (-sz / 2 - 2.5, 4.0)),  # 서보 앞 벽(웜 축 지지)
    ]
    brk = blocks[0]
    for b in blocks[1:]:
        brk = brk.fuse(b)
    # 둥근 홈·구멍
    r_sweep = M * Z / 2 + M + CLEAR
    # 웜휠·허브가 도는 자리 (웜휠 위쪽도 웜휠 크기로 비움 — 기둥 크기로 줄이면 기운 축으로 돌며 내려오는 판과 부딪힘)
    brk = brk.cut(cyl(r_sweep, S_PLATE - 30, s_brk0, lifted=True))
    wc = q + cdist * E1
    brk = brk.cut(cq.Solid.makeCylinder(WORM_OD / 2 + CLEAR, WORM_L + 2 * CLEAR,
                                        cq.Vector(*(wc - E2 * (WORM_L / 2 + CLEAR))), cq.Vector(*E2)))   # 웜 자리
    brk = brk.cut(cq.Solid.makeCylinder(2.0, SERVO_GAP + 4.0, cq.Vector(*(wc - E2 * (WORM_L / 2 + SERVO_GAP + 2.0))),
                                        cq.Vector(*E2)))                                 # 웜 축 ↔ 서보 축 구멍
    for nm in ("웜 서보", "축 핀", "멈춤 핀"):
        brk = brk.cut(parts[nm])
    # 판 아랫면 위쪽(돌아가는 엄지 쪽)·손목 받침 아래(로봇 손목, z < 1) 잘라냄, 손목 받침과 겹치는 곳 빼기
    brk = brk.cut(cq.Solid.makeBox(300, 300, 100, cq.Vector(-150, -150, tb.FRAME_BOTTOM_Z + LIFT - tb.PLATE_T - 1)))
    brk = brk.cut(cq.Solid.makeBox(300, 300, 100, cq.Vector(-150, -150, 1.0 - 100)))
    wrist = [cq.Shape.cast(s) for nm, s, b in cad_step.read_parts() if "Wrist_Interface" in nm][0]
    brk = brk.cut(wrist)
    return max(brk.Solids(), key=lambda x: x.Volume())


def build_fixed():
    """고정 쪽 부품들 (손 좌표 = 띄운 뒤)"""
    import cadquery as cq
    from scipy.spatial import ConvexHull
    s_end = S_PLATE + HUB_L
    L = np.array([0, 0, LIFT])
    parts = {}
    # 부싱 2개 (허브 양 끝, 턱이 바깥쪽)
    def bushing(s_face, inward, flanged=True):
        sleeve = cyl(BUSH_OD / 2, min(s_face, s_face + inward * BUSH_L), max(s_face, s_face + inward * BUSH_L), lifted=True)
        hole = cyl(BUSH_ID / 2, s_face - 10, s_face + 10, lifted=True)
        if not flanged:
            return sleeve.cut(hole)
        flange = cyl(BUSH_FD / 2, min(s_face, s_face - inward * BUSH_FT), max(s_face, s_face - inward * BUSH_FT), lifted=True)
        return sleeve.fuse(flange).cut(hole)
    if BUSHINGS:
        parts["부싱 위"] = bushing(S_PLATE, +1, flanged=False)     # 민짜 부싱 (안 6 / 바깥 8 / 길이 4)
        parts["부싱 아래"] = bushing(s_end, -1)
        s_brk0 = s_end + BUSH_FT + CLEAR
    else:
        s_brk0 = s_end + 1.0                                   # 허브 끝 ↔ 브래킷 사이 1 mm
    s_brk1 = s_brk0 + BRK_T
    # 축 핀: 허브 위쪽 끝 근처부터 브래킷 끝까지
    parts["축 핀"] = cyl(PIN_D / 2, S_PLATE + 0.5, s_brk1, lifted=True)
    # 웜·서보 (웜휠과 맞물림: 휠 가운데에서 E1 방향)
    q = on_axis(s_end - WHEEL_T / 2, lifted=True)
    cdist = M * Z / 2 + (WORM_OD / 2 - M)
    wc = q + cdist * E1
    if TEETH:
        parts["웜"] = wt.worm_solid(cq, wc, E1, E2, A, M, WORM_OD, WORM_L)
    else:
        parts["웜"] = cq.Solid.makeCylinder(WORM_OD / 2, WORM_L, cq.Vector(*(wc - E2 * WORM_L / 2)), cq.Vector(*E2))
    if WORM_SHAFT:   # v2l: 웜 축 — 웜 끝(서보 쪽)에서 서보 면까지, 브래킷 벽 구멍(지름 4)을 지나 서보 출력축과 이어짐. 웜과 한 덩어리로 같이 돎
        shaft = cq.Solid.makeCylinder(WORM_SHAFT_D / 2, SERVO_GAP + 0.5, cq.Vector(*(wc - E2 * (WORM_L / 2 + SERVO_GAP))), cq.Vector(*E2))
        parts["웜"] = parts["웜"].fuse(shaft).clean()
    sx, sy, sz = SERVO
    sc = wc - E2 * (WORM_L / 2 + SERVO_GAP + sy / 2)
    if LEVEL:  # v2i: 서보 수평 (웜 축 = y 위에 서보 축)
        if SERVO_FLAT:
            sx, sz = sz, sx
        parts["웜 서보"] = hand_box(wc, (-sx / 2, sx / 2), (-(WORM_L / 2 + SERVO_GAP + sy), -(WORM_L / 2 + SERVO_GAP)),
                                   (-sz / 2, sz / 2))
    elif BOXY:   # v2e: 서보도 웜·회전축 방향(E1, E2, A)에 맞춰 놓음
        parts["웜 서보"] = frame_box(q, (cdist - sx / 2, cdist + sx / 2),
                                    (-(WORM_L / 2 + SERVO_GAP + sy), -(WORM_L / 2 + SERVO_GAP)), (-sz / 2, sz / 2))
    else:
        parts["웜 서보"] = cq.Solid.makeBox(sx, sy, sz, cq.Vector(*(sc - np.array([sx, sy, sz]) / 2)))
    # 멈춤 핀: 웜휠 평면을 지나 브래킷까지
    off = STOP_R * radial(STOP_AT)
    parts["멈춤 핀"] = cyl(STOP_D / 2, s_end - WHEEL_T - 0.5, s_brk1, offset=off, lifted=True)

    if BOXY:
        parts["고정 브래킷"] = boxy_bracket(q, cdist, s_end, s_brk0, s_brk1, parts)
        return parts
    # (v2d 까지) 브래킷: 축 보스 + 멈춤 핀 보스 + 웜 귀 2개 + 서보 받침 + 손목 쪽 발 을 볼록 껍질로 묶고, 돌아가는 자리를 비움
    pts = []
    for k in range(16):                                         # 축 보스 끝면 둘레
        r = (PIN_D / 2 + 3) * radial(360 * k / 16)
        pts += [on_axis(s_brk0, True) + r, on_axis(s_brk1, True) + r]
    for sgn in (+1, -1):                                        # 웜 귀 (웜 양 끝 바깥 2 mm)
        ear_c = wc + sgn * E2 * (WORM_L / 2 + 1.0)
        for dx in (-4, 4):
            for dz in (-4, 4):
                for dy in (-1, 1):
                    pts.append(ear_c + np.array([dx, dy, dz]))
    for dx in (-sx / 2, sx / 2):                                # 서보 아랫면 (−z 쪽) 받침
        for dy in (-sy / 2, sy / 2):
            pts.append(sc + np.array([dx, dy, -sz / 2 - 2.0]))
            pts.append(sc + np.array([dx, dy, -sz / 2]))
    for x in (25.0, 30.0):                                      # 손목 받침 바깥쪽에 붙는 발 (손 좌표)
        for y in (14.0, 30.0):
            for z in (3.0, 9.0):
                pts.append(np.array([x, y, z]))
    pts = np.array(pts)
    hull = ConvexHull(pts)
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeSolid, BRepBuilderAPI_Sewing
    from OCP.TopoDS import TopoDS
    sew = BRepBuilderAPI_Sewing(1e-4)
    for simp in hull.simplices:
        a, b, c = (cq.Vector(*pts[i]) for i in simp)
        sew.Add(cq.Face.makeFromWires(cq.Wire.makePolygon([a, b, c], close=True)).wrapped)
    sew.Perform()
    brk = cq.Solid(BRepBuilderAPI_MakeSolid(TopoDS.Shell_s(sew.SewedShape())).Solid()).fix()
    if brk.Volume() < 0:                       # 면 방향이 뒤집혔으면 바로잡기
        brk = cq.Solid(brk.wrapped.Reversed())
    # 비우기: 웜휠·허브·부싱 턱이 도는 원기둥 (+틈), 엄지 쪽(판 위)은 통째로
    r_sweep = M * Z / 2 + M + CLEAR
    brk = brk.cut(cyl(r_sweep, S_PLATE - 30, s_end + BUSH_FT + CLEAR, lifted=True))   # 아래 부싱 턱까지 비움 (v2 첫판은 턱 1 mm 겹침)
    brk = brk.cut(cq.Solid.makeBox(200, 200, 100, cq.Vector(-100, -100, tb.FRAME_BOTTOM_Z + LIFT - tb.PLATE_T - 1)))
    for nm in ("웜 서보", "축 핀", "멈춤 핀"):
        brk = brk.cut(parts[nm])
    # 웜: 나사산 모양 대신 바깥 지름 + 틈 원통으로 비움 (웜이 브래킷 안에서 돌아야 하니까)
    brk = brk.cut(cq.Solid.makeCylinder(WORM_OD / 2 + CLEAR, WORM_L + 2 * CLEAR,
                                        cq.Vector(*(wc - E2 * (WORM_L / 2 + CLEAR))), cq.Vector(*E2)))
    # 손목 받침과 겹치는 부분 빼기 (발은 손목 받침 옆면에 닿게)
    wrist = [cq.Shape.cast(s) for nm, s, b in cad_step.read_parts() if "Wrist_Interface" in nm][0]
    brk = brk.cut(wrist)
    parts["고정 브래킷"] = max(brk.Solids(), key=lambda x: x.Volume())
    return parts


def main():
    import cadquery as cq
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    thumb, static_bb = ti.split_parts()
    thumb_shapes = [(nm, s, (s.BoundingBox().xmin, s.BoundingBox().ymin, s.BoundingBox().zmin,
                             s.BoundingBox().xmax, s.BoundingBox().ymax, s.BoundingBox().zmax)) for nm, s in thumb]
    moving_new = build_moving(thumb_shapes)
    print("받침 v2 조각:", [round(s.Volume()) for s in moving_new], "mm³")
    fixed = build_fixed()
    for nm, s in fixed.items():
        print(f"  {nm}: {s.Volume():.0f} mm³")

    out = HERE / "cad"
    am = cq.Assembly()
    for i, s in enumerate(moving_new):
        am.add(s, name=f"thumb_base_v2_{i + 1}")
    am.export(str(out / "thumb_mech_v2_moving.step"))
    af = cq.Assembly()
    for i, (nm, s) in enumerate(fixed.items()):
        af.add(s, name=f"fixed_{i + 1}")
    af.export(str(out / "thumb_mech_v2_fixed.step"))
    # SolidWorks 애니메이션용: 웜만 따로 · 웜 뺀 고정 부품 (웜은 받침 θ 에 맞춰 40θ 돎)
    cq.exporters.export(cq.Workplane().add(fixed["웜"]), str(out / "thumb_mech_v2_worm.step"))
    an = cq.Assembly()
    for i, (nm, s) in enumerate(fixed.items()):
        if nm != "웜":
            an.add(s, name=f"fixed_{i + 1}")
    an.export(str(out / "thumb_mech_v2_fixed_noworm.step"))

    # 간섭: 원래 손바닥 판·손목 받침(11/25 결정: 깎지 않음) + 나머지 + 고정 부품 vs 엄지 덩어리 + 받침 v2
    static = [(nm, ss, sb) for nm, ss, sb in static_bb]
    static += [(nm, s, s.BoundingBox()) for nm, s in fixed.items()]
    moving = thumb + [(f"받침 v2-{i + 1}", s) for i, s in enumerate(moving_new)]
    angles = list(range(0, -91, -5))
    rows = ti.sweep(moving, static, LIFT, angles, verbose=False)
    expected = {("받침 v2-1", "웜")}                              # 웜휠 톱니 맞물림 (외형끼리 겹침)
    FRAME = ("R-Hand_Plate", "R-Wrist_Interface")                # 깎지 않기로 한 프레임 — 따로 셈

    def kind(m, s):
        return "mesh" if (m, s) in expected else "frame" if s in FRAME else "other"
    for a in angles:
        r = [(m, s, v) for aa, m, s, v in rows if aa == a]
        oth = sum(v for m, s, v in r if kind(m, s) == "other")
        fr = sum(v for m, s, v in r if kind(m, s) == "frame")
        mesh = sum(v for m, s, v in r if kind(m, s) == "mesh")
        top = ", ".join(f"{m}↔{s} {v:.0f}" for m, s, v in r if kind(m, s) == "other")
        print(f"{a:4d}° | 간섭 {oth:6.1f} mm³ | 프레임과 겹침(안 깎음) {fr:6.0f} mm³ | 웜 맞물림 {mesh:4.1f}"
              f"{(' | ' + top) if top else ''}")
    # 같이 도는 부품끼리(엄지 ↔ 받침 v2)·고정 부품끼리도 확인 (11/23: 처음엔 빠져 있었음)
    def bbt(s):
        b = s.BoundingBox()
        return (b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax)
    own = []
    groups = [(thumb, [(f"받침 v2-{i + 1}", s) for i, s in enumerate(moving_new)]),
              (list(fixed.items()), list(fixed.items()))]
    for A, B in groups:
        for an, a in A:
            for bn, b in B:
                if an >= bn and A is B or an == bn or not ti.bbox_overlap(bbt(a), bbt(b)):
                    continue
                try:
                    vol = a.intersect(b).Volume()
                except Exception:
                    continue
                if vol >= ti.MIN_VOL:
                    own.append((an, bn, vol))
                    rows.append(("same", an, bn, vol))
    print("같이 도는 부품끼리 · 고정 부품끼리 겹침:", [(a, b, round(v, 1)) for a, b, v in own] or "없음")
    with open(HERE / "results" / "thumb_mech_v2_check.csv", "w", newline="", encoding="utf-8-sig") as fp:
        w = csv.writer(fp)
        w.writerow(["angle_deg", "moving_part", "static_part", "overlap_mm3"])
        for a, m, s, v in rows:
            w.writerow([a, m, s, f"{v:.1f}"])
    print("저장: cad/thumb_mech_v2_moving.step · thumb_mech_v2_fixed.step · results/thumb_mech_v2_check.csv")


if __name__ == "__main__":
    main()
