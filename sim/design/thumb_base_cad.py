"""엄지 회전 받침 1차 모양 (코드 CAD, CadQuery) — 다음 과제 1번의 출발점

  python sim/design/thumb_base_cad.py            → sim/design/cad/thumb_base_v1.step · .stl

방식 A (11/20 이서연 결정): 엄지 덩어리(프레임 2장·서보 2개·링크)는 그대로 두고, 손목 받침과 엄지 프레임 사이에
받침(두께 PLATE_T)을 끼운다. → 실제로는 엄지 덩어리가 PLATE_T 만큼 손가락 쪽(+z)으로 올라감.
이 파일의 출력은 "엄지 덩어리 좌표 그대로" 기준 — 받침 판이 z 14.2~17.2 (손목 받침과 3 mm 겹쳐 보임 = 손목을 3 mm 내린 것과 같음)
그래서 SolidWorks 조립(제작사 STEP)에 그대로 넣으면 엄지 프레임 구멍과 받침 구멍이 맞는지 바로 볼 수 있다.

받침 = ① 판: 엄지 프레임 2장 바닥 모양을 감싸는 판 + 프레임 고정 구멍 3개(지름 2.8, 제작사 STEP에서 프레임·손목 받침 구멍이 겹치는 곳)
       ② 축 귀: 회전축(엄지 부싱 윗면 중심을 지나고 z에서 손등 쪽 −x 로 30° 기운 축) 위, 판 아래쪽에 붙은 원통 + 축 구멍
       ③ 엄지 서보·짐벌 나사가 판을 지나가는 자리는 뚫음 (틈 CLEAR)
아직 없는 것: 손목 쪽 베어링 자리(고정 부품) · 모터·웜기어 자리 · 멈춤 턱 — 다음 버전
모든 숫자는 아래 상수에서 바꾼다. 길이 mm, 각도 °.
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cad_step  # noqa: E402

HERE = Path(__file__).resolve().parent
OUT = HERE / "cad"

PIVOT = (28.08, 24.5, 26.2)                              # 회전 중심 = 위쪽 엄지 부싱 윗면 중심 (시뮬과 같음)
AXIS = (-math.sin(math.radians(30)), 0.0, math.cos(math.radians(30)))   # 손가락 쪽을 향한 축 방향
FRAME_BOTTOM_Z = 17.2                                    # 엄지 프레임 바닥 = 손목 받침 윗면
PLATE_T = 3.0                                            # 받침 판 두께
MOUNT_HOLES = [(-13.74, 9.28), (23.55, 16.47), (19.45, 27.74)]   # 프레임 고정 구멍 (x, y)
MOUNT_D = 2.8
LUG_D, LUG_L = 12.0, 12.0                                # 축 귀 바깥 지름 · 길이
SHAFT_D = 6.0                                            # 축 구멍 (엄지 부싱 0608 안지름 6 mm 와 같은 축)
CLEAR = 0.5                                              # 지나가는 부품과의 틈
MARGIN = 2.0                                             # 판 가장자리 여유


def axis_point_at_z(z):
    """회전축 위에서 높이가 z 인 점"""
    t = (PIVOT[2] - z) / AXIS[2]
    return np.array(PIVOT) - t * np.array(AXIS)


def build(step=None):
    import cadquery as cq
    from scipy.spatial import ConvexHull

    parts = cad_step.read_parts(step)
    thumb = cad_step.thumb_parts(parts)
    z0, z1 = FRAME_BOTTOM_Z - PLATE_T, FRAME_BOTTOM_Z

    # ① 판 외곽: 프레임 2장 바닥면 점 + 축 귀 자리 → 볼록 껍질 + 여유
    pts = []
    for nm, shp, bb in thumb:
        if nm.startswith("Finger_Frame"):
            for f in cq.Shape.cast(shp).Faces():
                if f.geomType() == "PLANE" and abs(f.Center().z - FRAME_BOTTOM_Z) < 0.05:
                    for e in f.outerWire().Edges():
                        pts += [(p.x, p.y) for p in e.positions(np.linspace(0, 1, 12))]
    lug_top = axis_point_at_z(z0)
    for k in range(24):
        a = 2 * math.pi * k / 24
        pts.append((lug_top[0] + LUG_D / 2 * math.cos(a), lug_top[1] + LUG_D / 2 * math.sin(a)))
    pts = np.array(pts)
    hull = pts[ConvexHull(pts).vertices]
    c = hull.mean(0)
    hull = c + (hull - c) * (1 + MARGIN / np.linalg.norm(hull - c, axis=1, keepdims=True).mean())
    plate = cq.Workplane("XY", origin=(0, 0, z0)).polyline([tuple(p) for p in hull]).close().extrude(PLATE_T)

    # 고정 구멍
    for x, y in MOUNT_HOLES:
        plate = plate.cut(cq.Workplane("XY", origin=(x, y, z0 - 1)).circle(MOUNT_D / 2).extrude(PLATE_T + 2))

    # ② 축 귀: 판 아래, 축을 따라 손바닥 앞(+x)·아래(−z)로
    down = -np.array(AXIS)
    lug = cq.Solid.makeCylinder(LUG_D / 2, LUG_L, cq.Vector(*lug_top), cq.Vector(*down))
    bore = cq.Solid.makeCylinder(SHAFT_D / 2, LUG_L + 20, cq.Vector(*(lug_top - down * 10)), cq.Vector(*down))
    body = plate.union(cq.Workplane().add(lug)).cut(cq.Workplane().add(bore))

    # ③ 판을 지나가는 엄지 부품 자리 뚫기 (틈 CLEAR: 부품을 키워서 뺌)
    cut_names = []
    for nm, shp, bb in thumb:
        if nm.startswith("Finger_Frame"):
            continue
        if bb[2] < z1 and bb[5] > z0 - LUG_L:
            s = cq.Shape.cast(shp)
            cen = s.Center()
            big = s.scale(1.0) if CLEAR <= 0 else s.transformGeometry(
                cq.Matrix([[1 + CLEAR / 10, 0, 0, -cen.x * CLEAR / 10],
                           [0, 1 + CLEAR / 10, 0, -cen.y * CLEAR / 10],
                           [0, 0, 1 + CLEAR / 10, -cen.z * CLEAR / 10]]))
            body = body.cut(cq.Workplane().add(big))
            cut_names.append(nm)
    # 뚫고 남은 아주 작은 조각(짐벌 나사 둘레 등)은 버림
    solids = [s for s in body.val().Solids() if s.Volume() > 50]
    body = cq.Workplane().add(cq.Compound.makeCompound(solids))
    return body, cut_names, lug_top


def main():
    import cadquery as cq
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    body, cut_names, lug_top = build()
    OUT.mkdir(parents=True, exist_ok=True)
    cq.exporters.export(body, str(OUT / "thumb_base_v1.step"))
    cq.exporters.export(body, str(OUT / "thumb_base_v1.stl"), tolerance=0.05, angularTolerance=0.1)
    s = body.val()
    # 조각마다 따로 (SolidWorks는 조각이 여럿인 STEP을 조립으로 열어서, 부품으로 넣으려면 하나씩)
    for i, so in enumerate(s.Solids()):
        cq.exporters.export(cq.Workplane().add(so), str(OUT / f"thumb_base_v1_part{i + 1}.step"))
    for i, so in enumerate(s.Solids()):
        bb = so.BoundingBox()
        print(f"받침 v1 조각 {i + 1}: 부피 {so.Volume():.0f} mm³ · x {bb.xmin:.1f}~{bb.xmax:.1f} · y {bb.ymin:.1f}~{bb.ymax:.1f} · z {bb.zmin:.1f}~{bb.zmax:.1f} mm")
    print(f"축 귀 위쪽 중심 {np.round(lug_top, 2)} mm · 판을 지나가 뚫은 부품: {sorted(set(cut_names))}")
    print(f"저장: {OUT / 'thumb_base_v1.step'} · .stl")


if __name__ == "__main__":
    main()
