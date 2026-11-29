"""엄지 받침 웜기어 배치 1차 (외형만 — 톱니 없음) + 0 ~ −75° 간섭 확인

  python sim/design/thumb_worm_cad.py

결정 (11/20): 받침은 웜기어로 돌림 (thumb_torque.py: 5 N 집기 최악 440 mN·m → SCS0009 직결 불가, 1:40 이면 27.5 mN·m)
- 웜휠: 모듈 M, 톱니 Z → 기준 지름 M·Z. 받침 축과 같은 축, 축 귀 끝에 붙어 받침과 같이 돎. 받침이 90°만 돌아서 부채꼴(SECTOR_DEG)
- 웜: 줄 1개, 바깥지름 WORM_OD, 길이 WORM_L. 축은 y 방향(받침 축과 직각), 손목 쪽에 고정
- SCS0009: 웜 끝(y −쪽)에 붙어 웜을 계속 돌림 — 몸통 23.2 × 12.1 × 25.25 mm 상자로 대신
실제 톱니 모양은 SolidWorks Toolbox / MISUMI 모델로 바꿀 것. 여기선 차지하는 공간만 봄.
결과: cad/thumb_worm_v1.step (웜휠 = 돌아가는 쪽 / 웜·서보 = 고정 쪽, 엄지 3 mm 띄운 좌표), results/thumb_worm_check.csv
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import thumb_base_cad as tb      # noqa: E402
import thumb_interference as ti  # noqa: E402

HERE = Path(__file__).resolve().parent
LIFT = 3.0
M, Z = 0.5, 40                     # 모듈 · 톱니 수 → 1:40 (줄 1개 웜)
WHEEL_T = 4.0                      # 웜휠 두께
SECTOR_DEG = 120.0                 # 웜휠 부채꼴 각도 (받침 90° + 여유)
WORM_OD, WORM_L = 7.0, 14.0
WHEEL_AT_Z = 6.0                   # 웜휠 가운데가 놓이는 축 위 점의 높이 (띄우기 전 좌표, mm) — 축 귀 끝 근처
SERVO = (12.1, 23.2, 25.25)        # SCS0009 몸통 (x 두께, y 길이(축 방향), z 높이) — 축이 y 방향이 되게 눕힘
SERVO_GAP = 4.0                    # 웜 끝 ↔ 서보 몸통 사이 (커플링·축 자리). v1(0 mm)은 −35° 부터 웜휠이 서보에 닿음
ANGLES = list(range(0, -76, -5))


def frame():
    """받침 축 기준 직교 좌표: a = 축, e1 = 축에 수직·손바닥 앞(+x)쪽, e2 = y"""
    a = np.array(tb.AXIS)
    e2 = np.array([0.0, 1.0, 0.0])
    e1 = np.cross(e2, a)
    return a, e1 / np.linalg.norm(e1), e2


def build():
    import cadquery as cq
    a, e1, e2 = frame()
    q = tb.axis_point_at_z(WHEEL_AT_Z) + np.array([0, 0, LIFT])        # 웜휠 가운데 (띄운 좌표)
    r_pitch = M * Z / 2
    r_tip = r_pitch + M
    center_dist = r_pitch + (WORM_OD / 2 - M)                          # 웜 기준 반지름 ≈ 바깥 반지름 − 모듈

    # 웜휠: 부채꼴 — 웜 쪽(+e1)을 가운데로, 받침이 0 → −90° 돌 때 웜과 맞물리는 범위를 덮게
    wp = cq.Workplane(cq.Plane(origin=cq.Vector(*(q - a * WHEEL_T / 2)), xDir=cq.Vector(*e1), normal=cq.Vector(*a)))
    half = math.radians(SECTOR_DEG / 2)
    mid = math.radians(45.0)            # 받침이 −90~0° 도는 동안 맞물림 점이 휠 위에서 0~90° 이동 → 가운데 45°
    pts = [(0, 0)] + [(r_tip * math.cos(mid + t), r_tip * math.sin(mid + t)) for t in np.linspace(-half, half, 25)]
    wheel = wp.polyline(pts).close().extrude(WHEEL_T).cut(
        wp.circle(tb.SHAFT_D / 2).extrude(WHEEL_T))                     # 축 구멍

    # 웜: 축 y 방향, 휠과 맞물리는 점 = q + center_dist·e1
    wc = q + center_dist * e1
    worm = cq.Workplane().add(cq.Solid.makeCylinder(WORM_OD / 2, WORM_L,
                                                    cq.Vector(*(wc - e2 * WORM_L / 2)), cq.Vector(*e2)))
    # 서보: 웜의 y − 쪽 끝에 붙임 (몸통 상자, 웜 축이 상자 가운데를 지나게)
    sx, sy, sz = SERVO
    s0 = wc - e2 * (WORM_L / 2 + SERVO_GAP + sy / 2)
    servo = cq.Workplane().add(cq.Solid.makeBox(sx, sy, sz, cq.Vector(*(s0 - np.array([sx / 2, sy / 2, sz / 2])))))
    return wheel, worm, servo, q, wc


def main():
    import cadquery as cq
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    wheel, worm, servo, q, wc = build()
    print(f"웜휠 가운데 {np.round(q, 1)} · 웜 가운데 {np.round(wc, 1)} mm (엄지 3 mm 띄운 좌표)")
    out = HERE / "cad" / "thumb_worm_v1.step"
    asm = cq.Assembly().add(wheel, name="worm_wheel").add(worm, name="worm").add(servo, name="SCS0009_worm")
    asm.save(str(out))

    # 간섭: 돌아가는 쪽 = 엄지 덩어리 + 받침 + 웜휠 / 고정 쪽 = 깎은 손바닥 판·손목 받침 + 나머지 + 웜 + 서보
    thumb, static_bb = ti.split_parts()
    cutp = {nm: max(cq.importers.importStep(str(HERE / "cad" / f"{nm}_cut_v1.step")).val().Solids(),
                    key=lambda s: s.Volume()) for nm in ("R-Hand_Plate", "R-Wrist_Interface")}
    static_bb = [(nm, cutp.get(nm, ss), (cutp[nm].BoundingBox() if nm in cutp else sb)) for nm, ss, sb in static_bb]
    lift = cq.Vector(0, 0, -LIFT)       # 웜·서보는 띄운 좌표로 만들었으니, sweep 이 다시 띄울 것을 생각해 내려 둠
    static_bb += [("웜", worm.val(), worm.val().BoundingBox()), ("웜 서보", servo.val(), servo.val().BoundingBox())]
    wheel_down = wheel.val().translate(lift)
    moving = thumb + ti.base_pieces() + [("웜휠", wheel_down)]
    # sweep 은 moving 만 띄우고 static 은 그대로 → 웜·서보는 이미 띄운 좌표라 그대로 둠
    rows = ti.sweep(moving, static_bb, LIFT, ANGLES, verbose=False)
    tot = {a: 0.0 for a in ANGLES}
    new = {a: 0.0 for a in ANGLES}
    for a, m, s, v in rows:
        tot[a] += v
        if m == "웜휠" or s in ("웜", "웜 서보"):
            new[a] += v
    for a in ANGLES:
        top = ", ".join(f"{m}↔{s} {v:.0f}" for aa, m, s, v in rows if aa == a and (m == "웜휠" or s in ("웜", "웜 서보")))
        print(f"{a:4d}° | 전체 {tot[a]:6.1f} mm³ · 웜기어 관련 {new[a]:6.1f} mm³ {('| ' + top) if top else ''}")
    with open(HERE / "results" / "thumb_worm_check.csv", "w", newline="", encoding="utf-8-sig") as fp:
        w = csv.writer(fp)
        w.writerow(["angle_deg", "moving_part", "static_part", "overlap_mm3"])
        for a, m, s, v in rows:
            w.writerow([a, m, s, f"{v:.1f}"])
    print("저장:", out.name, "· results/thumb_worm_check.csv")


if __name__ == "__main__":
    main()
