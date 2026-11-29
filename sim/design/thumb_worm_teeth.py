"""웜·웜휠 실제 톱니 모양 (모듈 0.5 · 압력각 20° · 줄 1개 · 1:40) — thumb_mech_v2.py 가 씀

  python sim/design/thumb_worm_teeth.py        맞물림 확인 (웜을 40배로 같이 돌리며 겹침) → results/thumb_worm_mesh.csv

- 웜: 사다리꼴 나사산(축 방향 피치 π·m, 산 각도 20°)을 나선으로 쓸어 만든 것. 피치 지름 6 mm, 바깥 7 mm
- 웜휠: 헬리컬 톱니 근사 — 웜 나선 각도(진행 각) 만큼 비틀어 뽑은 사다리꼴 톱니. 진짜 웜휠의 오목한(목 있는) 톱니는 아님
  → 맞물림이 완벽하진 않음: 겹침으로 확인하고, 실제로는 규격 제품(모듈 0.5, 1:40)을 쓸 것
좌표·각도 약속은 thumb_mech_v2.py 와 같음 (E1 = 0°, E1→E2 방향 +)
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

HERE = Path(__file__).resolve().parent
PA = math.radians(20.0)                       # 압력각


def worm_params(m, worm_od):
    d1 = worm_od - 2 * m                      # 피치 지름
    p = math.pi * m                           # 축 방향 피치 (줄 1개 → 리드 = p)
    gamma = math.atan(p / (math.pi * d1))     # 진행 각
    return d1, p, gamma


def tooth_halfwidth(r, r_pitch, s_half):
    """사다리꼴 톱니 반폭: 피치 원에서 s_half, 바깥으로 갈수록 압력각만큼 좁아짐"""
    return s_half - (r - r_pitch) * math.tan(PA)


def wheel_solid(cq, origin, e1, normal_d, m, z, width, sector, worm_od, twist_sign=1):
    """웜휠 부채꼴 (톱니 포함) — origin 에서 normal_d 방향으로 width 만큼"""
    r_p = m * z / 2
    r_tip, r_root = r_p + m, r_p - 1.25 * m
    s_half = math.pi * m / 4
    pitch_ang = 2 * math.pi / z
    a0, a1 = math.radians(sector[0]), math.radians(sector[1])
    pts = [(0.0, 0.0), (r_root * math.cos(a0), r_root * math.sin(a0))]
    # 톱니 가운데 = 반 피치 + k 피치 (0° 는 톱니 사이 골 → 웜 나사산이 0° 에서 맞물림)
    k0 = math.ceil((a0 - pitch_ang / 2) / pitch_ang)
    k = k0
    while True:
        c = pitch_ang / 2 + k * pitch_ang
        d_root = tooth_halfwidth(r_root, r_p, s_half) / r_root
        if c - d_root < a0 + 1e-6:
            k += 1
            continue
        if c + d_root > a1 - 1e-6:
            break
        d_tip = tooth_halfwidth(r_tip, r_p, s_half) / r_tip
        for r, ang in ((r_root, c - d_root), (r_tip, c - d_tip), (r_tip, c + d_tip), (r_root, c + d_root)):
            pts.append((r * math.cos(ang), r * math.sin(ang)))
        k += 1
    pts.append((r_root * math.cos(a1), r_root * math.sin(a1)))
    # 평면 y축 = normal × xDir 이므로 E2 쪽이 + 가 되게 y 부호 맞춤
    yaxis = np.cross(normal_d, e1)
    e2 = np.cross(e1, normal_d) * 0 + np.array([0.0, 1.0, 0.0])
    sgn = 1.0 if np.dot(yaxis, e2) > 0 else -1.0
    pts = [(x, sgn * y) for x, y in pts]
    _, _, gamma = worm_params(m, worm_od)
    twist = math.degrees(width * math.tan(gamma) / r_p) * twist_sign
    wp = cq.Workplane(cq.Plane(origin=cq.Vector(*origin), xDir=cq.Vector(*e1), normal=cq.Vector(*normal_d)))
    return wp.polyline(pts).close().twistExtrude(width, twist)


def worm_solid(cq, center, e1, e2, a, m, worm_od, length, phase_deg=0.0):
    """웜 (나사산 포함). 축 = e2, 나사산 산꼭대기가 center 에서 −e1 쪽(휠 쪽)을 향함 (phase 0)"""
    d1, p, _ = worm_params(m, worm_od)
    r_p, r_tip, r_root = d1 / 2, d1 / 2 + m, d1 / 2 - 1.25 * m
    s_half = p / 4
    L = length + 2 * p
    helix = cq.Wire.makeHelix(pitch=p, height=L, radius=r_root - 0.3, center=cq.Vector(0, 0, -L / 2))
    w_root = tooth_halfwidth(r_root - 0.3, r_p, s_half)
    w_tip = tooth_halfwidth(r_tip, r_p, s_half)
    prof = [(r_root - 0.3, -L / 2 - w_root), (r_tip, -L / 2 - w_tip), (r_tip, -L / 2 + w_tip), (r_root - 0.3, -L / 2 + w_root)]
    thread = cq.Workplane("XZ").polyline(prof).close().sweep(cq.Workplane().add(helix), isFrenet=True)
    core = cq.Workplane().add(cq.Solid.makeCylinder(r_root, length, cq.Vector(0, 0, -length / 2)))
    trim = cq.Workplane().add(cq.Solid.makeCylinder(r_tip + 1, length, cq.Vector(0, 0, -length / 2)))
    w = core.union(thread.intersect(trim)).val()
    # 나선이 z = −L/2 에서 +x 로 시작 → z = 0 에서 산꼭대기가 +x 에 오도록 L/2 만큼(정수 피치가 아니면) 돌려 맞춤
    turns = (L / 2) / p
    w = w.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), -360.0 * (turns - math.floor(turns)) + phase_deg)
    # 지역 좌표 → 손 좌표: x → −e1, z → e2 (y = z × x = a)
    pl = cq.Plane(origin=cq.Vector(*center), xDir=cq.Vector(*(-np.asarray(e1))), normal=cq.Vector(*e2))
    return w.moved(cq.Location(pl))


def mesh_check():
    """웜휠(받침과 같이 θ)·웜(40θ) 을 같이 돌리며 겹침 → 방향·비틀림 부호 고르기"""
    import cadquery as cq
    import thumb_mech_v2 as mv
    s_end = mv.S_PLATE + mv.HUB_L
    q = mv.on_axis(s_end - mv.WHEEL_T)
    qc = mv.on_axis(s_end - mv.WHEEL_T / 2)
    d1, p, gamma = worm_params(mv.M, mv.WORM_OD)
    wc = qc + (mv.M * mv.Z / 2 + d1 / 2) * mv.E1
    A = np.array(mv.A)
    rows = []
    best = None
    for tw in (+1, -1):
        wheel = wheel_solid(cq, q, mv.E1, mv.D, mv.M, mv.Z, mv.WHEEL_T, mv.SECTOR, mv.WORM_OD, tw).val()
        for ws in (+1, -1):
            worst = 0.0
            for th in (0.0, -2.25, -4.5, -6.75, -9.0, -30.0):
                wh = wheel.rotate(cq.Vector(*mv.P), cq.Vector(*(mv.P + A)), th) if th else wheel
                wo = worm_solid(cq, wc, mv.E1, mv.E2, A, mv.M, mv.WORM_OD, mv.WORM_L, phase_deg=ws * mv.Z * th)
                v = wh.intersect(wo).Volume()
                rows.append((tw, ws, th, v))
                worst = max(worst, v)
            print(f"휠 비틀림 {tw:+d} · 웜 회전 방향 {ws:+d}: 최대 겹침 {worst:.2f} mm³")
            if best is None or worst < best[0]:
                best = (worst, tw, ws)
    print(f"고름: 휠 비틀림 {best[1]:+d} · 웜 회전 방향 {best[2]:+d} (최대 겹침 {best[0]:.2f} mm³)")
    with open(HERE / "results" / "thumb_worm_mesh.csv", "w", newline="", encoding="utf-8-sig") as fp:
        wr = csv.writer(fp)
        wr.writerow(["wheel_twist_sign", "worm_dir_sign", "base_angle_deg", "overlap_mm3"])
        for r in rows:
            wr.writerow([r[0], r[1], r[2], f"{r[3]:.3f}"])
    return best


if __name__ == "__main__":
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    mesh_check()
