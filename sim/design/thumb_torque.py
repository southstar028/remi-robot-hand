"""엄지 받침 모터가 버텨야 하는 토크 (다음 과제 5번 · K 프롬프트)

  python sim/design/thumb_torque.py

받침 회전축(중심 (28.1, 24.5, 26.2) mm, 방향 (−0.5, 0, 0.866)) 기준 토크 = 축에 걸리는 비트는 힘 (N·m)
1) 무게: 제작사 STEP 부품의 부피 × 밀도(가정) → 질량·무게중심. 엄지 덩어리 + 받침 v2h(웜휠 포함, 11/25) (방식 A, 3 mm 띄움 — 토크엔 영향 없음)
   - 손 방향: remi_scene.xml 처럼 손가락이 위(+z), 중력 −z
   - 최악: 손을 어떤 방향으로 들어도 나올 수 있는 가장 큰 무게 토크 = g·|축 × Σm(r−중심)| (각도와 무관)
2) 집는 힘: 엄지 끝(시뮬 site tip4)에 F(2 N, 5 N)가 축을 가장 크게 비트는 방향으로 걸릴 때 = F × (엄지 끝 ↔ 축 거리)
   - 엄지 끝 위치: thumb_hinge 모델, 받침 각도마다 엄지 굽힘 −30~90° 중 축에서 가장 먼 자세 (최악) · −10/−40/−60° 는 실제 닿는 자세도
3) SCS0009 토크와 비교 (Feetech 공식 사양서, 4.8 V): 최대(정지) 1.89 kg·cm = 0.185 N·m · 정격 0.65 kg·cm = 0.064 N·m
   웜기어 1:40: 효율 η = tan λ / tan(λ + atan μ) (마찰계수 μ 0.1·0.2·0.3 가정) → 모터에 필요한 토크 = 받침 토크 / (40·η)
결과: results/thumb_torque.csv · thumb_torque.png
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cad_step                  # noqa: E402
import thumb_base_cad as tb      # noqa: E402
import thumb_gap as tg           # noqa: E402
import thumb_interference as ti  # noqa: E402
import thumb_model as tm         # noqa: E402

HERE = Path(__file__).resolve().parent
G = 9.81
ANGLES = list(range(0, -91, -10))
FORCES = (2.0, 5.0)                       # 집는 힘 (N)
SERVO_G = 9.0                             # SCS0009 1개 무게 (g) — 제조사 값 확인 필요, 같은 크기 소형 서보 수준으로 가정
# SCS0009 — Feetech 공식 사양서(SCS0009-Specifications.pdf, 2020-11-23 A/0) 5. 전기 특성 (11/27 확인)
#   4.8 V: 최대(정지) 1.89 kg·cm · 정격 0.65 kg·cm  /  6 V: 2.3 · 0.75 kg·cm
#   우리 전원 = 5 V 어댑터(실측 4.9 V, hardware/remi_bringup/README.md) → 4.8 V 값 사용 (보수적)
STALL_NM = 1.89 * 9.81 / 100              # 4.8 V 최대 1.89 kg·cm
RATED_NM = 0.65 * 9.81 / 100              # 4.8 V 정격 0.65 kg·cm
# 웜기어 효율 η = tan λ / tan(λ + φ), φ = atan μ (리드각 λ, 마찰계수 μ). μ 는 재질·윤활이 안 정해져 범위로 봄 (확인 필요)
#   우리 웜: 모듈 0.5, 한 줄, 피치원 지름 6 mm (thumb_mech_v2: 바깥 7 − 2 × 0.5) → λ = atan(π·0.5 / (π·6)) = 4.76°
#   시판 예: 모듈 0.5 40잇 웜휠 짝 웜 피치원 11 mm(리드각 2°36', SDP-SI KPG0.5-40R1 검색 결과) → λ ≈ 2.6°
WORM_RATIO = 40
LEAD_DEG = {"우리 설계 (웜 피치원 6 mm)": math.degrees(math.atan(0.5 / 6.0)),
            "시판 예 (웜 피치원 11 mm)": math.degrees(math.atan(0.5 / 11.0))}
MU = (0.1, 0.2, 0.3)                      # 마찰계수 가정: 윤활한 금속-플라스틱 ~ 마른 플라스틱끼리


def worm_eff(lead_deg, mu):
    lam = math.radians(lead_deg)
    return math.tan(lam) / math.tan(lam + math.atan(mu))
STEEL = ("Pin", "screw", "Screw", "Rod", "washer", "STD00", "thermoplastique")


def density(nm):
    """g/mm³ (가정): 핀·나사·로드·와셔 = 강철 7.85 · 부싱 = 엔지니어링 플라스틱 1.4 · 나머지 3D 프린팅 = PLA 1.24 (꽉 채움)"""
    if any(k in nm for k in STEEL):
        return 7.85e-3
    if "Bushing" in nm:
        return 1.4e-3
    return 1.24e-3


def mass_props(nm, shp):
    vol = shp.Volume()
    m = SERVO_G if "SCS0009" in nm else vol * density(nm)
    c = shp.Center()
    return m / 1000.0, np.array([c.x, c.y, c.z]) / 1000.0     # kg, m


def rot(v, axis, deg):
    a = np.asarray(axis) / np.linalg.norm(axis)
    t = math.radians(deg)
    return v * math.cos(t) + np.cross(a, v) * math.sin(t) + a * (a @ v) * (1 - math.cos(t))


def main():
    import cadquery as cq
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    parts = cad_step.read_parts()
    total = sum(mass_props(nm, cq.Shape.cast(s))[0] for nm, s, b in parts)
    # 11/25: 받침은 최종 v2h(cad/thumb_mech_v2_moving.step — 웜휠·허브 포함). 예전엔 받침 v1(ti.base_pieces())
    base = [(f"받침 v2-{i + 1}", x) for i, x in
            enumerate(cq.importers.importStep(str(HERE / "cad" / "thumb_mech_v2_moving.step")).val().Solids())]
    group = [(nm, cq.Shape.cast(s)) for nm, s, b in parts if ti.is_thumb(nm, b)] + base
    props = [mass_props(nm, s) for nm, s in group]
    m_tot = sum(m for m, _ in props)
    piv = np.array(tb.PIVOT) / 1000.0
    ax = np.array(tb.AXIS)
    R = sum(m * (c - piv) for m, c in props)                  # kg·m
    print(f"손 전체 무게(가정으로 계산) {1000 * total:.0f} g (제작사 약 400 g) · 돌아가는 덩어리 {1000 * m_tot:.1f} g")
    worst_grav = G * np.linalg.norm(np.cross(ax, R))
    print(f"무게 토크 최악(손 방향 아무렇게나): {1000 * worst_grav:.1f} mN·m")

    # 엄지 끝 ↔ 축 거리 (시뮬 hinge 모델)
    model = tm.load(0.0, axis=tm.TILT_AXIS, hinge=True)
    p_mm, a = np.array(tb.PIVOT), ax

    def dist_to_axis(pt):
        d = pt - p_mm
        return np.linalg.norm(d - (d @ a) * a) / 1000.0         # m

    rows = []
    for ang in ANGLES:
        grav_up = G * (a @ np.cross(rot(R, ax, ang), np.array([0, 0, -1.0])))     # 손가락 위, 중력 −z
        tips = tg.tip_grid(model, {"thumb_base": float(ang)})[3]                  # 엄지 끝 [굽힘, 벌림, 3] mm
        dmax = max(dist_to_axis(t) for t in tips.reshape(-1, 3))
        row = {"angle": ang, "grav_up": grav_up, "d_max": dmax}
        for F in FORCES:
            row[f"pinch_{F:g}"] = F * dmax
        rows.append(row)

    # 실제로 닿는 자세 (−10 검지 · −40 중지 · −60 약지)
    contact = {}
    for ang, name in ((-10, "Index"), (-40, "Middle"), (-60, "Ring")):
        r = {x["finger"]: x for x in tg.min_gaps(tg.tip_grid(model, {"thumb_base": float(ang)}))}[name]
        contact[ang] = (name, dist_to_axis(r["thumb_tip"]))

    print("\n각도 | 무게(손 위로) | 엄지 끝↔축 최대 | 집는 힘 2 N | 5 N   (mN·m)")
    for r in rows:
        print(f"{r['angle']:4d}° | {1000 * r['grav_up']:7.1f} | {1000 * r['d_max']:5.1f} mm | "
              f"{1000 * r['pinch_2']:6.1f} | {1000 * r['pinch_5']:6.1f}")
    print("\n실제 닿는 자세:")
    for ang, (name, d) in contact.items():
        print(f"  {ang}° {tg.KOR[name]}: 엄지 끝↔축 {1000 * d:.1f} mm → 2 N {2 * d * 1000:.1f} · 5 N {5 * d * 1000:.1f} mN·m")

    need = max(abs(r["grav_up"]) for r in rows) + max(r["pinch_5"] for r in rows)
    need_w = worst_grav + max(r["pinch_5"] for r in rows)
    print(f"\n필요 토크(최악, 5 N + 무게): {1000 * need_w:.0f} mN·m · SCS0009 정격 {1000 * RATED_NM:.0f} · 최대 {1000 * STALL_NM:.0f} mN·m")
    print(f"  직결: 정격 대비 {need_w / RATED_NM:.1f}배 · 최대 대비 {need_w / STALL_NM:.1f}배")
    worm_rows = []
    print(f"  웜기어 1:{WORM_RATIO} — 효율 = 리드각·마찰계수로 계산 (마찰계수는 가정)")
    for lab, lead in LEAD_DEG.items():
        for mu in MU:
            eta = worm_eff(lead, mu)
            m_need = need_w / (WORM_RATIO * eta)
            lock = "셀프 로킹(μ > tan λ)" if mu > math.tan(math.radians(lead)) else "역구동 가능"
            worm_rows.append((lab, lead, mu, eta, m_need, lock))
            print(f"    {lab} 리드각 {lead:.2f}° · μ {mu}: 효율 {eta:.2f} → 모터 {1000 * m_need:.1f} mN·m "
                  f"(정격의 {100 * m_need / RATED_NM:.0f}%) · {lock}")

    out = HERE / "results"
    with open(out / "thumb_torque.csv", "w", newline="", encoding="utf-8-sig") as fp:
        w = csv.writer(fp)
        w.writerow(["angle_deg", "gravity_hand_up_mNm", "thumbtip_axis_max_mm", "pinch2N_mNm", "pinch5N_mNm"])
        for r in rows:
            w.writerow([r["angle"], f"{1000 * r['grav_up']:.1f}", f"{1000 * r['d_max']:.1f}",
                        f"{1000 * r['pinch_2']:.1f}", f"{1000 * r['pinch_5']:.1f}"])
        w.writerow([])
        w.writerow(["worst_gravity_any_orientation_mNm", f"{1000 * worst_grav:.1f}"])
        w.writerow(["rotating_mass_g", f"{1000 * m_tot:.1f}", "hand_total_mass_g", f"{1000 * total:.0f}"])
        w.writerow(["SCS0009_rated_mNm_4.8V", f"{1000 * RATED_NM:.1f}", "SCS0009_stall_mNm_4.8V", f"{1000 * STALL_NM:.1f}",
                    "source", "Feetech SCS0009 spec A/0 2020-11-23"])
        w.writerow([])
        w.writerow(["worm", "lead_deg", "mu_assumed", "efficiency", "motor_need_mNm", "motor_pct_of_rated", "self_locking"])
        for lab, lead, mu, eta, m_need, lock in worm_rows:
            w.writerow([lab, f"{lead:.2f}", mu, f"{eta:.2f}", f"{1000 * m_need:.1f}", f"{100 * m_need / RATED_NM:.0f}", lock])
    plot(rows, worst_grav, out / "thumb_torque.png")
    print("저장: results/thumb_torque.csv · .png")


def plot(rows, worst_grav, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import thumb_rotate as tr
    tr.setup_font()
    A = [r["angle"] for r in rows]
    fig, ax = plt.subplots(figsize=(7.5, 4.8), dpi=150)
    ax.plot(A, [1000 * (r["pinch_5"] + worst_grav) for r in rows], color="#e34948", lw=2, marker="o", ms=5,
            label="5 N 집기 + 무게(최악)")
    ax.plot(A, [1000 * (r["pinch_2"] + worst_grav) for r in rows], color="#eb6834", lw=2, marker="o", ms=5,
            label="2 N 집기 + 무게(최악)")
    ax.plot(A, [1000 * abs(r["grav_up"]) for r in rows], color="#2a78d6", lw=2, marker="o", ms=5,
            label="무게만 (손가락 위로)")
    ax.axhline(1000 * STALL_NM, color="#52514e", ls="--", lw=1)
    ax.text(A[-1], 1000 * STALL_NM, " SCS0009 최대(4.8 V)", va="bottom", ha="right", fontsize=9, color="#52514e")
    ax.axhline(1000 * RATED_NM, color="#a3a29b", ls="--", lw=1)
    ax.text(A[-1], 1000 * RATED_NM, " SCS0009 정격(4.8 V)", va="bottom", ha="right", fontsize=9, color="#52514e")
    ax.set_xlabel("엄지 받침 관절 각도 (°, - = 손바닥 쪽)")
    ax.set_ylabel("받침 축에 걸리는 토크 (mN·m)")
    ax.set_title("엄지 받침 모터가 버텨야 하는 토크", fontsize=11, loc="left")
    ax.set_xticks(A)
    ax.set_xlim(A[0] + 3, A[-1] - 3)
    ax.set_ylim(bottom=0)
    ax.grid(axis="y", color="#e5e4df", lw=0.8)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.legend(frameon=False, fontsize=9, loc="upper center", bbox_to_anchor=(0.5, -0.14), ncol=3)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


if __name__ == "__main__":
    main()
