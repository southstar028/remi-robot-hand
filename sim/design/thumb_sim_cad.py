"""노션 8. 다음 과제 I·J — CAD 받침(v2h)·웜 기구를 시뮬에 넣고, 돌리며 부딪힘·손끝 거리 확인

  python sim/design/thumb_sim_cad.py            I + J 전부 (몇 분 걸림)
  python sim/design/thumb_sim_cad.py --only-i   I 만 (모델 만들기 · 좌표 확인 · 0° 거리 · 그림)

I. CAD 부품을 시뮬에 넣기
  - cad/thumb_mech_v2_moving.step(받침 2조각) → 회전 관절 thumb_base 안에 메시로 (엄지와 같이 돎)
  - cad/thumb_mech_v2_fixed.step(축 핀·웜·웜 서보·멈춤 핀·브래킷) → 손바닥(r_wrist_interface)에 고정 메시로
  - STEP 좌표(mm) = 시뮬 모델 원래 좌표(mm). 받침 STEP 은 엄지 원래 높이 기준, 고정 부품 STEP 은 3 mm 띄운 높이 기준
  - 확인: 손 STEP 의 엄지 서보와 시뮬 엄지 서보 위치가 맞는지 · 0° 손끝 거리 (띄움 0 이면 6.1 · 38.7 · 72.0 mm 그대로)
J. 부딪힘 · 손끝 거리
  - 노션 안은 "손가락 = 캡슐, 손바닥·받침 = 상자". 여기서는 부품마다 MuJoCo 볼록 껍질(convex hull) 충돌 모양을 씀
    (캡슐·상자보다 실제 모양에 가깝고 따로 맞출 필요 없음. 대신 오목한 부품은 안쪽까지 찬 것으로 봄 → 겹침을 많게 셈)
  - 받침 관절 0 ~ −90° (5°씩) × 엄지 굽힘 −30 ~ 90° (10°씩) × 벌림 −20 · 0 · 20°, 다른 손가락은 편 자세(0°)
  - 짝: 엄지 쪽(엄지 덩어리 + 받침) ↔ 다른 손가락 · 웜 기구 · 손바닥 판·손목 받침(프레임 — 11/25 깎지 않기로 해서 따로 셈)
    받침 ↔ 웜 기구는 CAD 정밀 검사(thumb_mech_v2.py)로 이미 0 이라 뺌 (볼록 껍질로는 일부러 맞물린 톱니·핀이 겹쳐 보임)
  - 손끝 거리: thumb_gap.py 와 같은 방식 (손끝 점 사이, 모든 자세 중 최소)
결과: models/thumb_cad.xml · results/thumb_sim_cad.csv · thumb_sim_cad_gaps.png · thumb_sim_cad_view.png · cad/sim_mesh/*.stl
원본 sim/AH_Right/mjcf 파일은 읽기만 한다.
"""
import csv
import math
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cad_step                  # noqa: E402
import thumb_gap as tg           # noqa: E402
import thumb_interference as ti  # noqa: E402
import thumb_model as tm         # noqa: E402

HERE = Path(__file__).resolve().parent
RESULTS = HERE / "results"
MESH_DIR = HERE / "cad" / "sim_mesh"
LIFT = 3.0
ANGLES = np.arange(0, -90 - 1, -5)
T_FLEX = np.arange(-30.0, 90.0 + 0.5, 10.0)
T_ABD = (-20.0, 0.0, 20.0)
NEAR = 3.0                         # 이보다 가까우면(mm) 표에 "가까움"으로 적음
MECH_NAMES = ["축 핀", "웜", "웜 서보", "멈춤 핀", "고정 브래킷"]   # thumb_mech_v2.build_fixed 순서 (부피로 다시 확인)
FRAME_MESHES = ("r_hand_plate", "r_wrist_interface")


# ---------------------------------------------------------------- I
def export_meshes():
    """STEP → STL (mm). 받침 = base_*.stl, 고정 부품 = mech_*.stl"""
    import cadquery as cq
    MESH_DIR.mkdir(parents=True, exist_ok=True)
    out = {"base": [], "mech": []}
    mv = cq.importers.importStep(str(HERE / "cad" / "thumb_mech_v2_moving.step")).val().Solids()
    fx = cq.importers.importStep(str(HERE / "cad" / "thumb_mech_v2_fixed.step")).val().Solids()
    for kind, sols in (("base", mv), ("mech", fx)):
        for i, s in enumerate(sorted(sols, key=lambda x: -x.Volume())):
            p = MESH_DIR / f"{kind}_{i + 1}.stl"
            cq.exporters.export(cq.Workplane().add(s), str(p), tolerance=0.05, angularTolerance=0.2)
            out[kind].append((p, s.Volume()))
    return out


def mech_label(vol):
    """부피(mm³)로 고정 부품 이름 맞히기. 서보 = 상자(12.1 × 23.2 × 25.25 = 7088), 핀·웜·멈춤 핀은 작고 크기가 정해져 있음
    (축 핀 523 · 웜 397 · 멈춤 핀 81). 그 밖의 큰 것 = 브래킷 (판마다 바뀜: v2h 5029 · v2j 6390 · v2k 8624)"""
    import thumb_mech_v2 as mv
    if abs(vol - float(np.prod(mv.SERVO))) < 1.0:
        return "웜 서보"
    small = {"축 핀": 523, "웜": 397, "멈춤 핀": 81}
    k = min(small, key=lambda n: abs(small[n] - vol))
    return k if abs(small[k] - vol) < 50 else "고정 브래킷"


def make_xml(meshes, lift_mm=LIFT, for_render=False):
    text = tm.make_xml(0.0, axis=tm.TILT_AXIS, hinge=True, lift_mm=lift_mm, for_render=for_render)
    root = ET.fromstring(text)
    asset = root.find("asset")
    palm = root.find(".//body[@name='r_wrist_interface']")
    base = root.find(".//body[@name='thumb_base']")
    pivot = np.array(tm.PIVOT_MM) / 1000.0
    ET.SubElement(asset, "material", name="cad_base", rgba="0.95 0.55 0.2 1")
    ET.SubElement(asset, "material", name="cad_mech", rgba="0.35 0.55 0.85 1")
    for kind, items in meshes.items():
        for i, (p, vol) in enumerate(items):
            nm = f"cad_{kind}_{i + 1}"
            # meshdir(원본 assets 폴더) 기준 상대 경로 — 절대 경로면 다른 사람 컴퓨터에서 안 열림 (11/27)
            rel = os.path.relpath(p, tm.MJCF / "assets").replace("\\", "/")
            ET.SubElement(asset, "mesh", name=nm, file=rel, scale="0.001 0.001 0.001")
            if kind == "base":    # 받침 STEP 은 엄지 원래 높이 → thumb_base(=고정점+띄움) 기준 위치 = −고정점
                ET.SubElement(base, "geom", {"type": "mesh", "class": "visual", "mesh": nm, "name": nm,
                                             "material": "cad_base", "pos": tm._fmt(-pivot)})
            else:                 # 고정 부품 STEP 은 이미 띄운 높이 → 손바닥(원점) 기준 그대로
                ET.SubElement(palm, "geom", {"type": "mesh", "class": "visual", "mesh": nm, "name": nm,
                                             "material": "cad_mech", "pos": "0 0 0"})
    return ET.tostring(root, encoding="unicode")


def load(meshes, **kw):
    return tg.load_model_from_string(make_xml(meshes, **kw), tm.MJCF)


def world_verts(m, d, g):
    mid = m.geom_dataid[g]
    a, n = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
    V = m.mesh_vert[a:a + n]
    return d.geom_xpos[g] + V @ d.geom_xmat[g].reshape(3, 3).T


def check_coords(m):
    """손 STEP 의 엄지 서보(SCS0009 2개) 상자 ↔ 시뮬 엄지 받침 서보 상자 (띄움 0 모델, 관절 0°)"""
    import mujoco
    d = mujoco.MjData(m)
    mujoco.mj_kinematics(m, d)
    base = m.body("thumb_base").id
    sim = []
    for g in range(m.ngeom):
        if m.geom_bodyid[g] == base and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH \
                and mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, m.geom_dataid[g]) == "scs0009":
            V = world_verts(m, d, g) * 1000
            sim.append(np.r_[V.min(0), V.max(0)])
    step = [np.array(b) for nm, s, b in cad_step.read_parts() if ti.is_thumb(nm, b) and nm.startswith("SCS0009")]
    err = max(min(np.abs(a - b).max() for b in step) for a in sim) if sim and step else float("nan")
    return len(sim), len(step), err


# ---------------------------------------------------------------- J
def categories(m):
    """geom → 'thumb' (엄지 덩어리) · 'base' (CAD 받침) · 'finger' (다른 손가락) · 'frame' (손바닥 판·손목 받침) · 'mech' (웜 기구)"""
    import mujoco
    tb_id = m.body("thumb_base").id
    palm = m.body("r_wrist_interface").id

    def under(b, anc):
        while b > 0:
            if b == anc:
                return True
            b = m.body_parentid[b]
        return False
    cat = {}
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        mesh = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, m.geom_dataid[g]) or ""
        b = m.geom_bodyid[g]
        if nm.startswith("cad_base"):
            cat[g] = "base"
        elif nm.startswith("cad_mech"):
            cat[g] = "mech"
        elif under(b, tb_id):
            cat[g] = "thumb"
        elif b == palm and mesh in FRAME_MESHES:
            cat[g] = "frame"
        else:
            cat[g] = "finger"
    return cat


PAIRS = [("thumb", "finger"), ("base", "finger"), ("thumb", "mech"), ("thumb", "frame"), ("base", "frame")]


def geom_label(m, g, mech_names):
    import mujoco
    nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
    if nm in mech_names:
        return mech_names[nm]
    if nm.startswith("cad_base"):
        return "받침 v2-" + nm.rsplit("_", 1)[1]
    mesh = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, m.geom_dataid[g]) or "?"
    body = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or "?"
    return f"{mesh}@{body}"


def sweep(m, mech_names):
    import mujoco
    cat = categories(m)
    groups = {k: [g for g, c in cat.items() if c == k] for k in set(cat.values())}
    rows = []
    for a in ANGLES:
        kin = tg.Kin(m, {"thumb_base": float(a)})
        best = {p: (1e9, None) for p in PAIRS}
        for ab in T_ABD:
            for fx in T_FLEX:
                kin.set_each([(0.0, 0.0)] * 3 + [(float(fx), float(ab))])
                d = kin.d
                for p in PAIRS:
                    A, B = groups.get(p[0], []), groups.get(p[1], [])
                    for g1 in A:
                        for g2 in B:
                            # 둘러싼 공 사이 거리로 먼저 거름
                            gap = np.linalg.norm(d.geom_xpos[g1] - d.geom_xpos[g2]) - m.geom_rbound[g1] - m.geom_rbound[g2]
                            if gap > 0.01 or gap * 1000 > best[p][0]:
                                continue
                            dist = mujoco.mj_geomDistance(m, d, g1, g2, 0.01, None) * 1000.0
                            if dist < best[p][0]:
                                best[p] = (dist, (geom_label(m, g1, mech_names), geom_label(m, g2, mech_names), fx, ab))
        rows.append((int(a), best))
        line = " · ".join(f"{p[0]}↔{p[1]} {min(v, 10.0):5.1f}" for p, (v, _) in best.items())   # 10 = 10 mm 안에 없음
        print(f"  {a:4d}° | {line}", flush=True)
    return rows


def tip_gaps(m):
    out = []
    for a in ANGLES:
        r = {x["finger"]: x["gap_mm"] for x in tg.min_gaps(tg.tip_grid(m, {"thumb_base": float(a)}))}
        out.append((int(a), r))
        print(f"  {a:4d}° | 손끝 거리 검지 {r['Index']:5.1f} · 중지 {r['Middle']:5.1f} · 약지 {r['Ring']:5.1f} mm", flush=True)
    return out


def flex_limits(m, mech_names):
    """받침 각도마다 엄지 굽힘(벌림 0)을 5°씩 바꿔 가며 다른 손가락·웜 기구와 겹치지 않는 범위
    + 실제로 손가락에 닿는 자세(thumb_gap 최소 거리 자세)의 엄지 굽힘이 그 범위 안인지"""
    import mujoco
    cat = categories(m)
    T = [g for g, c in cat.items() if c in ("thumb", "base")]
    O = {k: [g for g, c in cat.items() if c == k] for k in ("finger", "mech")}
    flexes = np.arange(-30.0, 90.0 + 0.5, 5.0)
    target = {-10: "Index", -40: "Middle", -60: "Ring"}
    out = []
    for a in ANGLES:
        kin = tg.Kin(m, {"thumb_base": float(a)})
        ok = {k: [] for k in O}
        worst = {k: None for k in O}
        for fx in flexes:
            kin.set_each([(0.0, 0.0)] * 3 + [(float(fx), 0.0)])
            d = kin.d
            for k, B in O.items():
                best = (1e9, None)
                for g1 in T:
                    if cat[g1] == "base" and k == "mech":
                        continue
                    for g2 in B:
                        gap = np.linalg.norm(d.geom_xpos[g1] - d.geom_xpos[g2]) - m.geom_rbound[g1] - m.geom_rbound[g2]
                        if gap > 0:
                            continue
                        v = mujoco.mj_geomDistance(m, d, g1, g2, 0.005, None) * 1000
                        if v < best[0]:
                            best = (v, f"{geom_label(m, g1, mech_names)} / {geom_label(m, g2, mech_names)}")
                if best[0] > 0:
                    ok[k].append(fx)
                elif worst[k] is None or best[0] < worst[k][0]:
                    worst[k] = (best[0], fx, best[1])
        rng = {k: (min(v), max(v)) if v else None for k, v in ok.items()}
        # 닿는 자세 (손끝 거리 최소) 의 엄지 굽힘·벌림
        r = {x["finger"]: x for x in tg.min_gaps(tg.tip_grid(m, {"thumb_base": float(a)}))}
        near = min(r.values(), key=lambda x: x["gap_mm"])
        out.append(dict(angle=int(a), ok=ok, rng=rng, worst=worst, near=near))
        txt = " · ".join(f"{k} 안 겹침 굽힘 {('없음' if rng[k] is None else f'{rng[k][0]:.0f}~{rng[k][1]:.0f}°')}"
                         + (f" (빈 곳 있음)" if rng[k] and len(ok[k]) != int((rng[k][1] - rng[k][0]) / 5) + 1 else "")
                         for k in O)
        print(f"  {a:4d}° | {txt} | 가장 가까운 손가락 {tg.KOR[near['finger']]} {near['gap_mm']:.1f} mm @ 엄지 굽힘 {near['thumb_flex']:.0f}°/{near['thumb_abd']:+.0f}°", flush=True)
    return out


# ---------------------------------------------------------------- 그림
def render_views(meshes, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import mujoco
    import thumb_rotate as tr
    tr.setup_font()
    m = load(meshes, for_render=True)
    fig, axes = plt.subplots(1, 3, figsize=(15, 5.2), dpi=130)
    for ax, a in zip(axes, (0, -40, -60)):
        kin = tg.Kin(m, {"thumb_base": float(a)})
        kin.set_each([(0.0, 0.0)] * 3 + [(30.0, 0.0)])
        r = mujoco.Renderer(m, 700, 700)
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [0.01, 0.01, 0.045]
        cam.distance, cam.azimuth, cam.elevation = 0.2, 150, -25
        opt = mujoco.MjvOption()
        r.update_scene(kin.d, cam, opt)
        ax.imshow(r.render())
        r.close()
        ax.set_title(f"받침 관절 {a}° (주황 = CAD 받침, 파랑 = 웜 기구)", fontsize=10)
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot(gaps, coll, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import thumb_rotate as tr
    tr.setup_font()
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(13, 5), dpi=150)
    x = [a for a, _ in gaps]
    for nm in ("Index", "Middle", "Ring"):
        a1.plot(x, [r[nm] for _, r in gaps], marker="o", ms=4, lw=2, color=tr.COLORS[nm], label=f"엄지-{tg.KOR[nm]}")
    a1.set_title("손끝 최소 거리 (CAD 받침 넣은 모델, 3 mm 띄움)", fontsize=11, loc="left")
    a1.set_ylabel("mm")
    KOR = {"thumb": "엄지", "base": "받침", "finger": "다른 손가락", "mech": "웜 기구", "frame": "프레임(안 깎음)"}
    sty = {("thumb", "finger"): "#2a6fdb", ("base", "finger"): "#7a4cc2", ("thumb", "mech"): "#d0741c",
           ("thumb", "frame"): "#a3a29b", ("base", "frame"): "#cfcdc4"}
    for p in PAIRS:
        a2.plot([a for a, _ in coll], [b[p][0] for _, b in coll], marker="o", ms=3, lw=2, color=sty[p],
                label=f"{KOR[p[0]]}-{KOR[p[1]]}")
    a2.axhline(0, color="#52514e", lw=1)
    a2.set_title("부딪힘: 가장 가까운 거리 (음수 = 겹침, 볼록 껍질 기준)", fontsize=11, loc="left")
    a2.set_ylabel("mm (10 mm 이상은 10으로 표시)")
    for ax in (a1, a2):
        ax.set_xlabel("받침 관절 각도 (°, - = 손바닥 쪽)")
        ax.set_xlim(3, -93)
        ax.grid(axis="y", color="#e5e4df", lw=0.8)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        ax.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_flex(csv_path, path):
    """받침 각도별 엄지 굽힘 허용 범위(띠) + 실제 손가락에 닿는 자세의 엄지 굽힘(점)"""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import thumb_rotate as tr
    tr.setup_font()
    rows = list(csv.DictReader(open(csv_path, encoding="utf-8-sig")))
    A = [int(r["hinge_deg"]) for r in rows]
    fig, ax = plt.subplots(figsize=(8, 5), dpi=150)
    for i, r in enumerate(rows):
        okf = {float(x) for x in r["flex_ok_vs_fingers"].split()}
        okm = {float(x) for x in r["flex_ok_vs_mech"].split()}
        for fx in np.arange(-30.0, 90.0 + 0.5, 5.0):
            c = "#cfe3c8" if (fx in okf and fx in okm) else "#f2c9b8" if fx not in okm else "#f6e3a8"
            ax.add_patch(plt.Rectangle((A[i] - 2.5, fx - 2.5), 5, 5, color=c, lw=0))
    for nm in ("Index", "Middle", "Ring"):
        xs = [int(r["hinge_deg"]) for r in rows if r["nearest_finger"] == nm]
        ys = [float(r["nearest_thumb_flex"]) for r in rows if r["nearest_finger"] == nm]
        ax.plot(xs, ys, "o", color=tr.COLORS[nm], ms=6, label=f"{tg.KOR[nm]}에 가장 가까워지는 엄지 굽힘")
    from matplotlib.patches import Patch
    h, l = ax.get_legend_handles_labels()
    h += [Patch(color="#cfe3c8"), Patch(color="#f6e3a8"), Patch(color="#f2c9b8")]
    l += ["안 겹침", "다른 손가락 링크와 겹침", "웜 기구(서보·브래킷)와 겹침"]
    ax.legend(h, l, frameon=False, fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.13), ncol=3)
    ax.set_xlim(2.5, -92.5)
    ax.set_ylim(-32.5, 92.5)
    ax.set_xlabel("받침 관절 각도 (°, - = 손바닥 쪽)")
    ax.set_ylabel("엄지 굽힘 (°, - = 뒤로 젖힘)")
    ax.set_title("받침 각도별 엄지 굽힘 허용 범위 (벌림 0, 다른 손가락 편 자세, 볼록 껍질 기준)", fontsize=10, loc="left")
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def main():
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    meshes = export_meshes()
    mech_names = {f"cad_mech_{i + 1}": mech_label(v) for i, (p, v) in enumerate(meshes["mech"])}
    print("STL:", ", ".join(f"{p.name}({v:.0f} mm³{', ' + mech_names.get('cad_mech_' + p.stem.split('_')[1], '') if 'mech' in p.name else ''})"
                            for k in meshes for p, v in meshes[k]))
    m0 = load(meshes, lift_mm=0.0)
    n_sim, n_step, err = check_coords(m0)
    print(f"I. 좌표 확인: 엄지 서보 시뮬 {n_sim}개 ↔ 손 STEP {n_step}개, 상자 모서리 최대 차이 {err:.2f} mm")
    r0 = {x["finger"]: x["gap_mm"] for x in tg.min_gaps(tg.tip_grid(m0, {"thumb_base": 0.0}))}
    print(f"I. 0°·띄움 0: 검지 {r0['Index']:.1f} · 중지 {r0['Middle']:.1f} · 약지 {r0['Ring']:.1f} mm (기준 6.1 · 38.7 · 72.0)")
    m = load(meshes)
    print(f"I. 모델: 몸체 {m.nbody} · 모양 {m.ngeom} · 관절 thumb_base 범위 {np.degrees(m.jnt_range[m.joint('thumb_base').id]).round(0)}")
    tm.save(make_xml(meshes), HERE / "models" / "thumb_cad.xml")
    render_views(meshes, RESULTS / "thumb_sim_cad_view.png")
    print("저장: models/thumb_cad.xml · results/thumb_sim_cad_view.png")
    if "--only-i" in sys.argv:
        return
    if "--flex" in sys.argv:
        print("J-2. 받침 각도별 엄지 굽힘 허용 범위 (벌림 0, 5°씩, 다른 손가락은 편 자세)")
        rows = flex_limits(m, mech_names)
        with open(RESULTS / "thumb_sim_cad_flex.csv", "w", newline="", encoding="utf-8-sig") as fp:
            w = csv.writer(fp)
            w.writerow(["hinge_deg", "flex_ok_vs_fingers", "flex_ok_vs_mech", "worst_finger", "worst_mech",
                        "nearest_finger", "nearest_gap_mm", "nearest_thumb_flex", "nearest_thumb_abd"])
            for r in rows:
                f = lambda k: "" if r["rng"][k] is None else " ".join(f"{x:.0f}" for x in r["ok"][k])
                g = lambda k: "" if r["worst"][k] is None else f"{r['worst'][k][0]:.1f} mm @ {r['worst'][k][1]:.0f}° {r['worst'][k][2]}"
                n = r["near"]
                w.writerow([r["angle"], f("finger"), f("mech"), g("finger"), g("mech"), n["finger"],
                            f"{n['gap_mm']:.1f}", f"{n['thumb_flex']:.0f}", f"{n['thumb_abd']:.0f}"])
        plot_flex(RESULTS / "thumb_sim_cad_flex.csv", RESULTS / "thumb_sim_cad_flex.png")
        print("저장: results/thumb_sim_cad_flex.csv · thumb_sim_cad_flex.png")
        return
    if "--plot-flex" in sys.argv:
        plot_flex(RESULTS / "thumb_sim_cad_flex.csv", RESULTS / "thumb_sim_cad_flex.png")
        return
    print("J. 손끝 거리 (3 mm 띄움)")
    gaps = tip_gaps(m)
    print("J. 부딪힘 (가장 가까운 거리 mm, 음수 = 겹침, 10 이상은 10)")
    coll = sweep(m, mech_names)
    with open(RESULTS / "thumb_sim_cad.csv", "w", newline="", encoding="utf-8-sig") as fp:
        w = csv.writer(fp)
        w.writerow(["hinge_deg", "index_mm", "middle_mm", "ring_mm"]
                   + [f"{a}_{b}_mm" for a, b in PAIRS] + [f"{a}_{b}_parts" for a, b in PAIRS])
        for (a, g), (_, b) in zip(gaps, coll):
            w.writerow([a, f"{g['Index']:.1f}", f"{g['Middle']:.1f}", f"{g['Ring']:.1f}"]
                       + [f"{min(b[p][0], 10):.1f}" for p in PAIRS]
                       + [("" if b[p][1] is None else f"{b[p][1][0]} / {b[p][1][1]} (엄지 {b[p][1][2]:.0f}°/{b[p][1][3]:+.0f}°)")
                          for p in PAIRS])
    for _, b in coll:
        for p in PAIRS:
            b[p] = (min(b[p][0], 10.0), b[p][1])
    plot(gaps, coll, RESULTS / "thumb_sim_cad_gaps.png")
    print("저장: results/thumb_sim_cad.csv · thumb_sim_cad_gaps.png")


if __name__ == "__main__":
    main()
