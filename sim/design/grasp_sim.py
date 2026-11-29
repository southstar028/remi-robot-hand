"""노션 선택 과제: 시뮬 속 물체 잡기 — 컵 · 페트병 · 공 · 큐브를 받침 0° · −40° · −60° 에서 잡아 보고 비교

  python sim/design/grasp_sim.py --view 공 -40      한 경우만 돌리고 그림 (확인용)
  python sim/design/grasp_sim.py                    전부 (물체 4 × 받침 3 × 놓는 위치 여러 곳)

장면 = thumb_sim_cad 모델(받침 회전 관절 · CAD 받침 · 웜 기구, 엄지 3 mm 띄움) + 아래를 이 파일에서만 더함 (원본 mjcf 안 고침)
  - 충돌 모양: 손 부품 메시마다 같은 메시로 충돌용 geom 하나씩 (MuJoCo 는 메시를 볼록 껍질로 충돌). 손 ↔ 물체만 부딪힘
  - 손가락 모터 힘 한계: SCS0009 4.8 V 최대 토크 0.185 N·m (원본 모델엔 한계 없음)
  - 받침 모터: 웜기어 셀프 로킹이라 집는 동안 안 밀린다고 보고 힘 한계 크게 (10 N·m)
  - 물체 4개 (11/25 정식 기록 물체, 이서연 제공 치수·무게). 속이 빈 것도 겉모양 그대로, 무게만 실제 값. 컵 손잡이는 뺌
잡기 시험 (손은 고정, 처음엔 중력 0):
  1) 손 펴고(손가락 0°, 엄지 −30°) 받침 각도 맞춤 → 물체를 손 앞 정한 위치에 놓음 (손과 안 겹치는 곳만)
  2) 손가락 4개를 1 초 동안 90° 까지 접음 (모터 힘 한계에 걸리면 거기서 멈춤) → 0.5 초 더
  3) 중력(9.81 m/s²)을 6 방향(±x ±y ±z)으로 하나씩 1 초 걸어 봄 → 물체가 10 mm 넘게 움직이면 놓친 것
  결과 = 버틴 방향 수(0~6, 잡은 뒤 3 mm 넘게 파고들면 0) · 닿은 손가락. 놓는 위치 168 곳 중 6/6 버틴 곳 수 = 잡기 쉬운 정도
  접촉: 딱딱하게(solref 0.004) — 기본값은 물렁해서 5~10 mm 파고듦
마찰계수 0.8 (플라스틱끼리 가정, 확인 필요) · 손 관절 마찰 0.02 N·m (원본 0.1 이면 SCS0009 힘으로 손가락이 안 움직여서 낮춤)
"""
import csv
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import thumb_gap as tg           # noqa: E402
import thumb_model as tm         # noqa: E402
import thumb_sim_cad as tsc      # noqa: E402

HERE = Path(__file__).resolve().parent
RESULTS = HERE / "results"
SERVO_STALL = 0.185              # N·m, SCS0009 4.8 V (Feetech 사양서)
BASE_HOLD = 10.0                 # N·m, 받침(웜기어 셀프 로킹 가정)
FRICTION = 0.8
JOINT_FRICTION = 0.02            # N·m, 손 관절 마찰 (원본 0.1 → 낮춤, 아래 Grasp 참고)
ANGLES = (0, -40, -60)
HOLD_MM = 10.0
SOLREF, SOLIMP = "0.004 1", "0.95 0.99 0.001"   # 딱딱한 접촉 (기본값은 물렁해서 물체가 손끝에 5~10 mm 파고듦, 11/28 확인)
PEN_OK = 0.003                   # 잡은 뒤 물체가 손에 3 mm 넘게 파고들면 '잡힘'으로 안 셈
# 물체: (이름, 모양, 크기 m, 질량 kg) — 원기둥은 축을 y(검지 ↔ 약지 방향)로 눕힘 (손가락이 감싸는 방향)
OBJECTS = [
    ("컵", "cylinder", (0.0375, 0.0425), 0.046),      # 지름 7.5 cm · 높이 8.5 cm · 46 g
    ("페트병", "cylinder", (0.030, 0.100), 0.014),     # 지름 6 cm · 높이 20 cm · 14 g
    ("공", "sphere", (0.0375,), 0.017),                # 지름 7.5 cm · 17 g
    ("큐브", "box", (0.0275, 0.0275, 0.0275), 0.106),  # 한 변 5.5 cm · 106 g
]


def meshes():
    out = {"base": [], "mech": []}
    for k in out:
        for p in sorted(tsc.MESH_DIR.glob(f"{k}_*.stl")):
            out[k].append((p, 0))
    return out


def make_xml(obj):
    """obj = OBJECTS 중 하나 → 손 + 그 물체 하나"""
    nm, shape, size, mass = obj
    root = ET.fromstring(tsc.make_xml(meshes(), for_render=True))      # 그림용 조명·화면 크기 포함
    opt = root.find("option")
    if opt is None:
        opt = ET.Element("option")
        root.insert(1, opt)
    opt.set("timestep", "0.001")
    opt.set("gravity", "0 0 0")
    opt.set("cone", "elliptic")
    opt.set("impratio", "10")
    opt.set("jacobian", "dense")          # thumb_gap.Kin 이 dense 행렬을 씀 (몸체가 많으면 MuJoCo 가 sparse 로 바꿈)
    # 충돌용 메시 geom (손 ↔ 물체만: 손 contype 1 / conaffinity 2, 물체 contype 2 / conaffinity 1)
    for body in root.iter("body"):
        for g in list(body.findall("geom")):
            if g.get("type") == "mesh" and g.get("mesh"):
                c = ET.SubElement(body, "geom", {k: v for k, v in g.attrib.items() if k not in ("class", "name", "material")})
                c.set("contype", "1")
                c.set("conaffinity", "2")
                c.set("group", "3")
                c.set("friction", f"{FRICTION} 0.02 0.001")
                c.set("condim", "4")
                c.set("solref", SOLREF)
                c.set("solimp", SOLIMP)
                c.set("rgba", "0 0 0 0")
    # 모터 힘 한계
    for a in root.find("actuator"):
        a.set("forcelimited", "true")
        a.set("forcerange", f"-{BASE_HOLD} {BASE_HOLD}" if a.get("name") == "thumb_base" else f"-{SERVO_STALL} {SERVO_STALL}")
    # 물체
    world = root.find("worldbody")
    b = ET.SubElement(world, "body", name="object", pos="0.1 0 0.1")
    ET.SubElement(b, "freejoint", name="object")
    gsize = " ".join(f"{v:.5f}" for v in size)
    quat = "0.7071068 0.7071068 0 0" if shape == "cylinder" else "1 0 0 0"   # 원기둥 축 z → y
    ET.SubElement(b, "geom", {"name": "object", "type": shape, "size": gsize, "mass": f"{mass}", "quat": quat,
                              "contype": "2", "conaffinity": "1", "friction": f"{FRICTION} 0.02 0.001",
                              "condim": "4", "solref": SOLREF, "solimp": SOLIMP, "rgba": "0.3 0.6 0.95 0.9"})
    return ET.tostring(root, encoding="unicode")


def load(obj):
    return tg.load_model_from_string(make_xml(obj), tm.MJCF)


class Grasp:
    def __init__(self, m):
        import mujoco
        self.mj, self.m = mujoco, m
        self.d = mujoco.MjData(m)
        self.act = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i): i for i in range(m.nu)}
        self.obj_q = m.jnt_qposadr[m.joint("object").id]
        self.obj_v = m.jnt_dofadr[m.joint("object").id]
        self.obj_g = m.geom("object").id
        # 손가락 body → 손가락 번호 (finger1~4 관절이 있는 body 와 그 아래)
        self.finger_of = {}
        for f in range(1, 5):
            for k in (1, 2):
                jb = m.jnt_bodyid[m.joint(f"finger{f}_motor{k}").id]
                for b in range(m.nbody):
                    x = b
                    while x > 0:
                        if x == jb:
                            self.finger_of[b] = f
                            break
                        x = m.body_parentid[x]
        # 원본 모델 관절 마찰(frictionloss 0.1 N·m)은 모터 힘이 무한일 때 값이라, SCS0009 힘(0.185)으로는 손가락이 안 움직임
        # → 이 장면에서만 0.02 N·m 로 낮춤 (0.02 이하면 끝까지 접힘, 11/27 확인)
        m.dof_frictionloss[m.dof_frictionloss > JOINT_FRICTION] = JOINT_FRICTION
        self.palm = m.body("r_wrist_interface").id
        self.base = m.body("thumb_base").id

    def set_ctrl(self, flex, thumb_flex, base_deg):
        """손가락 1~3 굽힘 flex°, 엄지 thumb_flex°, 받침 base_deg° (벌림 0)"""
        c = self.d.ctrl
        for f in range(1, 5):
            fx = thumb_flex if f == 4 else flex
            c[self.act[f"finger{f}_motor1"]] = math.radians(fx)
            c[self.act[f"finger{f}_motor2"]] = math.radians(-fx)
        c[self.act["thumb_base"]] = math.radians(base_deg)

    def start(self, base_deg, pos, flex0=0.0, thumb0=-30.0):
        """손을 펴고 받침 각도 맞춘 자세(구속식 풀어서)에서 시작, 물체를 pos(m)에"""
        kin = tg.Kin(self.m, {"thumb_base": float(base_deg)})
        kin.set_each([(flex0, 0.0)] * 3 + [(thumb0, 0.0)])
        self.d.qpos[:] = kin.d.qpos
        self.d.qvel[:] = 0
        q = self.obj_q
        self.d.qpos[q:q + 3] = pos
        self.d.qpos[q + 3:q + 7] = (1, 0, 0, 0)
        self.set_ctrl(flex0, thumb0, base_deg)
        self.m.opt.gravity[:] = 0
        self.mj.mj_forward(self.m, self.d)

    def penetration(self):
        """지금 물체가 손과 겹친 최대 깊이 (m, 양수 = 겹침)"""
        worst = 0.0
        for i in range(self.d.ncon):
            con = self.d.contact[i]
            if self.obj_g in (con.geom1, con.geom2):
                worst = max(worst, -con.dist)
        return worst

    def touching(self):
        """물체에 닿은 손 부분: 손가락 번호(1 검지 2 중지 3 약지 4 엄지) · 'palm' · 'base'"""
        out = set()
        for i in range(self.d.ncon):
            con = self.d.contact[i]
            if self.obj_g not in (con.geom1, con.geom2):
                continue
            g = con.geom2 if con.geom1 == self.obj_g else con.geom1
            b = self.m.geom_bodyid[g]
            out.add(self.finger_of.get(b, "base" if b == self.base else "palm"))
        return out

    def step(self, sec):
        for _ in range(int(sec / self.m.opt.timestep)):
            self.mj.mj_step(self.m, self.d)

    def close(self, base_deg, flex1=90.0, thumb1=90.0, flex0=0.0, thumb0=-30.0, sec=1.0, settle=0.5):
        n = int(sec / self.m.opt.timestep)
        for i in range(n):
            t = (i + 1) / n
            self.set_ctrl(flex0 + t * (flex1 - flex0), thumb0 + t * (thumb1 - thumb0), base_deg)
            self.mj.mj_step(self.m, self.d)
        self.step(settle)

    def obj_pos(self):
        return self.d.qpos[self.obj_q:self.obj_q + 3].copy()

    def hold_test(self, sec=1.0):
        """중력 6 방향 하나씩 → 버틴 방향 목록 (움직임 mm)"""
        qpos, qvel, act, ctrl = self.d.qpos.copy(), self.d.qvel.copy(), self.d.act.copy(), self.d.ctrl.copy()
        res = {}
        for name, g in (("+x", (1, 0, 0)), ("-x", (-1, 0, 0)), ("+y", (0, 1, 0)), ("-y", (0, -1, 0)),
                        ("+z", (0, 0, 1)), ("-z", (0, 0, -1))):
            self.d.qpos[:], self.d.qvel[:], self.d.act[:], self.d.ctrl[:] = qpos, qvel, act, ctrl
            self.mj.mj_forward(self.m, self.d)
            p0 = self.obj_pos()
            self.m.opt.gravity[:] = np.array(g) * 9.81
            self.step(sec)
            res[name] = float(np.linalg.norm(self.obj_pos() - p0) * 1000)
        self.m.opt.gravity[:] = 0
        self.d.qpos[:], self.d.qvel[:], self.d.act[:], self.d.ctrl[:] = qpos, qvel, act, ctrl
        self.mj.mj_forward(self.m, self.d)
        return res


def render(m, d, path, title=""):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import mujoco
    import thumb_rotate as tr
    tr.setup_font()
    fig, axes = plt.subplots(1, 2, figsize=(12, 6), dpi=110)
    r = mujoco.Renderer(m, 640, 640)
    for ax, (az, el) in zip(axes, ((150, -20), (60, -15))):
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [0.05, 0.0, 0.1]
        cam.distance, cam.azimuth, cam.elevation = 0.32, az, el
        r.update_scene(d, cam)
        ax.imshow(r.render())
        ax.axis("off")
    r.close()
    fig.suptitle(title, fontsize=11)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


# ---------------------------------------------------------------- 전체 비교
GRID_X = np.arange(0.040, 0.131, 0.015)      # 손 앞 (m)
GRID_Y = (-0.030, -0.010, 0.010)             # 검지(+) ↔ 약지(−)
GRID_Z = np.arange(0.060, 0.166, 0.015)      # 손가락 끝 쪽
MAX_PEN = 0.001                              # 처음 놓을 때 손과 1 mm 넘게 겹치면 그 위치는 뺌


def try_one(G, a, pos):
    G.start(a, pos)
    if G.penetration() > MAX_PEN:
        return None
    G.close(a)
    tch = G.touching()
    pen = G.penetration()
    held = G.hold_test()
    n = sum(v < HOLD_MM for v in held.values()) if pen <= PEN_OK else 0      # 많이 파고든 건 잡힘으로 안 셈
    return dict(angle=a, pos=pos, held=n, moves=held, touch=tch, pen=pen,
                thumb=4 in tch, fingers=len([t for t in tch if isinstance(t, int)]))


def score(r):
    return (r["held"], r["fingers"], r["thumb"])


TMP = RESULTS / "_grasp_tmp"                 # 경우마다 바로 저장 → 중간에 멈춰도 이어서 (끝나면 지움)


def _dump(rows, path):
    import json
    path.write_text(json.dumps([{**r, "touch": [str(t) for t in r["touch"]], "pos": list(r["pos"])} for r in rows],
                               ensure_ascii=False), encoding="utf-8")


def _load(path):
    import json
    out = []
    for r in json.loads(path.read_text(encoding="utf-8")):
        r["touch"] = {int(t) if t.isdigit() else t for t in r["touch"]}
        r["pos"] = tuple(r["pos"])
        out.append(r)
    return out


def run_all():
    rows, best = [], {}
    TMP.mkdir(parents=True, exist_ok=True)
    for obj in OBJECTS:
        m = G = None
        for a in ANGLES:
            f = TMP / f"{OBJECTS.index(obj)}_{a}.json"
            if f.exists():                               # 이미 한 경우
                done = _load(f)
                rows += done
                for r in done:
                    if (obj[0], a) not in best or score(r) > score(best[(obj[0], a)]):
                        best[(obj[0], a)] = r
                print(f"  {obj[0]} · 받침 {a:4d}° | 저장된 결과 사용 ({len(done)} 곳)", flush=True)
                continue
            if G is None:
                m = load(obj)
                G = Grasp(m)
            start = len(rows)
            tried = 0
            for x in GRID_X:
                for y in GRID_Y:
                    for z in GRID_Z:
                        r = try_one(G, a, (float(x), float(y), float(z)))
                        if r is None:
                            continue
                        tried += 1
                        r["object"] = obj[0]
                        rows.append(r)
                        if (obj[0], a) not in best or score(r) > score(best[(obj[0], a)]):
                            best[(obj[0], a)] = r
            _dump(rows[start:], f)
            b = best.get((obj[0], a))
            print(f"  {obj[0]} · 받침 {a:4d}° | 시도 {tried} 곳 | 가장 잘 잡힘: 버틴 방향 {b['held']}/6 · 닿은 손가락 "
                  f"{sorted(str(t) for t in b['touch'])} · 위치 {np.round(np.array(b['pos']) * 1000).tolist()} mm", flush=True)
    return rows, best


KOR_PART = {1: "검지", 2: "중지", 3: "약지", 4: "엄지", "palm": "손바닥", "base": "받침"}


def save(rows, best):
    RESULTS.mkdir(parents=True, exist_ok=True)
    with open(RESULTS / "grasp_sim_all.csv", "w", newline="", encoding="utf-8-sig") as fp:
        w = csv.writer(fp)
        w.writerow(["object", "base_deg", "x_mm", "y_mm", "z_mm", "held_dirs", "fingers_touching", "thumb_touching",
                    "touching", "penetration_mm", "move_+x", "move_-x", "move_+y", "move_-y", "move_+z", "move_-z"])
        for r in rows:
            w.writerow([r["object"], r["angle"], *[round(v * 1000) for v in r["pos"]], r["held"], r["fingers"],
                        int(r["thumb"]), " ".join(KOR_PART[t] for t in sorted(r["touch"], key=str)), f"{r['pen'] * 1000:.1f}",
                        *[f"{r['moves'][k]:.0f}" for k in ("+x", "-x", "+y", "-y", "+z", "-z")]])
    with open(RESULTS / "grasp_sim_best.csv", "w", newline="", encoding="utf-8-sig") as fp:
        w = csv.writer(fp)
        w.writerow(["object", "base_deg", "held_dirs", "fingers_touching", "thumb_touching", "touching",
                    "x_mm", "y_mm", "z_mm", "n_good_positions"])
        for (o, a), r in best.items():
            good = sum(1 for q in rows if q["object"] == o and q["angle"] == a and q["held"] >= r["held"] and q["held"] > 0)
            w.writerow([o, a, r["held"], r["fingers"], int(r["thumb"]),
                        " ".join(KOR_PART[t] for t in sorted(r["touch"], key=str)),
                        *[round(v * 1000) for v in r["pos"]], good])


def render_best(best, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import mujoco
    import thumb_rotate as tr
    tr.setup_font()
    fig, axes = plt.subplots(len(OBJECTS), len(ANGLES), figsize=(4.2 * len(ANGLES), 4.2 * len(OBJECTS)), dpi=100)
    for i, obj in enumerate(OBJECTS):
        m = load(obj)
        G = Grasp(m)
        r = mujoco.Renderer(m, 480, 480)
        for j, a in enumerate(ANGLES):
            b = best[(obj[0], a)]
            G.start(a, b["pos"])
            G.close(a)
            cam = mujoco.MjvCamera()
            cam.lookat[:] = [0.06, -0.005, 0.1]
            cam.distance, cam.azimuth, cam.elevation = 0.33, 145, -20
            r.update_scene(G.d, cam)
            ax = axes[i, j]
            ax.imshow(r.render())
            ax.axis("off")
            parts = "·".join(KOR_PART[t] for t in sorted(b["touch"], key=str)) or "없음"
            ax.set_title(f"{obj[0]} · 받침 {a}°: 버팀 {b['held']}/6\n닿음: {parts}", fontsize=10)
        r.close()
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def main():
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    if "--view" in sys.argv:
        i = sys.argv.index("--view")
        name, a = sys.argv[i + 1], int(sys.argv[i + 2])
        obj = [o for o in OBJECTS if o[0] == name][0]
        G = Grasp(load(obj))
        rs = [r for r in (try_one(G, a, (float(x), float(y), float(z))) for x in GRID_X for y in GRID_Y for z in GRID_Z) if r]
        b = max(rs, key=score)
        print(b)
        G.start(a, b["pos"])
        G.close(a)
        render(G.m, G.d, RESULTS / f"grasp_view_{a}.png", f"{name} 받침 {a}°")
        return
    print(f"물체 잡기: 물체 {len(OBJECTS)} × 받침 {ANGLES} × 놓는 위치 {len(GRID_X) * len(GRID_Y) * len(GRID_Z)} 곳")
    rows, best = run_all()
    save(rows, best)
    render_best(best, RESULTS / "grasp_sim_best.png")
    import shutil
    shutil.rmtree(TMP, ignore_errors=True)
    print("저장: results/grasp_sim_all.csv · grasp_sim_best.csv · grasp_sim_best.png")


if __name__ == "__main__":
    main()


def summary(path_csv=RESULTS / "grasp_sim_all.csv"):
    """받침 각도별: 6/6 버틴 위치 수 · 그중 엄지가 닿은 수 → grasp_sim_summary.csv · .png"""
    import collections
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import thumb_rotate as tr
    rows = list(csv.DictReader(open(path_csv, encoding="utf-8-sig")))
    g = collections.defaultdict(list)
    for r in rows:
        g[(r["object"], int(r["base_deg"]))].append(r)
    out = []
    for obj in OBJECTS:
        for a in ANGLES:
            rs = g[(obj[0], a)]
            six = [r for r in rs if int(r["held_dirs"]) == 6]
            th = sum(r["thumb_touching"] == "1" for r in six)
            out.append((obj[0], a, len(rs), len(six), th))
    with open(RESULTS / "grasp_sim_summary.csv", "w", newline="", encoding="utf-8-sig") as fp:
        w = csv.writer(fp)
        w.writerow(["object", "base_deg", "positions_tried", "held_6of6", "held_6of6_with_thumb", "thumb_share_pct"])
        for o, a, n, s6, th in out:
            w.writerow([o, a, n, s6, th, f"{100 * th / s6:.0f}" if s6 else ""])
    tr.setup_font()
    fig, ax = plt.subplots(figsize=(9, 4.8), dpi=150)
    cols = {0: "#a3a29b", -40: "#eb6834", -60: "#2a78d6"}
    wbar = 0.26
    for k, a in enumerate(ANGLES):
        xs = np.arange(len(OBJECTS)) + (k - 1) * wbar
        s6 = [s for o, aa, n, s, th in out if aa == a]
        th = [t for o, aa, n, s, t in out if aa == a]
        ax.bar(xs, s6, wbar * 0.95, color=cols[a], alpha=0.35, label=f"받침 {a}°: 6방향 버틴 위치")
        ax.bar(xs, th, wbar * 0.95, color=cols[a], label=f"받침 {a}°: 그중 엄지가 닿은 위치")
    ax.set_xticks(np.arange(len(OBJECTS)))
    ax.set_xticklabels([o[0] for o in OBJECTS])
    ax.set_ylabel("놓는 위치 수 (168곳 중)")
    ax.set_title("물체 잡기: 잡힌 위치 수와 엄지가 같이 잡은 위치 수", fontsize=11, loc="left")
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.grid(axis="y", color="#e5e4df", lw=0.8)
    ax.legend(frameon=False, fontsize=7.5, ncol=3, loc="upper center", bbox_to_anchor=(0.5, -0.1))
    fig.tight_layout()
    fig.savefig(RESULTS / "grasp_sim_summary.png")
    plt.close(fig)
    return out
