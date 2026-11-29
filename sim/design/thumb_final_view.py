"""엄지 받침 회전 구조 — 목표 형상 한 장 (음영 · 이름표 · 분해도) → results/thumb_final_concept.png

  python sim/design/thumb_final_view.py

(a) 손 전체에서 위치  (b) 확대 + 부품 이름  (c) 분해도  (d) 받침 −40° (엄지가 중지 쪽으로 돎)
부품은 thumb_mech_v2.py 의 v2 그대로 (톱니·나사 구멍 없음, 깎은 면은 다듬기 전)
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cad_step                  # noqa: E402
import thumb_base_cad as tb      # noqa: E402
import thumb_interference as ti  # noqa: E402
import thumb_mech_v2 as mv       # noqa: E402

HERE = Path(__file__).resolve().parent
LIFT = 3.0
LIGHT = np.array([0.4, -0.6, 0.7])
LIGHT = LIGHT / np.linalg.norm(LIGHT)

COL = {"받침 v2 (판·허브·웜휠)": "#2a78d6", "고정 브래킷": "#eb6834", "웜": "#eda100", "웜 구동 SCS0009": "#1baf7a",
       "축 핀": "#52514e", "부싱": "#6250d6", "멈춤 핀": "#e34948"}


def tris(shape, tol=0.35):
    v, t = shape.tessellate(tol, 0.5)
    if not t:
        return np.zeros((0, 3, 3))
    v = np.array([(p.x, p.y, p.z) for p in v])
    return v[np.array(t)]


def shade(T, hexcol, amb=0.45):
    import matplotlib.colors as mc
    base = np.array(mc.to_rgb(hexcol))
    n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    n = n / (np.linalg.norm(n, axis=1, keepdims=True) + 1e-12)
    k = amb + (1 - amb) * np.abs(n @ LIGHT)
    return np.clip(base[None, :] * k[:, None], 0, 1)


def draw(ax, layers):
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    for shp, col, al in layers:
        T = tris(shp)
        if len(T):
            ax.add_collection3d(Poly3DCollection(T, facecolors=shade(T, col), alpha=al, edgecolor="none"))


def label(ax, p, text, dx=0, dy=0):
    from mpl_toolkits.mplot3d import proj3d
    x, y, _ = proj3d.proj_transform(p[0], p[1], p[2], ax.get_proj())
    ax.annotate(text, xy=(x, y), xytext=(x + dx, y + dy), textcoords="data", fontsize=8.5,
                arrowprops=dict(arrowstyle="-", color="#52514e", lw=0.7),
                bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#c3c2b7", lw=0.6))


def setup(ax, lim, elev, azim, title):
    ax.set_xlim(*lim[0]); ax.set_ylim(*lim[1]); ax.set_zlim(*lim[2])
    ax.set_box_aspect([l[1] - l[0] for l in lim])
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()
    ax.set_title(title, fontsize=11)


def main():
    import cadquery as cq
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    import thumb_rotate as tr
    tr.setup_font()
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass

    parts = cad_step.read_parts()
    thumb = [cq.Shape.cast(s) for nm, s, b in parts if ti.is_thumb(nm, b)]
    others = [cq.Shape.cast(s) for nm, s, b in parts if not ti.is_thumb(nm, b)
              and "Wrist_Interface" not in nm and "Hand_Plate" not in nm]
    cut = [max(cq.importers.importStep(str(HERE / "cad" / f"{n}_cut_v1.step")).val().Solids(), key=lambda s: s.Volume())
           for n in ("R-Hand_Plate", "R-Wrist_Interface")]
    orig = {nm: cq.Shape.cast(s) for nm, s, b in parts if nm in ("R-Hand_Plate", "R-Wrist_Interface")}
    removed = [orig[n].cut(c) for n, c in zip(("R-Hand_Plate", "R-Wrist_Interface"), cut)]
    moving = cq.importers.importStep(str(HERE / "cad" / "thumb_mech_v2_moving.step")).val().Solids()
    fixed = mv.build_fixed()                                   # 이름 붙은 고정 부품
    lift = cq.Vector(0, 0, LIFT)
    pivot = cq.Vector(*tb.PIVOT) + lift
    end = pivot + cq.Vector(*tb.AXIS)

    def fixed_layers(offset=cq.Vector(0, 0, 0), keyoff=None):
        out = []
        for nm, s in fixed.items():
            key = "부싱" if nm.startswith("부싱") else ("웜 구동 SCS0009" if nm == "웜 서보" else nm)
            o = keyoff.get(key, offset) if keyoff else offset
            out.append((s.translate(o), COL[key], 1.0))
        return out

    def moving_layers(ang=0, offset=cq.Vector(0, 0, 0)):
        f = (lambda s: s.translate(lift).rotate(pivot, end, ang)) if ang else (lambda s: s.translate(lift))
        return [(f(s).translate(offset), COL["받침 v2 (판·허브·웜휠)"], 1.0) for s in moving]

    def thumb_layers(ang=0, alpha=0.35):
        f = (lambda s: s.translate(lift).rotate(pivot, end, ang)) if ang else (lambda s: s.translate(lift))
        return [(f(s), "#8a8984", alpha) for s in thumb]

    ctx = [(s, "#d9d8d2", 0.18) for s in cut] + [(s, "#d9d8d2", 0.12) for s in others]
    fig = plt.figure(figsize=(15, 12), dpi=130)

    # (a) 전체
    ax = fig.add_subplot(2, 2, 1, projection="3d")
    draw(ax, ctx + thumb_layers() + moving_layers() + fixed_layers() + [(s, "#e34948", 0.9) for s in removed])
    setup(ax, ((-40, 90), (-60, 70), (-5, 175)), 12, -40, "(a) 손 전체에서 위치: 엄지 아래, 손목 받침 바깥쪽")

    # (b) 확대 + 이름표 — 새 부품만 (서보·브래킷은 반투명해서 뒤의 웜휠이 보이게)
    ax = fig.add_subplot(2, 2, 2, projection="3d")
    ax.computed_zorder = False
    see = {"웜 구동 SCS0009": 0.35, "고정 브래킷": 0.55}
    lay = moving_layers()
    for nm, s in fixed.items():
        key = "부싱" if nm.startswith("부싱") else ("웜 구동 SCS0009" if nm == "웜 서보" else nm)
        lay.append((s, COL[key], see.get(key, 1.0)))
    draw(ax, [(s, "#d9d8d2", 0.15) for s in cut[1:]] + lay)
    lim = ((-25, 65), (-15, 45), (-5, 30))
    setup(ax, lim, 22, 50, "(b) 확대: 새 부품만 (손바닥 앞쪽에서 본 모습)")
    fig.canvas.draw()
    from mpl_toolkits.mplot3d import proj3d
    s_end = mv.S_PLATE + mv.HUB_L
    pts = [
        ("받침 판: 엄지 프레임 2장이 나사로 붙음", np.array([-12.0, 10.0, 18.7]), (0.02, 0.93)),
        ("받침 판 (오른쪽 조각)", np.array([22.0, 24.0, 18.7]), (0.40, 0.95)),
        ("허브: 안에 부싱 2개", mv.on_axis(mv.S_PLATE + 4, True) + 6 * mv.radial(-90), (0.70, 0.92)),
        ("웜휠 1:40: 받침과 같이 돎", mv.on_axis(s_end - 2, True) + 10 * mv.radial(120), (0.80, 0.78)),
        ("웜", np.array(fixed["웜"].Center().toTuple()), (0.86, 0.55)),
        ("웜 구동 SCS0009 (반투명)", np.array(fixed["웜 서보"].Center().toTuple()), (0.02, 0.30)),
        ("고정 브래킷: 손목 받침 옆에 붙음 (반투명)", np.array(fixed["고정 브래킷"].Center().toTuple()), (0.55, 0.12)),
        ("축 핀 Ø6", mv.on_axis(s_end + 4, True), (0.80, 0.30)),
        ("멈춤 핀: +1° / -91°에서 멈춤", np.array(fixed["멈춤 핀"].Center().toTuple()), (0.20, 0.08)),
    ]
    for text, p, (tx, ty) in pts:
        x, y, _ = proj3d.proj_transform(p[0], p[1], p[2], ax.get_proj())
        ax.annotate(text, xy=(x, y), xycoords="data", xytext=(tx, ty), textcoords="axes fraction", fontsize=8.5,
                    zorder=1000, arrowprops=dict(arrowstyle="-", color="#52514e", lw=0.7),
                    bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#c3c2b7", lw=0.6))

    # (c) 분해도 — 축을 따라 벌림
    ax = fig.add_subplot(2, 2, 3, projection="3d")
    D = cq.Vector(*mv.D)
    E1 = cq.Vector(*mv.E1)
    keyoff = {"축 핀": D * 28, "부싱": D * 0, "멈춤 핀": D * 22, "고정 브래킷": D * 16,
              "웜": D * 16 + E1 * 14, "웜 구동 SCS0009": D * 16 + E1 * 14 - cq.Vector(0, 1, 0) * 22}
    draw(ax, thumb_layers(alpha=0.25) + moving_layers() + fixed_layers(keyoff=keyoff))
    p = np.array(tb.PIVOT) + [0, 0, LIFT]
    a = np.array(tb.AXIS)
    L = np.array([p - a * 70, p + a * 15])
    ax.plot(L[:, 0], L[:, 1], L[:, 2], color="#e34948", lw=1, ls="--")
    setup(ax, ((0, 110), (-25, 65), (-45, 45)), 10, -60, "(c) 분해도: 빨간 점선 = 회전축")

    # (d) −40°
    ax = fig.add_subplot(2, 2, 4, projection="3d")
    draw(ax, ctx + thumb_layers(-40, 0.45) + moving_layers(-40) + fixed_layers())
    setup(ax, ((-40, 90), (-60, 70), (-5, 175)), 12, -40, "(d) 받침 -40°: 엄지가 중지 쪽으로 돎")

    handles = [Patch(color=c, label=k) for k, c in COL.items()] + \
              [Patch(color="#e34948", alpha=0.6, label="깎아 낸 부분"), Patch(color="#8a8984", label="엄지 덩어리 (3 mm 띄움)")]
    fig.legend(handles=handles, loc="lower center", ncol=5, frameon=False, fontsize=10)
    fig.suptitle("엄지 받침 회전 구조: 목표 형상 (개념 설계 v2, 톱니·나사 구멍 없음)", fontsize=14)
    fig.tight_layout(rect=(0, 0.05, 1, 0.96))
    out = HERE / "results" / "thumb_final_concept.png"
    fig.savefig(out)
    print("저장:", out)


if __name__ == "__main__":
    main()


