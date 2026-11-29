"""엄지 받침 회전 구조 v2 — 여러 각도 그림 → results/thumb_final_views.png

  python sim/design/thumb_final_views.py

새 부품(색) + 엄지 덩어리(진회색 반투명) + 깎은 손목 받침·손바닥 판(연회색 반투명), 받침 0°
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cad_step                  # noqa: E402
import thumb_base_cad as tb      # noqa: E402
import thumb_final_view as fv    # noqa: E402
import thumb_interference as ti  # noqa: E402
import thumb_mech_v2 as mv       # noqa: E402

HERE = Path(__file__).resolve().parent
LIFT = 3.0
VIEWS = [   # (제목, elev, azim)
    ("손바닥 앞에서 (+x 쪽)", 5, 0),
    ("엄지 쪽 옆에서 (+y 쪽)", 5, 90),
    ("약지 쪽 옆에서 (-y 쪽)", 5, -90),
    ("손등 쪽에서 (-x 쪽)", 5, 180),
    ("위에서 (손가락 끝 쪽)", 85, -90),
    ("아래에서 (손목 쪽)", -85, -90),
    ("비스듬히 앞 위", 30, 35),
    ("비스듬히 앞 아래", -25, 35),
    ("비스듬히 뒤 위", 30, -145),
]


def main():
    import cadquery as cq
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    import thumb_rotate as tr
    tr.setup_font()

    parts = cad_step.read_parts()
    thumb = [cq.Shape.cast(s) for nm, s, b in parts if ti.is_thumb(nm, b)]
    cut = [max(cq.importers.importStep(str(HERE / "cad" / f"{n}_cut_v1.step")).val().Solids(), key=lambda s: s.Volume())
           for n in ("R-Hand_Plate", "R-Wrist_Interface")]
    moving = cq.importers.importStep(str(HERE / "cad" / "thumb_mech_v2_moving.step")).val().Solids()
    fixed = mv.build_fixed()
    lift = cq.Vector(0, 0, LIFT)

    # 한 번만 삼각형으로 바꿔 두고 시점만 바꿔 그림
    layers = [(fv.tris(s), "#d9d8d2", 0.12) for s in cut] + \
             [(fv.tris(s.translate(lift)), "#8a8984", 0.22) for s in thumb] + \
             [(fv.tris(s.translate(lift)), fv.COL["받침 v2 (판·허브·웜휠)"], 1.0) for s in moving]
    for nm, s in fixed.items():
        key = "부싱" if nm.startswith("부싱") else ("웜 구동 SCS0009" if nm == "웜 서보" else nm)
        layers.append((fv.tris(s), fv.COL[key], 1.0))

    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    lim = ((-30, 75), (-25, 55), (-5, 60))
    fig = plt.figure(figsize=(15, 14), dpi=120)
    for k, (title, elev, azim) in enumerate(VIEWS):
        ax = fig.add_subplot(3, 3, k + 1, projection="3d")
        for T, col, al in layers:
            if len(T):
                ax.add_collection3d(Poly3DCollection(T, facecolors=fv.shade(T, col), alpha=al, edgecolor="none"))
        p = np.array(tb.PIVOT) + [0, 0, LIFT]
        a = np.array(tb.AXIS)
        L = np.array([p - a * 40, p + a * 20])
        ax.plot(L[:, 0], L[:, 1], L[:, 2], color="#e34948", lw=1, ls="--")
        fv.setup(ax, lim, elev, azim, title)
    handles = [Patch(color=c, label=k) for k, c in fv.COL.items()] + \
              [Patch(color="#8a8984", label="엄지 덩어리 (3 mm 띄움)"), Patch(color="#d9d8d2", label="깎은 손바닥 판·손목 받침"),
               Patch(color="#e34948", label="회전축 (점선)")]
    fig.legend(handles=handles, loc="lower center", ncol=5, frameon=False, fontsize=10)
    fig.suptitle("엄지 받침 회전 구조 v2: 여러 각도 (받침 0°)", fontsize=14)
    fig.tight_layout(rect=(0, 0.05, 1, 0.97))
    out = HERE / "results" / "thumb_final_views.png"
    fig.savefig(out)
    print("저장:", out)


if __name__ == "__main__":
    main()
