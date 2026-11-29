"""엄지 받침 회전 구조 v2 그림 → results/thumb_mech_v2_view.png

  파랑 = 돌아가는 새 부품(받침 v2: 판 + 허브 + 웜휠)   주황 = 고정 새 부품(브래킷·축 핀·부싱·멈춤 핀·웜)
  초록 = 웜을 돌리는 SCS0009      연회색 = 깎은 손바닥 판·손목 받침      진회색 = 엄지 덩어리 (3 mm 띄움)
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cad_step                  # noqa: E402
import thumb_base_cad as tb      # noqa: E402
import thumb_design_view as dv   # noqa: E402
import thumb_interference as ti  # noqa: E402

HERE = Path(__file__).resolve().parent
LIFT = 3.0


def main():
    import cadquery as cq
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    import thumb_rotate as tr
    tr.setup_font()

    parts = cad_step.read_parts()
    thumb = [cq.Shape.cast(s) for nm, s, b in parts if ti.is_thumb(nm, b)]
    cut = [max(cq.importers.importStep(str(HERE / "cad" / f"{n}_cut_v1.step")).val().Solids(), key=lambda s: s.Volume())
           for n in ("R-Hand_Plate", "R-Wrist_Interface")]
    moving = cq.importers.importStep(str(HERE / "cad" / "thumb_mech_v2_moving.step")).val().Solids()
    fixed = cq.importers.importStep(str(HERE / "cad" / "thumb_mech_v2_fixed.step")).val().Solids()
    servo = max(fixed, key=lambda s: abs(s.BoundingBox().ylen * s.BoundingBox().zlen) if s.BoundingBox().xlen < 13 else 0)
    lift = cq.Vector(0, 0, LIFT)
    pivot = cq.Vector(*tb.PIVOT) + lift
    end = pivot + cq.Vector(*tb.AXIS)

    fig = plt.figure(figsize=(13, 6.2), dpi=130)
    for k, ang in enumerate((0, -60)):
        ax = fig.add_subplot(1, 2, k + 1, projection="3d")
        rot = (lambda s: s.translate(lift).rotate(pivot, end, ang)) if ang else (lambda s: s.translate(lift))
        layers = [(s, "#d9d8d2", 0.25) for s in cut] + [(rot(s), "#6d6c66", 0.45) for s in thumb] + \
                 [(rot(s), "#2a78d6", 0.95) for s in moving] + \
                 [(s, "#1baf7a" if s is servo else "#eb6834", 0.95) for s in fixed]
        for shp, col, al in layers:
            T = dv.tris(shp)
            if len(T):
                ax.add_collection3d(Poly3DCollection(T, facecolor=col, alpha=al, edgecolor="none"))
        p = np.array(tb.PIVOT) + [0, 0, LIFT]
        a = np.array(tb.AXIS)
        L = np.array([p - a * 40, p + a * 25])
        ax.plot(L[:, 0], L[:, 1], L[:, 2], color="#e34948", lw=1.5)
        ax.set_xlim(-10, 70); ax.set_ylim(-20, 60); ax.set_zlim(-5, 60)
        ax.set_box_aspect((80, 80, 65))
        ax.view_init(elev=15, azim=-35)
        ax.set_axis_off()
        ax.set_title(f"받침 {ang}°", fontsize=11)
    fig.legend(handles=[Patch(color="#2a78d6", label="돌아가는 새 부품 (받침 v2 · 허브 · 웜휠)"),
                        Patch(color="#eb6834", label="고정 새 부품 (브래킷 · 축 핀 · 부싱 · 멈춤 핀 · 웜)"),
                        Patch(color="#1baf7a", label="웜 구동 SCS0009"),
                        Patch(color="#6d6c66", label="엄지 덩어리 (3 mm 띄움)"),
                        Patch(color="#d9d8d2", label="깎은 손바닥 판·손목 받침")],
               loc="lower center", ncol=3, frameon=False, fontsize=9.5)
    fig.suptitle("엄지 받침 회전 구조 v2 (웜기어 1:40)", fontsize=13)
    fig.tight_layout(rect=(0, 0.09, 1, 0.95))
    out = HERE / "results" / "thumb_mech_v2_view.png"
    fig.savefig(out)
    print("저장:", out)


if __name__ == "__main__":
    main()
