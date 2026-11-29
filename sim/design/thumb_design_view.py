"""방식 A · 3 mm 띄움 설계가 무엇을 바꿨는지 한 장으로 — 결과 그림 results/thumb_design_v1_changes.png

  파랑 = 새로 만든 받침 v1 (판 + 축 귀)      빨강 = 손바닥 판·손목 받침에서 깎아 낸 부분
  연회색 = 깎은 뒤 손바닥 판·손목 받침        진회색 = 엄지 덩어리(3 mm 띄움)        빨간 선 = 회전축
  왼쪽: 받침 0° (지금 자세) · 오른쪽: 받침 −40° (엄지가 중지 쪽으로 돈 자세)
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cad_step                 # noqa: E402
import thumb_base_cad as tb     # noqa: E402
import thumb_interference as ti  # noqa: E402

HERE = Path(__file__).resolve().parent
LIFT = 3.0


def tris(shape, tol=0.4):
    v, t = shape.tessellate(tol, 0.6)
    if not t:
        return np.zeros((0, 3, 3))
    v = np.array([(p.x, p.y, p.z) for p in v])
    return v[np.array(t)]


def main():
    import cadquery as cq
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    import thumb_rotate as tr
    tr.setup_font()

    parts = cad_step.read_parts()
    orig = {nm: cq.Shape.cast(s) for nm, s, b in parts if nm in ("R-Hand_Plate", "R-Wrist_Interface")}
    cut = {nm: max(cq.importers.importStep(str(HERE / "cad" / f"{nm}_cut_v1.step")).val().Solids(),
                   key=lambda s: s.Volume()) for nm in orig}
    removed = {nm: orig[nm].cut(cut[nm]) for nm in orig}
    thumb = [cq.Shape.cast(s) for nm, s, b in parts if ti.is_thumb(nm, b)]
    base = [s for _, s in ti.base_pieces()]
    lift = cq.Vector(0, 0, LIFT)
    pivot = cq.Vector(*tb.PIVOT) + lift
    end = pivot + cq.Vector(*tb.AXIS)

    fig = plt.figure(figsize=(13, 6.2), dpi=130)
    for k, ang in enumerate((0, -40)):
        ax = fig.add_subplot(1, 2, k + 1, projection="3d")
        rot = (lambda s: s.translate(lift).rotate(pivot, end, ang)) if ang else (lambda s: s.translate(lift))
        layers = [(cut[n], "#d9d8d2", 0.35) for n in cut] + \
                 [(removed[n], "#e34948", 0.95) for n in removed] + \
                 [(rot(s), "#6d6c66", 0.55) for s in thumb] + \
                 [(rot(s), "#2a78d6", 0.95) for s in base]
        for shp, col, al in layers:
            T = tris(shp)
            if len(T):
                ax.add_collection3d(Poly3DCollection(T, facecolor=col, alpha=al, edgecolor="none"))
        p = np.array(tb.PIVOT) + [0, 0, LIFT]
        a = np.array(tb.AXIS)
        L = np.array([p - a * 35, p + a * 30])
        ax.plot(L[:, 0], L[:, 1], L[:, 2], color="#e34948", lw=1.5)
        ax.set_xlim(-30, 50); ax.set_ylim(-20, 60); ax.set_zlim(-5, 60)
        ax.set_box_aspect((80, 80, 65))
        ax.view_init(elev=25, azim=-130)
        ax.set_axis_off()
        ax.set_title(f"받침 {ang}°" + (" (지금 자세)" if ang == 0 else " (엄지가 중지 쪽으로 돎)"), fontsize=11)
    from matplotlib.patches import Patch
    fig.legend(handles=[Patch(color="#2a78d6", label="새 부품: 받침 v1 (판 + 축 귀)"),
                        Patch(color="#e34948", label="깎아 낸 부분 (손바닥 판·손목 받침)"),
                        Patch(color="#d9d8d2", label="깎은 뒤 손바닥 판·손목 받침"),
                        Patch(color="#6d6c66", label="엄지 덩어리 (3 mm 띄움)")],
               loc="lower center", ncol=4, frameon=False, fontsize=10)
    fig.suptitle("방식 A · 3 mm 띄움: 바뀐 것", fontsize=13)
    fig.tight_layout(rect=(0, 0.06, 1, 0.95))
    out = HERE / "results" / "thumb_design_v1_changes.png"
    fig.savefig(out)
    print("저장:", out, "· 깎아 낸 부피(mm³):", {n: round(removed[n].Volume()) for n in removed})


if __name__ == "__main__":
    main()
