"""엄지 덩어리가 0 ~ −75° 돌 때 손바닥 판(R-Hand_Plate)·손목 받침(R-Wrist_Interface)을 휩쓰는 부분 = 깎아야 할 모양

  python sim/design/thumb_clearance_cut.py              (기본: 띄움 3, 10 mm)
  python sim/design/thumb_clearance_cut.py --lifts 10 --step 2.5

- 각도마다 엄지 덩어리(받침 제외)를 돌려 고정 부품과 겹치는 부분을 구하고, 모든 각도를 합침
- 결과: sim/design/cad/cut_<부품>_lift<L>.step (SolidWorks에서 이 모양으로 "잘라내기" 하면 됨)
        results/thumb_clearance_cut.csv (부품 · 띄움 · 깎을 부피 · 부품 부피 대비 % · 깎는 범위)
- 틈 없이 딱 맞는 모양 → 실제로 깎을 땐 0.5 mm 정도 더 크게
- 깎는 자리 바로 위에 있는 다른 손가락 프레임·서보까지 몇 mm 남는지도 출력
"""
import argparse
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import thumb_base_cad as tb          # noqa: E402
import thumb_interference as ti      # noqa: E402

HERE = Path(__file__).resolve().parent
TARGETS = ("R-Hand_Plate", "R-Wrist_Interface")


def cut_shapes(thumb, static_bb, lift_mm, angles):
    import cadquery as cq
    lift = cq.Vector(0, 0, lift_mm)
    moving = [s.translate(lift) for _, s in thumb]
    pivot = cq.Vector(*tb.PIVOT) + lift
    end = pivot + cq.Vector(*tb.AXIS)
    targets = {nm: ss for nm, ss, _ in static_bb if any(t in nm for t in TARGETS)}
    pieces = {nm: [] for nm in targets}
    for ang in angles:
        for ms in moving:
            r = ms.rotate(pivot, end, ang) if ang else ms
            rb = r.BoundingBox()
            for nm, ss in targets.items():
                sb = ss.BoundingBox()
                if not ti.bbox_overlap((rb.xmin, rb.ymin, rb.zmin, rb.xmax, rb.ymax, rb.zmax),
                                       (sb.xmin, sb.ymin, sb.zmin, sb.xmax, sb.ymax, sb.zmax)):
                    continue
                try:
                    c = r.intersect(ss)
                except Exception:
                    continue
                if c.Volume() >= 0.05:
                    pieces[nm].append(c)
    out = {}
    for nm, ps in pieces.items():
        if not ps:
            continue
        # 조각을 합치지(fuse) 않고 묶음(compound)으로 — 합치기는 느리고 자주 실패함
        comp = cq.Compound.makeCompound(ps)
        part = targets[nm]
        try:
            left = part.cut(*ps).Volume()          # 부품에서 조각들을 한 번에 잘라 낸 뒤 남은 부피
        except Exception:
            left = part.Volume() - sum(p.Volume() for p in ps)   # 실패하면 겹침을 무시한 근사 (크게 나옴)
        out[nm] = (comp, part, part.Volume() - left)
    return out


def main():
    import cadquery as cq
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    ap = argparse.ArgumentParser()
    ap.add_argument("--lifts", default="3,10")
    ap.add_argument("--step", type=float, default=2.5)
    ap.add_argument("--max", type=float, default=75.0, help="돌리는 끝 각도 (°, 양수로)")
    args = ap.parse_args()
    angles = list(np.arange(0, -args.max - 1e-9, -args.step))
    thumb, static_bb = ti.split_parts()
    (HERE / "cad").mkdir(exist_ok=True)
    rows = []
    for L in [float(x) for x in args.lifts.split(",")]:
        res = cut_shapes(thumb, static_bb, L, angles)
        for nm, (u, part, v) in res.items():
            bb = u.BoundingBox()
            pv = part.Volume()
            short = nm.replace("R-", "").replace("_", "")
            path = HERE / "cad" / f"cut_{short}_lift{L:g}.step"
            cq.exporters.export(cq.Workplane().add(u), str(path))
            # 깎는 자리 바로 위(x·y가 겹치는) 다른 손가락 프레임·서보까지 남는 높이
            gaps = [sb.zmin - bb.zmax for sn, _, sb in static_bb
                    if ("Finger_Frame" in sn or "SCS0009" in sn)
                    and sb.xmin <= bb.xmax and bb.xmin <= sb.xmax and sb.ymin <= bb.ymax and bb.ymin <= sb.ymax]
            warn = f"· 위쪽 다른 손가락 고정부까지 {min(gaps):.1f} mm" if gaps else ""
            print(f"띄움 {L:g} mm · {nm}: 깎을 부피 {v:.0f} mm³ (부품의 {100 * v / pv:.1f}%) · "
                  f"x {bb.xmin:.1f}~{bb.xmax:.1f} · y {bb.ymin:.1f}~{bb.ymax:.1f} · z {bb.zmin:.1f}~{bb.zmax:.1f} mm {warn}")
            rows.append([L, nm, f"{v:.0f}", f"{100 * v / pv:.1f}", f"{bb.xmin:.1f}", f"{bb.xmax:.1f}",
                         f"{bb.ymin:.1f}", f"{bb.ymax:.1f}", f"{bb.zmin:.1f}", f"{bb.zmax:.1f}", path.name])
    with open(HERE / "results" / "thumb_clearance_cut.csv", "w", newline="", encoding="utf-8-sig") as fp:
        w = csv.writer(fp)
        w.writerow(["lift_mm", "part", "cut_mm3", "cut_percent", "xmin", "xmax", "ymin", "ymax", "zmin", "zmax", "step_file"])
        w.writerows(rows)
    print("저장: results/thumb_clearance_cut.csv · cad/cut_*.step")


if __name__ == "__main__":
    main()
