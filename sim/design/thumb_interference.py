"""받침 + 엄지 덩어리를 회전축으로 0 ~ −90° 돌리며 다른 부품과 겹치는(간섭) 부피 계산 — 다음 과제 2번(간섭 검사)

  python sim/design/thumb_interference.py

- 모양: 제작사 손 STEP(cad_step.py) + 받침 v1(cad/thumb_base_v1_part*.step). 엄지 손가락은 STEP 속 자세 그대로
- 방식 A: 엄지 덩어리와 받침을 LIFT 만큼 손가락 쪽(+z)으로 띄운 뒤 돌림 (회전 중심도 같이 올라감)
- 회전: 축 (−0.5, 0, 0.866), − 각도 = 손바닥 쪽 (시뮬 thumb_hinge.py 와 같은 방향)
- 결과: results/thumb_interference.csv (각도 · 돌아가는 부품 · 부딪히는 부품 · 겹친 부피 mm³)
        results/thumb_interference.png (각도별 겹친 부피 — 손목·손바닥 쪽 / 다른 손가락 쪽)
겹친 부피 0.5 mm³ 미만은 맞닿음·계산 오차로 보고 뺀다.
"""
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cad_step                 # noqa: E402
import thumb_base_cad as tb     # noqa: E402

HERE = Path(__file__).resolve().parent
RESULTS = HERE / "results"
LIFT = tb.PLATE_T
ANGLES = list(range(0, -91, -5))
MIN_VOL = 0.5


def is_thumb(nm, bb):
    """엄지 받침 쪽 부품: 손바닥 아래쪽(z 중심 < 47, x 중심 > −15) 또는 엄지 손가락(x 중심 > 40)"""
    if "Wrist_Interface" in nm or "Hand_Plate" in nm:
        return False
    cx, cz = (bb[0] + bb[3]) / 2, (bb[2] + bb[5]) / 2
    return (cz < 47 and cx > -15) or (cx > 40 and cz < 100)


def bbox_overlap(a, b, pad=0.05):
    return all(a[i] - pad <= b[i + 3] and b[i] - pad <= a[i + 3] for i in range(3))


def split_parts():
    import cadquery as cq
    moving, static = [], []
    for nm, shp, bb in cad_step.read_parts():
        (moving if is_thumb(nm, bb) else static).append((nm, cq.Shape.cast(shp)))
    return moving, [(nm, s, s.BoundingBox()) for nm, s in static]


def sweep(moving, static_bb, lift_mm, angles, verbose=True):
    """moving(받침 포함)을 lift_mm 띄우고 각도마다 겹친 부피 → [(각도, 돌아가는 부품, 고정 부품, mm³)]"""
    import cadquery as cq
    lift = cq.Vector(0, 0, lift_mm)
    moving = [(nm, s.translate(lift)) for nm, s in moving]
    pivot = cq.Vector(*tb.PIVOT) + lift
    axis_end = pivot + cq.Vector(*tb.AXIS)
    rows = []
    for ang in angles:
        hits = {}
        for mn, ms in moving:
            r = ms.rotate(pivot, axis_end, ang) if ang else ms
            rb = r.BoundingBox()
            rbb = (rb.xmin, rb.ymin, rb.zmin, rb.xmax, rb.ymax, rb.zmax)
            for sn, ss, sb in static_bb:
                if not bbox_overlap(rbb, (sb.xmin, sb.ymin, sb.zmin, sb.xmax, sb.ymax, sb.zmax)):
                    continue
                try:
                    vol = r.intersect(ss).Volume()
                except Exception:
                    continue
                if vol >= MIN_VOL:
                    hits[(mn, sn)] = hits.get((mn, sn), 0.0) + vol
        for (mn, sn), vol in sorted(hits.items(), key=lambda kv: -kv[1]):
            rows.append((ang, mn, sn, vol))
        palm = sum(v for (m, s), v in hits.items() if "Wrist" in s or "Hand_Plate" in s)
        other = sum(v for (m, s), v in hits.items() if not ("Wrist" in s or "Hand_Plate" in s))
        top = ", ".join(f"{m}↔{s} {v:.0f}" for (m, s), v in sorted(hits.items(), key=lambda kv: -kv[1])[:3])
        if verbose:
            print(f"{ang:4d}° | 손목·손바닥 {palm:7.1f} mm³ · 다른 부품 {other:7.1f} mm³ | {top}")
    return rows


def base_pieces(plate_t=None):
    """받침 조각들. plate_t 를 주면 그 두께로 새로 만듦 (파일 저장 안 함), 아니면 cad/ 의 v1 파일"""
    import cadquery as cq
    if plate_t is None:
        return [("받침 " + p.stem.split("_")[-1], cq.importers.importStep(str(p)).val())
                for p in sorted((HERE / "cad").glob("thumb_base_v1_part*.step"))]
    old = tb.PLATE_T
    tb.PLATE_T = plate_t
    try:
        body, _, _ = tb.build()
    finally:
        tb.PLATE_T = old
    return [(f"받침 part{i + 1}", s) for i, s in enumerate(body.val().Solids())]


def compare_lifts(lifts, step):
    """띄우는 높이(= 받침 판 두께)별 간섭 부피 비교 → results/thumb_interference_lift.csv · .png"""
    angles = list(range(0, -91, -step))
    thumb, static_bb = split_parts()
    table = {}
    for L in lifts:
        rows = sweep(thumb + base_pieces(L), static_bb, L, angles, verbose=False)
        tot = {a: 0.0 for a in angles}
        for ang, mn, sn, vol in rows:
            tot[ang] += vol
        table[L] = tot
        worst = max(tot, key=tot.get)
        free = [a for a in angles if tot[a] < MIN_VOL]
        print(f"띄움 {L:4.1f} mm | 최대 {tot[worst]:7.1f} mm³ ({worst}°) | 간섭 없는 각도: {free}")
    RESULTS.mkdir(parents=True, exist_ok=True)
    with open(RESULTS / "thumb_interference_lift.csv", "w", newline="", encoding="utf-8-sig") as fp:
        w = csv.writer(fp)
        w.writerow(["lift_mm"] + [f"{a}deg_mm3" for a in angles])
        for L in lifts:
            w.writerow([L] + [f"{table[L][a]:.1f}" for a in angles])
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import thumb_rotate as tr
    tr.setup_font()
    colors = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#008300"]
    fig, ax = plt.subplots(figsize=(7.5, 4.8), dpi=150)
    for L, col in zip(lifts, colors):
        ax.plot(angles, [table[L][a] for a in angles], color=col, lw=2, marker="o", ms=5, label=f"{L:g} mm 띄움")
    ax.set_xlabel("엄지 받침 관절 각도 (°, - = 손바닥 쪽)")
    ax.set_ylabel("손목 받침·손바닥 판과 겹친 부피 (mm³)")
    ax.set_title("엄지를 띄우는 높이에 따른 간섭 부피", fontsize=11, loc="left")
    ax.set_xticks(angles)
    ax.set_xlim(angles[0] + 3, angles[-1] - 3)
    ax.set_ylim(bottom=0)
    ax.grid(axis="y", color="#e5e4df", lw=0.8)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.legend(frameon=False, fontsize=9, loc="upper center", bbox_to_anchor=(0.5, -0.14), ncol=len(lifts))
    fig.tight_layout()
    fig.savefig(RESULTS / "thumb_interference_lift.png")
    plt.close(fig)
    print("저장:", RESULTS / "thumb_interference_lift.csv", "· .png")


def main():
    import argparse
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    ap = argparse.ArgumentParser()
    ap.add_argument("--lifts", help="띄우는 높이 여러 개 비교 (mm, 쉼표), 예: 6,10,15,20")
    ap.add_argument("--step", type=int, default=10, help="--lifts 일 때 각도 간격 (°)")
    args = ap.parse_args()
    if args.lifts:
        compare_lifts([float(x) for x in args.lifts.split(",")], args.step)
        return
    thumb, static_bb = split_parts()
    moving = thumb + base_pieces()
    print(f"돌아가는 부품 {len(moving)}개 · 고정 부품 {len(static_bb)}개")
    rows = sweep(moving, static_bb, LIFT, ANGLES)

    RESULTS.mkdir(parents=True, exist_ok=True)
    with open(RESULTS / "thumb_interference.csv", "w", newline="", encoding="utf-8-sig") as fp:
        w = csv.writer(fp)
        w.writerow(["angle_deg", "moving_part", "static_part", "overlap_mm3"])
        for ang, mn, sn, vol in rows:
            w.writerow([ang, mn, sn, f"{vol:.1f}"])
    plot(rows, RESULTS / "thumb_interference.png")
    print("저장:", RESULTS / "thumb_interference.csv", "· .png")


def plot(rows, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import thumb_rotate as tr
    tr.setup_font()
    palm = {a: 0.0 for a in ANGLES}
    other = {a: 0.0 for a in ANGLES}
    for ang, mn, sn, vol in rows:
        (palm if ("Wrist" in sn or "Hand_Plate" in sn) else other)[ang] += vol
    fig, ax = plt.subplots(figsize=(7.5, 4.6), dpi=150)
    ax.plot(ANGLES, [palm[a] for a in ANGLES], color="#2a78d6", lw=2, marker="o", ms=5, label="손목 받침·손바닥 판과 겹침")
    ax.plot(ANGLES, [other[a] for a in ANGLES], color="#eb6834", lw=2, marker="o", ms=5, label="다른 손가락 부품과 겹침")
    ax.set_xlabel("엄지 받침 관절 각도 (°, - = 손바닥 쪽)")
    ax.set_ylabel("겹친 부피 (mm³)")
    ax.set_title("엄지 받침 회전 시 간섭 부피 (받침 v1, 엄지 3 mm 띄움)", fontsize=11, loc="left")
    ax.set_xticks(ANGLES[::2])
    ax.set_xlim(ANGLES[0] + 3, ANGLES[-1] - 3)
    ax.set_ylim(bottom=0)
    ax.grid(axis="y", color="#e5e4df", lw=0.8)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.legend(frameon=False, fontsize=9, loc="upper center", bbox_to_anchor=(0.5, -0.14), ncol=2)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


if __name__ == "__main__":
    main()
