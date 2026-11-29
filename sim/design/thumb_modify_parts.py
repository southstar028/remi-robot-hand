"""방식 A · 3 mm 띄움: 손바닥 판(R-Hand_Plate)·손목 받침(R-Wrist_Interface)을 깎은 새 부품 만들고 간섭 다시 확인

  python sim/design/thumb_modify_parts.py

1) 엄지 덩어리 + 받침 v1 을 0 ~ −75° (STEP_DEG 간격)로 돌리며 두 부품과 겹치는 부분을 모두 모음
2) 두 부품에서 그 부분을 잘라 낸 새 부품 → sim/design/cad/R-Hand_Plate_cut_v1.step · R-Wrist_Interface_cut_v1.step
3) 깎은 부품으로 계산한 각도 사이(STEP_DEG/2 어긋난 각도)까지 간섭 다시 계산 → results/thumb_modify_check.csv
깎은 모양은 틈 0 — 실제로 만들 땐 0.5 mm 정도 더 크게. 원본 STEP·시뮬 모델은 고치지 않음 (새 파일만 만듦)
"""
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import thumb_clearance_cut as tc     # noqa: E402
import thumb_interference as ti      # noqa: E402

HERE = Path(__file__).resolve().parent
LIFT = 3.0
STEP_DEG = 5.0              # 2.5° 는 메모리 5 GB 넘게 써서 중단함 (11/20)
MAX_DEG = 75.0


def main():
    import cadquery as cq
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    thumb, static_bb = ti.split_parts()
    moving = thumb + ti.base_pieces()
    angles = list(np.arange(0, -MAX_DEG - 1e-9, -STEP_DEG))
    check_only = "--check" in sys.argv       # 이미 만든 *_cut_v1.step 으로 간섭 확인만

    # 1) 깎을 부분 (엄지 덩어리 + 받침)
    res = {} if check_only else tc.cut_shapes(moving, static_bb, LIFT, angles)
    new_static = []
    for nm, ss, sb in static_bb:
        saved = HERE / "cad" / f"{nm.replace(' ', '_')}_cut_v1.step"
        if check_only and saved.exists():
            cut = max(cq.importers.importStep(str(saved)).val().Solids(), key=lambda s: s.Volume())
            new_static.append((nm, cut, cut.BoundingBox()))
            print(f"{nm}: 저장된 깎은 부품 사용 ({cut.Volume():.0f} mm³)")
        elif nm in res:
            comp, part, vol = res[nm]
            cut = part.cut(*comp.Solids())
            # 본체만 남김 (잘라 내고 남은 1~10 mm³ 부스러기는 버림 — 묶음 그대로 두면 겹침 계산이 틀어짐)
            cut = max(cut.Solids(), key=lambda s: s.Volume())
            short = nm.replace(" ", "_")
            path = HERE / "cad" / f"{short}_cut_v1.step"
            cq.exporters.export(cq.Workplane().add(cut), str(path))
            print(f"{nm}: {vol:.0f} mm³ 깎음 ({100 * vol / part.Volume():.1f}%) → {path.name}")
            new_static.append((nm, cut, cut.BoundingBox()))
        else:
            new_static.append((nm, ss, sb))

    # 3) 깎은 부품으로 다시 간섭 — 계산한 각도와 그 사이 각도 모두
    check = sorted(set(angles) | set(np.arange(-STEP_DEG / 2, -MAX_DEG, -STEP_DEG))) [::-1]
    rows = ti.sweep(moving, new_static, LIFT, check, verbose=False)
    tot = {a: 0.0 for a in check}
    for a, m, s, v in rows:
        tot[a] += v
    worst = max(tot, key=tot.get)
    print(f"깎은 뒤 간섭: 최대 {tot[worst]:.1f} mm³ ({worst:g}°) · 0.5 mm³ 넘는 각도 {[f'{a:g}' for a in check if tot[a] >= ti.MIN_VOL]}")
    with open(HERE / "results" / "thumb_modify_check.csv", "w", newline="", encoding="utf-8-sig") as fp:
        w = csv.writer(fp)
        w.writerow(["angle_deg", "moving_part", "static_part", "overlap_mm3"])
        for a, m, s, v in rows:
            w.writerow([f"{a:g}", m, s, f"{v:.1f}"])
    print("저장: results/thumb_modify_check.csv")


if __name__ == "__main__":
    main()
