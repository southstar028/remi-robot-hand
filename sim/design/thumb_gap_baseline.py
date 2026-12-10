"""원본 모델의 손끝 site 사이 최소 거리 재현 (실물/뷰어 구동 없음).

실행: python sim/design/thumb_gap_baseline.py
닫힌 링크 구속식과 각도 격자는 src/fingertip_table.py의 계산을 재사용한다.
"""
import csv
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from fingertip_table import ABD, FLEX, NAMES, _Kin


def nearest(a, b):
    """메모리를 제한하며 두 독립적인 자세 격자의 모든 조합 비교."""
    best = (float("inf"), 0, 0)
    for start in range(0, len(a), 128):
        distances = np.linalg.norm(a[start:start + 128, None] - b[None], axis=-1)
        i, j = np.unravel_index(np.argmin(distances), distances.shape)
        if distances[i, j] < best[0]:
            best = (float(distances[i, j]), start + int(i), int(j))
    return best


def main():
    out = Path(__file__).resolve().parent / "results"
    out.mkdir(exist_ok=True)
    kin = _Kin()
    m = kin.m
    tree = []
    for i in range(m.nbody):
        depth, parent = 0, i
        while parent:
            depth += 1
            parent = int(m.body_parentid[parent])
        tree.append("  " * depth + (m.body(i).name or f"body#{i}"))
    (out / "baseline_body_tree.txt").write_text("\n".join(tree) + "\n")
    print("Body tree:\n" + "\n".join(tree), flush=True)
    tips = np.empty((4, len(FLEX), len(ABD), 3))
    kin.set(0, 0)
    for j, ab in enumerate(ABD):
        order = range(len(FLEX)) if j % 2 == 0 else range(len(FLEX) - 1, -1, -1)
        for i in order:
            kin.set(float(FLEX[i]), float(ab))
            tips[:, i, j] = kin.tips()
    rows = []
    for f, expected in enumerate((6, 39, 72)):
        gap, i, j = nearest(tips[f].reshape(-1, 3), tips[3].reshape(-1, 3))
        fi, ai = np.unravel_index(i, tips.shape[1:3])
        ft, at = np.unravel_index(j, tips.shape[1:3])
        row = dict(finger=NAMES[f], gap_mm=gap, reference_mm=expected,
                   difference_mm=gap - expected,
                   finger_flex_deg=FLEX[fi], finger_abd_deg=ABD[ai],
                   thumb_flex_deg=FLEX[ft], thumb_abd_deg=ABD[at])
        rows.append(row)
        print(row, flush=True)
    with (out / "baseline_gaps.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    # README는 정수 mm이므로 근처 값 재현 여부를 1 mm 이내로 판정한다.
    if any(abs(row["difference_mm"]) > 1.0 for row in rows):
        raise SystemExit("기준 차이 1 mm 초과: 원인 확인 필요")
    print("PASS: 모든 기준값과 차이 1 mm 이내 (충돌·파지 성능 검증 아님)")


if __name__ == "__main__":
    main()
