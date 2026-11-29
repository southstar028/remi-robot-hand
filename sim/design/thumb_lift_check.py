"""방식 A: 엄지를 3 mm 띄웠을 때 손끝 거리가 얼마나 바뀌는지 (다음 과제 3번 확인 · I 프롬프트 4번 "기준값 다시")

  python sim/design/thumb_lift_check.py

회전 관절 모델(thumb_hinge.py 와 같음)을 LIFT 0 mm vs 3 mm 로 만들어 0 ~ −90° (5°) 거리 비교
결과: results/thumb_lift_check.csv · thumb_lift_check.png
"""
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import thumb_gap as tg      # noqa: E402
import thumb_model as tm    # noqa: E402
import thumb_rotate as tr   # noqa: E402

HERE = Path(__file__).resolve().parent
LIFTS = (0.0, 3.0)
ANGLES = np.arange(0, -90 - 1, -5)
NAMES = ("Index", "Middle", "Ring")


def main():
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    table = {}
    for L in LIFTS:
        m = tm.load(0.0, axis=tm.TILT_AXIS, hinge=True, lift_mm=L)
        table[L] = [{r["finger"]: r["gap_mm"] for r in tg.min_gaps(tg.tip_grid(m, {"thumb_base": float(a)}))}
                    for a in ANGLES]
    print("각도 | 띄움 0 mm (검지·중지·약지) | 띄움 3 mm | 차이")
    for i, a in enumerate(ANGLES):
        g0 = [table[0.0][i][n] for n in NAMES]
        g3 = [table[3.0][i][n] for n in NAMES]
        print(f"{a:4d}° | {g0[0]:5.1f} {g0[1]:5.1f} {g0[2]:5.1f} | {g3[0]:5.1f} {g3[1]:5.1f} {g3[2]:5.1f} | "
              f"{g3[0] - g0[0]:+5.1f} {g3[1] - g0[1]:+5.1f} {g3[2] - g0[2]:+5.1f}")
    # 손가락마다 가장 가까워지는 각도 · 거리
    for n in NAMES:
        for L in LIFTS:
            gaps = [table[L][i][n] for i in range(len(ANGLES))]
            k = int(np.argmin(gaps))
            print(f"  {tg.KOR[n]}: 띄움 {L:g} mm → 최소 {gaps[k]:.1f} mm ({ANGLES[k]}°)")
    with open(HERE / "results" / "thumb_lift_check.csv", "w", newline="", encoding="utf-8-sig") as fp:
        w = csv.writer(fp)
        w.writerow(["hinge_deg"] + [f"{n.lower()}_lift{L:g}_mm" for L in LIFTS for n in NAMES])
        for i, a in enumerate(ANGLES):
            w.writerow([a] + [f"{table[L][i][n]:.1f}" for L in LIFTS for n in NAMES])

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    tr.setup_font()
    fig, ax = plt.subplots(figsize=(7.5, 5.0), dpi=150)
    for n in NAMES:
        ax.plot(ANGLES, [table[0.0][i][n] for i in range(len(ANGLES))], color=tr.COLORS[n], lw=1.5, ls="--",
                label=f"엄지-{tg.KOR[n]} (기존)")
        ax.plot(ANGLES, [table[3.0][i][n] for i in range(len(ANGLES))], color=tr.COLORS[n], lw=2, marker="o", ms=4,
                label=f"엄지-{tg.KOR[n]} (3 mm 띄움)")
    ax.set_xlabel("엄지 받침 관절 각도 (°, - = 손바닥 쪽)")
    ax.set_ylabel("엄지 끝-손가락 끝 최소 거리 (mm)")
    ax.set_title("엄지 받침을 3 mm 띄웠을 때 손끝 최소 거리", fontsize=11, loc="left")
    ax.set_xticks(ANGLES[::2])
    ax.set_xlim(ANGLES[0] + 3, ANGLES[-1] - 3)
    ax.set_ylim(bottom=0)
    ax.grid(axis="y", color="#e5e4df", lw=0.8)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.legend(frameon=False, fontsize=8.5, loc="upper center", bbox_to_anchor=(0.5, -0.14), ncol=3)
    fig.tight_layout()
    fig.savefig(HERE / "results" / "thumb_lift_check.png")
    plt.close(fig)
    print("저장: results/thumb_lift_check.csv · .png")


if __name__ == "__main__":
    main()
