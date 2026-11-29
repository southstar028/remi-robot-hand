"""엄지 받침에 회전 관절 1개 + 위치 제어 모터 1개 추가 (설계팀 과제 2단계)

  python sim/design/thumb_hinge.py

회전축 (README 회전축안): 엄지 뿌리 점 (28.1, 24.5, 26.2) mm 를 지나고,
  손가락 방향(z)에서 손등 쪽(−x)으로 30° 기운 축 → 방향 (−0.5, 0, 0.866)
관절·모터 이름 thumb_base, 범위 −90~0° (− = 손바닥 쪽으로 돌림). 원래 서보 8개는 그대로.

결과 (sim/design/results/):
  thumb_hinge_gaps.csv    관절 각도 0 ~ −90° (5°씩) 거리 표
  thumb_hinge_gaps.png    각도-거리 그래프
  thumb_hinge_poses.png   −10° 검지 · −40° 중지 · −60° 약지 에서 엄지가 가장 가까워지는 자세
모델: sim/design/models/thumb_hinge.xml (viewer 로 보면 오른쪽 Control 창에 thumb_base 슬라이더가 생김)
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import thumb_gap as tg        # noqa: E402
import thumb_model as tm      # noqa: E402
import thumb_rotate as tr     # noqa: E402

HERE = Path(__file__).resolve().parent
RESULTS = HERE / "results"
ANGLES = np.arange(0, -90 - 1, -5)
KEY = [(-10, "Index"), (-40, "Middle"), (-60, "Ring")]     # README: 이 각도에서 이 손가락과 닿음


def hinge_model(**kw):
    return tm.load(0.0, axis=tm.TILT_AXIS, hinge=True, **kw)


def check_motor(model, target_deg=-40.0, seconds=2.0):
    """모터 명령 → 시뮬을 돌려 관절이 그 각도로 가는지 (손가락 서보 8개는 0°)"""
    import mujoco
    d = mujoco.MjData(model)
    for j in range(model.njnt):
        if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_BALL:
            d.qpos[model.jnt_qposadr[j]] = 1.0
    d.ctrl[:] = 0.0
    d.ctrl[model.actuator("thumb_base").id] = math.radians(target_deg)
    for _ in range(int(seconds / model.opt.timestep)):
        mujoco.mj_step(model, d)
    return math.degrees(d.qpos[model.jnt_qposadr[model.joint("thumb_base").id]])


def plot_gaps(table, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    tr.setup_font()
    fig, ax = plt.subplots(figsize=(7.5, 5.0), dpi=150)
    for name in ("Index", "Middle", "Ring"):
        y = [r[name]["gap_mm"] for r in table]
        ax.plot(ANGLES, y, color=tr.COLORS[name], lw=2, marker="o", ms=5, label=f"엄지-{tg.KOR[name]}")
    for a, name in KEY:
        ax.axvline(a, color="#a3a29b", lw=1, ls="--", zorder=0)
        ax.text(a - 0.8, ax.get_ylim()[1] * 0.97, f"{a}° {tg.KOR[name]}", va="top", ha="left", fontsize=9,
                color="#52514e")
    ax.set_xlabel("엄지 받침 관절 각도 (°, - = 손바닥 쪽)")
    ax.set_ylabel("엄지 끝-손가락 끝 최소 거리 (mm)")
    ax.set_title("엄지 받침 관절 각도에 따른 손끝 최소 거리", fontsize=11, loc="left")
    ax.set_xticks(ANGLES[::2])
    ax.set_xlim(ANGLES[0] + 3, ANGLES[-1] - 3)          # 왼쪽 0° → 오른쪽 −90°
    ax.set_ylim(bottom=0)
    ax.grid(axis="y", color="#e5e4df", lw=0.8)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.legend(frameon=False, fontsize=9, loc="upper center", bbox_to_anchor=(0.5, -0.14), ncol=3)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_poses(rows_at, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    tr.setup_font()
    m = hinge_model(for_render=True)
    fig, axes = plt.subplots(1, 3, figsize=(12, 5.0), dpi=150)
    for ax, (a, name) in zip(axes, KEY):
        poses, pair = tr.pose_for(rows_at[a][name], name)
        img, d = tr.render_pose(m, poses, pair, extra_qpos={"thumb_base": a})
        ax.imshow(img)
        ax.set_title(f"받침 관절 {a}°, 엄지-{tg.KOR[name]}: {d:.1f} mm", fontsize=11)
        ax.axis("off")
    fig.suptitle("엄지 받침 관절 각도별 엄지-손가락 최근접 자세", fontsize=11)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def main():
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    RESULTS.mkdir(parents=True, exist_ok=True)
    m = hinge_model()
    table = []
    print("관절 각도 | 엄지↔검지 · 중지 · 약지 (mm)")
    for a in ANGLES:
        rows = {r["finger"]: r for r in tg.min_gaps(tg.tip_grid(m, {"thumb_base": float(a)}))}
        table.append(rows)
        print(f"  {a:4d}°  | {rows['Index']['gap_mm']:5.1f} · {rows['Middle']['gap_mm']:5.1f} · {rows['Ring']['gap_mm']:5.1f}")

    with open(RESULTS / "thumb_hinge_gaps.csv", "w", newline="", encoding="utf-8-sig") as fp:
        w = csv.writer(fp)
        w.writerow(["hinge_deg", "index_mm", "middle_mm", "ring_mm"])
        for a, rows in zip(ANGLES, table):
            w.writerow([a] + [f"{rows[n]['gap_mm']:.1f}" for n in ("Index", "Middle", "Ring")])

    rows_at = {int(a): r for a, r in zip(ANGLES, table)}
    print("README 각도에서:")
    for a, name in KEY:
        r = rows_at[a]
        print(f"  {a}°: 검지 {r['Index']['gap_mm']:.1f} · 중지 {r['Middle']['gap_mm']:.1f} · 약지 {r['Ring']['gap_mm']:.1f} mm"
              f"  (← {tg.KOR[name]})")
    got = check_motor(m, -40.0)
    print(f"모터 확인: thumb_base 모터에 −40° 명령 → 2초 뒤 관절 {got:.1f}°")

    plot_gaps(table, RESULTS / "thumb_hinge_gaps.png")
    plot_poses(rows_at, RESULTS / "thumb_hinge_poses.png")
    xml = tm.save(tm.make_xml(0.0, axis=tm.TILT_AXIS, hinge=True), HERE / "models" / "thumb_hinge.xml")
    print(f"저장: results/thumb_hinge_gaps.csv · thumb_hinge_gaps.png · thumb_hinge_poses.png · {xml}")


if __name__ == "__main__":
    main()
