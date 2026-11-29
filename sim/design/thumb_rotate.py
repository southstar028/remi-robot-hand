"""엄지 받침을 손가락 방향 축(z)으로 0~60° 돌려 고정 → 엄지 ↔ 검지·중지·약지 최소 거리 (설계팀 과제 1단계)

  python sim/design/thumb_rotate.py

결과 (sim/design/results/):
  thumb_rotate_gaps.csv   각도별 거리 표
  thumb_rotate_gaps.png   각도-거리 그래프
  thumb_rotate_best.png   지금(0°) vs 추천 각도에서 엄지가 검지·중지에 가장 가까워지는 자세 그림
그리고 추천 각도 모델 sim/design/models/thumb_rot<각도>.xml (viewer 로 보기용)

각도 = 엄지 받침을 손바닥 쪽으로 돌린 양(°). 모델 좌표로는 z축 기준 −각도 회전.
  (+로 돌리면 엄지가 손등 쪽으로 가서 거리가 늘어남 — 남별 계산 45° = 이 방향, 검지 7 · 중지 8 · 약지 32 mm)
회전 중심 = 엄지 뿌리 점 (28.1, 24.5, 26.2) mm. 거리 계산은 thumb_gap.py 와 같음.
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import thumb_gap as tg      # noqa: E402
import thumb_model as tm    # noqa: E402

HERE = Path(__file__).resolve().parent
RESULTS = HERE / "results"
ANGLES = np.arange(0, 60 + 1, 5)
COLORS = {"Index": "#2a78d6", "Middle": "#eb6834", "Ring": "#1baf7a"}   # 검지·중지·약지 (고정 순서)
NAMBYEOL_45 = {"Index": 7.0, "Middle": 8.0, "Ring": 32.0}


def model_at(theta, **kw):
    return tm.load(-float(theta), **kw)


def best_angle(table):
    """검지·중지 둘 다 가까운 각도 = 둘 중 먼 쪽 거리가 가장 작은 각도"""
    score = [max(r["Index"]["gap_mm"], r["Middle"]["gap_mm"]) for r in table]
    return int(np.argmin(score))


# ---------- 그림 ----------
def render_pose(model, poses, pair, extra_qpos=None, size=900):
    """poses = 손가락 4개 (굽힘, 벌림) · pair = (손가락 번호 0~2, 3) → 두 손끝을 잇는 선과 점을 그린 이미지"""
    import mujoco
    kin = tg.Kin(model, extra_qpos)
    kin.set_each(poses)
    tips = kin.tips() / 1000.0
    r = mujoco.Renderer(model, size, size)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = (0.035, 0.01, 0.075)
    cam.distance, cam.azimuth, cam.elevation = 0.26, 120.0, -10.0     # 엄지 쪽 옆에서 비스듬히 (엄지-손가락 고리가 보이게)
    opt = mujoco.MjvOption()
    r.update_scene(kin.d, cam, opt)
    scn = r.scene
    a, b = tips[pair[0]], tips[pair[1]]
    for p in (a, b):
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.0045, 0, 0]), p, np.eye(3).ravel(),
                            np.array([0.85, 0.1, 0.1, 1.0], np.float32))
        scn.ngeom += 1
    g = scn.geoms[scn.ngeom]
    mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).ravel(),
                        np.array([0.85, 0.1, 0.1, 1.0], np.float32))
    mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.0018, a, b)
    scn.ngeom += 1
    img = r.render()
    r.close()
    return crop(img), float(np.linalg.norm(a - b) * 1000)


def crop(img, pad=20):
    """흰 여백 잘라내기"""
    mask = (img < 245).any(axis=2)
    ys, xs = np.where(mask)
    if len(ys) == 0:
        return img
    y0, y1 = max(ys.min() - pad, 0), min(ys.max() + pad, img.shape[0])
    x0, x1 = max(xs.min() - pad, 0), min(xs.max() + pad, img.shape[1])
    return img[y0:y1, x0:x1]


def pose_for(row, finger):
    """최소 거리 자세 → 손가락 4개 (굽힘, 벌림). 나머지 손가락은 펴기(0°)"""
    poses = [(0.0, 0.0)] * 4
    f = tg.NAMES.index(finger)
    poses[f] = (row["finger_flex"], row["finger_abd"])
    poses[3] = (row["thumb_flex"], row["thumb_abd"])
    return poses, (f, 3)


def setup_font():
    import matplotlib
    from matplotlib import font_manager
    # 맑은 고딕은 matplotlib 에서 '받'의 ㅏ가 깨져 보여 맨 뒤로. Noto Sans KR 은 가는 굵기만 깔린 경우가 있어 그 앞에
    for name in ("Hancom Gothic", "NanumGothic", "AppleGothic", "Noto Sans KR", "Malgun Gothic"):
        if any(f.name == name for f in font_manager.fontManager.ttflist):
            matplotlib.rcParams["font.family"] = name
            break
    matplotlib.rcParams["axes.unicode_minus"] = False


def plot_gaps(table, best, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    setup_font()
    fig, ax = plt.subplots(figsize=(7.5, 4.6), dpi=150)
    for name in ("Index", "Middle", "Ring"):
        y = [r[name]["gap_mm"] for r in table]
        ax.plot(ANGLES, y, color=COLORS[name], lw=2, marker="o", ms=5, label=f"엄지-{tg.KOR[name]}")
        ax.annotate(f"{y[-1]:.0f}", (ANGLES[-1], y[-1]), xytext=(6, 0), textcoords="offset points",
                    va="center", fontsize=9, color="#52514e")
    ax.scatter([45] * 3, list(NAMBYEOL_45.values()), marker="x", s=40, color="#52514e", zorder=5,
               label="기존 계산값 (45°)")
    b = ANGLES[best]
    ax.axvline(b, color="#a3a29b", lw=1, ls="--", zorder=0)
    ax.text(b - 0.6, ax.get_ylim()[1] * 0.97, f"{b}°", va="top", ha="right", fontsize=9, color="#52514e")
    ax.set_xlabel("엄지 받침을 손바닥 쪽으로 돌린 각도 (°)")
    ax.set_ylabel("엄지 끝-손가락 끝 최소 거리 (mm)")
    ax.set_title("엄지 받침 고정 각도에 따른 손끝 최소 거리", fontsize=11, loc="left")
    ax.set_xticks(ANGLES)
    ax.set_ylim(bottom=0)
    ax.grid(axis="y", color="#e5e4df", lw=0.8)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.legend(frameon=False, fontsize=9, loc="upper right")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_best(table, best, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    setup_font()
    b = ANGLES[best]
    panels = [(0, "Middle", f"기존 (0°), 엄지-중지"),
              (best, "Index", f"받침 {b}°, 엄지-검지"),
              (best, "Middle", f"받침 {b}°, 엄지-중지")]
    models = {}
    fig, axes = plt.subplots(1, 3, figsize=(12, 5.0), dpi=150)
    for ax, (k, finger, title) in zip(axes, panels):
        th = ANGLES[k]
        if th not in models:
            models[th] = model_at(th, for_render=True)
        poses, pair = pose_for(table[k][finger], finger)
        img, d = render_pose(models[th], poses, pair)
        ax.imshow(img)
        ax.set_title(f"{title}: {d:.1f} mm", fontsize=11)
        ax.axis("off")
    fig.suptitle("엄지 받침 고정 각도별 엄지-손가락 최근접 자세 (빨간 선: 두 손끝 점 사이 거리)", fontsize=11)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def main():
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    RESULTS.mkdir(parents=True, exist_ok=True)
    table = []
    print("받침 각도 | 엄지↔검지 · 중지 · 약지 (mm)")
    for th in ANGLES:
        rows = {r["finger"]: r for r in tg.min_gaps(tg.tip_grid(model_at(th)))}
        table.append(rows)
        print(f"  {th:3d}°   | {rows['Index']['gap_mm']:5.1f} · {rows['Middle']['gap_mm']:5.1f} · {rows['Ring']['gap_mm']:5.1f}")

    with open(RESULTS / "thumb_rotate_gaps.csv", "w", newline="", encoding="utf-8-sig") as fp:
        w = csv.writer(fp)
        w.writerow(["base_angle_deg", "index_mm", "middle_mm", "ring_mm"]
                   + [f"{n.lower()}_{k}" for n in ("Index", "Middle", "Ring")
                      for k in ("finger_flex", "finger_abd", "thumb_flex", "thumb_abd")])
        for th, rows in zip(ANGLES, table):
            w.writerow([th] + [f"{rows[n]['gap_mm']:.1f}" for n in ("Index", "Middle", "Ring")]
                       + [f"{rows[n][k]:.0f}" for n in ("Index", "Middle", "Ring")
                          for k in ("finger_flex", "finger_abd", "thumb_flex", "thumb_abd")])

    best = best_angle(table)
    b = ANGLES[best]
    print(f"추천 각도 {b}° (검지·중지 중 먼 쪽이 가장 가까움): "
          f"검지 {table[best]['Index']['gap_mm']:.1f} · 중지 {table[best]['Middle']['gap_mm']:.1f} · "
          f"약지 {table[best]['Ring']['gap_mm']:.1f} mm")
    plot_gaps(table, best, RESULTS / "thumb_rotate_gaps.png")
    plot_best(table, best, RESULTS / "thumb_rotate_best.png")
    xml = tm.save(tm.make_xml(-float(b)), HERE / "models" / f"thumb_rot{b}.xml")
    print(f"저장: {RESULTS / 'thumb_rotate_gaps.csv'} · .png · thumb_rotate_best.png · {xml}")


if __name__ == "__main__":
    main()
