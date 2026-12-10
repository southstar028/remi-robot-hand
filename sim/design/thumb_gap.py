"""엄지 끝 ↔ 검지·중지·약지 끝 최소 거리 (설계팀 과제 0단계)

  python sim/design/thumb_gap.py                 원본 모델로 계산 → results/thumb_gap_baseline.csv
  python sim/design/thumb_gap.py --xml 파일.xml   다른(바꾼) 모델로 계산

계산 방법 (src/fingertip_table.py 와 같은 방식 — 기준값 6 · 39 · 72 mm 재현용):
  - 손가락마다 모터 2개: 모터1 = 굽힘 + 벌림, 모터2 = −굽힘 + 벌림
  - 굽힘 −30~90°(1° 간격) × 벌림 −20~20°(2° 간격) 모든 자세에서 손끝 점(site tip1~4) 위치를 구함
    (닫힌 링크라 모터 각도를 고정하고 나머지 관절을 구속식이 맞을 때까지 풂)
  - 엄지 손끝 모든 자세 × 다른 손가락 손끝 모든 자세 중 가장 가까운 거리
  - 좌표: 모델 원래 좌표 (x = 손바닥 앞 · y = 검지 쪽 · z = 손가락 끝 쪽), mm
  - 손끝 점은 손끝 껍데기 표면에서 약 3 mm 안쪽 → 거리 = 손끝 "점" 사이 거리 (표면끼리는 더 가까움)

원본 sim/AH_Right/mjcf 파일은 읽기만 한다.
"""
import argparse
import csv
import math
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROBOT_XML = HERE.parent / "AH_Right" / "mjcf" / "robot.xml"
RESULTS = HERE / "results"

FLEX = np.arange(-30.0, 90.0 + 0.5, 1.0)     # 굽힘(°)
ABD = np.arange(-20.0, 20.0 + 0.5, 2.0)      # 벌림(°)
NAMES = ["Index", "Middle", "Ring", "Thumb"]  # 모델 finger1~4
KOR = {"Index": "검지", "Middle": "중지", "Ring": "약지", "Thumb": "엄지"}
REFERENCE = {"Index": 6.0, "Middle": 39.0, "Ring": 72.0}   # 남별 계산 (11/13), 원본 모델


def load_model(xml=ROBOT_XML):
    """xml 파일 → MjModel (폴더 경로에 한글이 있어도 열리게 그 폴더로 옮겨서 연다)"""
    import mujoco
    xml = Path(xml).resolve()
    cwd = os.getcwd()
    try:
        os.chdir(xml.parent)
        return mujoco.MjModel.from_xml_path(xml.name)
    finally:
        os.chdir(cwd)


def load_model_from_string(text, folder):
    """xml 글자 → MjModel. folder = 메시(assets) 경로를 찾을 기준 폴더"""
    import mujoco
    cwd = os.getcwd()
    try:
        os.chdir(folder)
        return mujoco.MjModel.from_xml_string(text)
    finally:
        os.chdir(cwd)


class Kin:
    """모터 각도 → 나머지 관절을 구속식으로 풀어 손끝 위치 (src/fingertip_table.py 의 _Kin 과 같음)"""

    def __init__(self, model, extra_qpos=None):
        import mujoco
        self.mj, self.m = mujoco, model
        m = model
        self.d = mujoco.MjData(m)
        self.mq, fixed = {}, []
        for f in range(1, 5):
            for k in (1, 2):
                j = m.joint(f"finger{f}_motor{k}").id
                self.mq[(f, k)] = m.jnt_qposadr[j]
                fixed.append(m.jnt_dofadr[j])
        self.d.qpos[:] = 0
        for j in range(m.njnt):
            if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_BALL:
                self.d.qpos[m.jnt_qposadr[j]] = 1.0
        # 추가 관절(예: 엄지 받침 회전)은 정한 각도로 고정 — {관절 이름: 도}
        for name, deg in (extra_qpos or {}).items():
            j = m.joint(name).id
            self.d.qpos[m.jnt_qposadr[j]] = math.radians(deg)
            fixed.append(m.jnt_dofadr[j])
        self.passive = np.array([i for i in range(m.nv) if i not in fixed])
        self.tip_id = [m.site(f"tip{f}").id for f in range(1, 5)]
        self.cur = np.zeros((4, 2))           # 손가락마다 지금 (굽힘, 벌림)
        self._project()

    def _project(self, iters=60):
        mj, m, d = self.mj, self.m, self.d
        for _ in range(iters):
            mj.mj_fwdPosition(m, d)
            eq = d.efc_type == mj.mjtConstraint.mjCNSTR_EQUALITY
            J = d.efc_J.reshape(d.nefc, m.nv)[eq][:, self.passive]
            dq = np.zeros(m.nv)
            dq[self.passive] = -np.linalg.lstsq(J, d.efc_pos[eq], rcond=None)[0]
            mj.mj_integratePos(m, d.qpos, dq, 1.0)
            if np.abs(dq).max() < 1e-13:
                break
        mj.mj_fwdPosition(m, d)
        r = d.efc_pos[d.efc_type == mj.mjtConstraint.mjCNSTR_EQUALITY]
        if float(np.sqrt(r @ r)) > 1e-6:
            raise RuntimeError("구속식이 안 풀림")
        mj.mj_kinematics(m, d)

    def set(self, flex, abd, step=2.0):
        """손가락 4개를 같은 굽힘·벌림으로"""
        self.set_each([(flex, abd)] * 4, step)

    def set_each(self, poses, step=2.0):
        """손가락마다 (굽힘, 벌림) — 조금씩 옮겨 가며 풀어서 엉뚱한 조립 자세로 튀지 않게"""
        p0, p1 = self.cur, np.array(poses, float)
        n = max(1, int(math.ceil(np.abs(p1 - p0).max() / step)))
        for t in np.linspace(0, 1, n + 1)[1:]:
            p = p0 + t * (p1 - p0)
            for f in range(1, 5):
                fx, ab = p[f - 1]
                self.d.qpos[self.mq[(f, 1)]] = math.radians(fx + ab)
                self.d.qpos[self.mq[(f, 2)]] = math.radians(-fx + ab)
            self._project()
        self.cur = p1

    def tips(self):
        return np.array([self.d.site_xpos[i] for i in self.tip_id]) * 1000.0   # mm


def tip_grid(model, extra_qpos=None):
    """→ tips[4, len(FLEX), len(ABD), 3] mm (손가락 4개는 서로 독립이라 같은 각도로 같이 훑어도 됨)"""
    kin = Kin(model, extra_qpos)
    tips = np.zeros((4, len(FLEX), len(ABD), 3))
    kin.set(0.0, 0.0)
    kin.set(float(FLEX[0]), float(ABD[0]))
    for j, ab in enumerate(ABD):              # 지그재그로 훑어서 매번 바로 옆 자세에서 출발
        order = range(len(FLEX)) if j % 2 == 0 else range(len(FLEX) - 1, -1, -1)
        for i in order:
            kin.set(float(FLEX[i]), float(ab))
            tips[:, i, j] = kin.tips()
    return tips


def min_gaps(tips):
    """엄지 ↔ 각 손가락 최소 거리 → [{finger, gap_mm, 손가락 굽힘·벌림, 엄지 굽힘·벌림, 두 점 위치}]"""
    T = tips[3].reshape(-1, 3)
    rows = []
    for f, name in enumerate(NAMES[:3]):
        P = tips[f].reshape(-1, 3)
        d2 = (P * P).sum(1)[:, None] + (T * T).sum(1)[None, :] - 2.0 * P @ T.T
        a, b = np.unravel_index(int(np.argmin(d2)), d2.shape)
        fa, aa = np.unravel_index(a, tips.shape[1:3])
        fb, ab = np.unravel_index(b, tips.shape[1:3])
        rows.append(dict(finger=name, gap_mm=float(np.linalg.norm(P[a] - T[b])),
                         finger_flex=FLEX[fa], finger_abd=ABD[aa],
                         thumb_flex=FLEX[fb], thumb_abd=ABD[ab],
                         finger_tip=P[a], thumb_tip=T[b]))
    return rows


def save_csv(rows, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8-sig") as fp:   # 엑셀에서 한글 안 깨지게
        w = csv.writer(fp)
        w.writerow(["finger", "gap_mm", "finger_flex_deg", "finger_abd_deg", "thumb_flex_deg", "thumb_abd_deg",
                    "reference_mm"])
        for r in rows:
            w.writerow([r["finger"], f"{r['gap_mm']:.1f}", f"{r['finger_flex']:.0f}", f"{r['finger_abd']:.0f}",
                        f"{r['thumb_flex']:.0f}", f"{r['thumb_abd']:.0f}", REFERENCE.get(r["finger"], "")])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--xml", default=str(ROBOT_XML), help="계산할 모델 파일 (기본: 원본)")
    ap.add_argument("--out", default=str(RESULTS / "thumb_gap_baseline.csv"))
    args = ap.parse_args()
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    rows = min_gaps(tip_grid(load_model(args.xml)))
    print("엄지 끝 ↔ 손가락 끝 최소 거리 (굽힘 −30~90°, 벌림 −20~20°)")
    for r in rows:
        ref = REFERENCE[r["finger"]]
        print(f"  엄지 ↔ {KOR[r['finger']]}: {r['gap_mm']:5.1f} mm  (기준 {ref:.0f} mm)"
              f"  손가락 {r['finger_flex']:.0f}°/{r['finger_abd']:+.0f}° · 엄지 {r['thumb_flex']:.0f}°/{r['thumb_abd']:+.0f}°")
    save_csv(rows, Path(args.out))
    print(f"저장: {args.out}")


if __name__ == "__main__":
    main()
