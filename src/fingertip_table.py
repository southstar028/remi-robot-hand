"""로봇 손끝 위치표 — 리타게팅 B안이 쓰는 "이 각도면 손끝이 여기" 표

  python src/fingertip_table.py          표 만들기 (처음 한 번, 약 10초) → src/fingertip_table.npz
  python src/fingertip_table.py --info   표 요약 (손끝 움직이는 범위·엄지와 손끝 사이 최소 간격)

teleop.py 가 표가 없으면 자동으로 만든다. 표는 git에 안 올린다(.gitignore) — 모델이 같으면 누가 만들어도 같다.

계산 방법:
  제작사 MuJoCo 모델(sim/AH_Right/mjcf/robot.xml)의 손가락은 닫힌 링크(모터 2개 + 링크 + 공 관절)라서
  모터 각도를 고정하고 나머지 관절을 구속식이 맞을 때까지 뉴턴법으로 푼다 (= 시뮬을 오래 기다려 멈춘 자세).
  굽힘 −30°~90°(1°) × 벌림 −20°~20°(2°) 모든 조합에서 손끝 점(tip1~4)의 위치를 손바닥 좌표(mm)로 저장.
  모터 = (굽힘 + 벌림, −굽힘 + 벌림) — retarget_angle.py 의 servo_deg 와 같은 부호 (영점 보정값 제외).

손바닥 좌표 (모델 원래 좌표 그대로): x = 손바닥 앞(손가락이 굽는 쪽) · y = 검지 쪽 · z = 손가락 끝 쪽
손끝 점은 손끝 껍데기 표면에서 약 3 mm 안쪽, 맨 끝에서 약 7 mm 안쪽이다.
"""
import argparse
import math
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROBOT_XML = HERE.parent / "sim" / "AH_Right" / "mjcf" / "robot.xml"
TABLE = HERE / "fingertip_table.npz"

FLEX = np.arange(-30.0, 90.0 + 0.5, 1.0)     # 굽힘(°)
ABD = np.arange(-20.0, 20.0 + 0.5, 2.0)      # 벌림(°)
NAMES = ["Index", "Middle", "Ring", "Thumb"]  # 모델 finger1~4 = 검지·중지·약지·엄지 (서보 ID 1·2 … 7·8)


def _load_model():
    import mujoco
    cwd = os.getcwd()
    try:
        os.chdir(ROBOT_XML.parent)            # 폴더 경로에 한글이 있어도 열리게
        return mujoco.MjModel.from_xml_path(ROBOT_XML.name)
    finally:
        os.chdir(cwd)


class _Kin:
    """모터 각도 → 나머지 관절을 구속식으로 풀어 손끝 위치"""

    def __init__(self):
        import mujoco
        self.mj = mujoco
        self.m = m = _load_model()
        self.d = mujoco.MjData(m)
        self.mq, motor_dofs = {}, []
        for f in range(1, 5):
            for k in (1, 2):
                j = m.joint(f"finger{f}_motor{k}").id
                self.mq[(f, k)] = m.jnt_qposadr[j]
                motor_dofs.append(m.jnt_dofadr[j])
        self.passive = np.array([i for i in range(m.nv) if i not in motor_dofs])
        self.d.qpos[:] = 0
        for j in range(m.njnt):
            if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_BALL:
                self.d.qpos[m.jnt_qposadr[j]] = 1.0
        self.tip_id = [m.site(f"tip{f}").id for f in range(1, 5)]
        self.base_id = [m.site(f"closing_1 ({f})_2").id for f in range(1, 5)]
        self.pivot_id = [m.site(f"closing_3 ({f})_2").id for f in range(1, 5)]   # 첫째 마디 관절 핀
        self.cur = (0.0, 0.0)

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
        """현재 자세에서 조금씩 옮겨 가며 푼다 (엉뚱한 조립 자세로 튀지 않게). 손가락 4개 동시에"""
        f0, a0 = self.cur
        n = max(1, int(math.ceil(max(abs(flex - f0), abs(abd - a0)) / step)))
        for t in np.linspace(0, 1, n + 1)[1:]:
            fx, ab = f0 + t * (flex - f0), a0 + t * (abd - a0)
            for f in range(1, 5):
                self.d.qpos[self.mq[(f, 1)]] = math.radians(fx + ab)
                self.d.qpos[self.mq[(f, 2)]] = math.radians(-fx + ab)
            self._project()
        self.cur = (flex, abd)

    def tips(self):
        return np.array([self.d.site_xpos[i] for i in self.tip_id]) * 1000.0   # mm

    def bases(self):
        return np.array([self.d.site_xpos[i] for i in self.base_id]) * 1000.0

    def pivots(self):
        return np.array([self.d.site_xpos[i] for i in self.pivot_id]) * 1000.0


def build(path=TABLE, verbose=True):
    import time
    t = time.time()
    kin = _Kin()
    tips = np.zeros((4, len(FLEX), len(ABD), 3), dtype=np.float32)
    kin.set(0.0, 0.0)
    bases = kin.bases()                       # 손가락 뿌리(벌림 축) — 손바닥에 고정이라 각도와 무관
    pivots = kin.pivots()                     # 첫째 마디 관절 핀 — 벌림 0일 때 위치 (굽혀도 안 움직임)
    kin.set(30.0, 0.0)
    if np.abs(kin.pivots() - pivots).max() > 0.5:
        raise RuntimeError("첫째 마디 핀이 굽힘에 따라 움직임 — 모델 확인 필요")
    kin.set(float(FLEX[0]), float(ABD[0]))
    for j, ab in enumerate(ABD):              # 지그재그로 훑어서 매번 바로 옆 자세에서 출발
        order = range(len(FLEX)) if j % 2 == 0 else range(len(FLEX) - 1, -1, -1)
        for i in order:
            kin.set(float(FLEX[i]), float(ab))
            tips[:, i, j] = kin.tips()
    np.savez_compressed(path, flex=FLEX, abd=ABD, tips=tips, bases=bases.astype(np.float32),
                        pivots=pivots.astype(np.float32), names=np.array(NAMES))
    if verbose:
        print(f"손끝 위치표 저장: {path}  ({time.time() - t:.1f}초)")
    return load(path)


def load(path=TABLE, build_if_missing=True):
    """→ dict(flex[nf], abd[na], tips[4, nf, na, 3] mm, bases[4, 3] mm, pivots[4, 3] mm)"""
    path = Path(path)
    keys = ("flex", "abd", "tips", "bases", "pivots")
    if path.exists():
        z = np.load(path)
        if all(k in z for k in keys):
            return {k: z[k] for k in keys}
        print("손끝 위치표가 예전 형식이라 다시 만들어요…")
    elif not build_if_missing:
        raise FileNotFoundError(path)
    else:
        print("손끝 위치표가 없어서 만들어요 (처음 한 번, mujoco 필요)…")
    return build(path)


def info(tb):
    flex, abd, tips = tb["flex"], tb["abd"], tb["tips"]
    j0 = int(np.argmin(np.abs(abd)))
    print(f"굽힘 {flex[0]:.0f}~{flex[-1]:.0f}° × 벌림 {abd[0]:.0f}~{abd[-1]:.0f}° · 손가락 {len(NAMES)}개")
    for f, n in enumerate(NAMES):
        piv = tb["pivots"][f]
        p_open, p_close = tips[f, 0, j0], tips[f, np.searchsorted(flex, 85.0), j0]
        L = np.linalg.norm(p_open - piv)
        print(f"  {n:6s} 첫째 마디 핀 {np.round(piv, 1)}  펴기 손끝 {np.round(p_open, 1)} (핀에서 {L:.0f} mm)  85° 손끝 {np.round(p_close, 1)}")
    T = tips[3]
    for f, n in enumerate(NAMES[:3]):
        P = tips[f]
        d0 = np.linalg.norm(P[:, j0][:, None, :] - T[:, j0][None, :, :], axis=-1)   # 벌림 0
        i, k = np.unravel_index(np.argmin(d0), d0.shape)
        dall = np.linalg.norm(P.reshape(-1, 1, 3) - T.reshape(1, -1, 3), axis=-1)
        a, b = np.unravel_index(np.argmin(dall), dall.shape)
        fa, aa = np.unravel_index(a, P.shape[:2])
        fb, ab = np.unravel_index(b, T.shape[:2])
        print(f"  엄지-{n:6s} 최소 간격: 벌림 0 → {d0.min():.1f} mm (손가락 {flex[i]:.0f}°, 엄지 {flex[k]:.0f}°)"
              f" · 벌림 ±{abd[-1]:.0f} → {dall.min():.1f} mm (손가락 {flex[fa]:.0f}°/{abd[aa]:+.0f}°, 엄지 {flex[fb]:.0f}°/{abd[ab]:+.0f}°)")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--info", action="store_true")
    args = ap.parse_args()
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    tb = load() if args.info else build()
    info(tb)
