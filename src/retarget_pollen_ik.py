"""C안 = 제작사(Pollen Robotics) 공식 웹캠 데모 방식 — A안·B안과 같은 손동작으로 계산해 비교한다 (11/13)

compare_retargeting.py 가 teleop.py 기록을 다시 돌려 C안을 계산할 때 쓴다 (따로 실행하는 파일 아님).
필요: pip install mink quadprog — 없으면 비교표에서 C안만 빠진다.

원본 (pollen-robotics/AmazingHand, Apache-2.0):
  Demo/HandTracking/HandTracking/main.py          웹캠 손 → 손가락마다 손끝 벡터
  Demo/AHSimulation/AHSimulation/mj_mink_right.py  손끝 목표 → mink IK → 모터 각도
  Demo/AHControl/src/main.rs                       모터 각도 + 영점 보정값 → 서보
코드는 새로 썼고, 계산 순서와 숫자는 원본과 같게 맞췄다:
  1) 손가락마다 손끝 − 뿌리 벡터 (MediaPipe 실제 크기 좌표, m). 엄지는 손끝(4) − 엄지 MCP(2)
  2) 손바닥 회전: 화면 좌표(0~1)의 손목(0)·중지 뿌리(9)·새끼 뿌리(17)로 축을 만들고 R = [x, −y, z]
     (원본 주석 "-y because of mirror?"). 원본은 거울로 뒤집은 화면에서 손을 찾는다 → 여기서는 A·B와
     같은 인식 결과를 좌우로 뒤집어 넣는다 (같은 입력으로 비교 · 인식을 두 번 안 하려고)
  3) 손끝 목표 = 벡터 × 1.5 + 손가락마다 고정 위치 (원본 write_mocap_pos 숫자 그대로)
  4) mink IK 한 걸음 = 고리 조건 cost 1000 · 처음 자세(zero) 유지 0.01 · 손끝 4개 위치 cost 1 (방향 0, lm_damping 1)
     · quadprog · damping 1e-5 · 관절 범위 지킴(mink 기본값). 원본은 2 ms마다 한 걸음 → 여기서도 (지난 시간 ÷ 2 ms)걸음
  5) 모터 각도 = IK 결과의 motor1·motor2 관절값. 굽힘 = (모터1 − 모터2)/2, 벌림 = (모터1 + 모터2)/2
원본과 다른 점 (비교 조건을 A·B와 맞추느라):
  - 손 인식: 원본은 옛 mp.solutions.hands(lite 모델, 0.10.14~15) · 여기선 A·B와 같은 Tasks API 결과
  - 오른손만 (원본은 왼손도), 손 종류 점수 0.8 거르기 없음, 카메라 주기 (원본 20 Hz · 여기선 카메라 속도)
  - mink 1.4.0 (원본은 0.0.11 이상이면 됨)
⚠️ 원본에는 각도 제한·과열 방지가 없다 (모델 관절 범위만 지킴) → 기본은 기록으로 계산만 한다.
   teleop.py --with-c 를 붙이면 M 키로 실물·가상에 원본 그대로 보낸다 (비교 영상용, 11/13 결정)
"""
import os
import time
from pathlib import Path

import numpy as np

SCENE = Path(__file__).resolve().parents[1] / "sim" / "AH_Right" / "mjcf" / "remi_scene.xml"   # robot.xml + zero 자세
NAMES = ("Index", "Middle", "Ring", "Thumb")       # 모델 tip1~4 · finger1~4
CHAIN = {"Index": (5, 8), "Middle": (9, 12), "Ring": (13, 16), "Thumb": (2, 4)}   # (뿌리, 손끝) MediaPipe 번호
SCALE = 1.5
OFFSET = {"Index": (-0.025, 0.022, 0.098), "Middle": (-0.025, -0.009, 0.092),
          "Ring": (-0.025, -0.040, 0.082), "Thumb": (0.024, 0.019, 0.017)}           # m, 원본 그대로
STEP_SEC = 0.002     # 원본 IK 주기
MAX_STEPS = 25       # 한 프레임에 IK 최대 걸음 (카메라가 잠깐 멈춰도 계산이 밀리지 않게)


def _arr(lms):
    if isinstance(lms, np.ndarray):
        return lms.astype(float).copy()
    return np.array([[q.x, q.y, q.z] for q in lms], dtype=float)


def official_vectors(world, norm):
    """원래 카메라 화면의 인식 결과(실제 크기 21점, 화면 좌표 21점) → 원본이 만드는 손끝 벡터 {손가락: (3,) m}"""
    W, N = _arr(world), _arr(norm)
    W[:, 0] *= -1.0                    # 거울 화면이면 실제 크기 좌표 x가 반대
    N[:, 0] = 1.0 - N[:, 0]            # 거울 화면이면 화면 좌표 x → 1 − x
    z = N[9] - N[0]
    z /= np.linalg.norm(z) + 1e-12
    x = np.cross(N[17] - N[0], z)      # 원본의 오른손('Right') 경우
    x /= np.linalg.norm(x) + 1e-12
    y = np.cross(z, x)
    R = np.array([x, -y, z])
    return {f: R @ (W[t] - W[r]) for f, (r, t) in CHAIN.items()}


def official_targets(vec):
    """손끝 벡터 → 로봇 손끝 목표 (m, 로봇 손바닥 좌표)"""
    return {f: SCALE * vec[f] + np.array(OFFSET[f]) for f in NAMES}


class OfficialIK:
    """원본 mj_mink_right.py 의 IK 를 그대로. update() 한 번 = 지난 시간만큼 IK 걸음"""

    def __init__(self):
        import mujoco
        import mink
        self.mink = mink
        cwd = os.getcwd()
        try:
            os.chdir(SCENE.parent)                     # 폴더 경로에 한글이 있어도 열리게
            m = mujoco.MjModel.from_xml_path(SCENE.name)
        finally:
            os.chdir(cwd)
        self.cfg = mink.Configuration(m)
        self.posture = mink.PostureTask(m, cost=1e-2)
        self.tip = {f: mink.FrameTask(frame_name=f"tip{i + 1}", frame_type="site", position_cost=1.0,
                                      orientation_cost=0.0, lm_damping=1.0) for i, f in enumerate(NAMES)}
        self.tasks = [mink.EqualityConstraintTask(m, cost=1000.0), self.posture, *self.tip.values()]
        self.cfg.update_from_keyframe("zero")
        self.posture.set_target_from_configuration(self.cfg)
        for i, f in enumerate(NAMES):                  # 원본: 목표 공을 지금 손끝 위치에 두고 시작
            self.tip[f].set_target(self.cfg.get_transform_frame_to_world(f"tip{i + 1}", "site"))
        self.qadr = {f: (m.jnt_qposadr[m.joint(f"finger{i + 1}_motor1").id],
                         m.jnt_qposadr[m.joint(f"finger{i + 1}_motor2").id]) for i, f in enumerate(NAMES)}
        self.tgt = {f: None for f in NAMES}
        self.ms, self.steps = 0.0, 0

    def update(self, vec, steps):
        mink = self.mink
        t = time.perf_counter()
        self.tgt = official_targets(vec)
        for f in NAMES:
            self.tip[f].set_target(mink.SE3.from_translation(self.tgt[f]))
        for _ in range(steps):
            vel = mink.solve_ik(self.cfg, self.tasks, 1e-3, "quadprog", 1e-5)   # 원본: RateLimiter 1000 Hz → dt 1 ms
            self.cfg.integrate_inplace(vel, 1e-3)
        self.ms, self.steps = (time.perf_counter() - t) * 1000.0, steps
        return self.angles()

    def angles(self):
        """→ {손가락: (굽힘°, 벌림°)}  (모터1 = 굽힘 + 벌림, 모터2 = −굽힘 + 벌림)"""
        q = self.cfg.q
        out = {}
        for f, (a1, a2) in self.qadr.items():
            m1, m2 = np.degrees(q[a1]), np.degrees(q[a2])
            out[f] = (float(m1 - m2) / 2.0, float(m1 + m2) / 2.0)
        return out

    def tips_mm(self):
        """IK 자세의 손끝 위치 (mm). 고리 조건은 벌점이지만 틈이 0.001 mm 미만이라 (11/13 사진 시험) 실제로 닫힌 자세와 같다"""
        return {f: self.cfg.get_transform_frame_to_world(f"tip{i + 1}", "site").translation() * 1000.0
                for i, f in enumerate(NAMES)}


def replay(t, world_mm, norm, warmup_steps=500, max_steps=500):
    """teleop.py 기록을 다시 돌려 C안 계산. 실시간 루프에 넣으면 IK(한 걸음 약 1.2 ms × 2 ms마다)가
    카메라 루프를 절반쯤 느리게 해 A·B 기록까지 바뀌므로, 같은 인식 결과·같은 시간 간격으로 나중에 계산한다.
      t[n] 초 · world_mm[n, 21, 3] (실제 크기, mm) · norm[n, 21, 3] (화면 좌표 0~1) — 둘 다 원래 카메라 화면 기준
      warmup_steps = 첫 프레임 전에 원본이 이미 돌고 있던 시간 (500걸음 = 1초)
      max_steps = 손을 놓쳐 기록이 빈 동안에도 원본 IK 는 마지막 목표로 계속 감 → 빈 시간만큼 (최대 1초)
    → dict(flex[f][n], abd[f][n] °, tips[f][n, 3] mm, ms[n] (프레임당 IK 시간), steps[n])"""
    ik = OfficialIK()
    n = len(t)
    out = {"flex": {f: np.zeros(n) for f in NAMES}, "abd": {f: np.zeros(n) for f in NAMES},
           "tips": {f: np.zeros((n, 3)) for f in NAMES}, "ms": np.zeros(n), "steps": np.zeros(n, dtype=int)}
    for i in range(n):
        steps = warmup_steps if i == 0 else int(np.clip(round((t[i] - t[i - 1]) / STEP_SEC), 1, max_steps))
        ang = ik.update(official_vectors(world_mm[i] / 1000.0, norm[i]), steps)
        tips = ik.tips_mm()
        for f in NAMES:
            out["flex"][f][i], out["abd"][f][i] = ang[f]
            out["tips"][f][i] = tips[f]
        out["ms"][i], out["steps"][i] = ik.ms, steps
    return out
