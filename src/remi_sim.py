"""가상 REMI — MuJoCo 속 AmazingHand. 실물 서보에 보내는 각도를 그대로 받아서 움직인다.

실물 서보 컨트롤러(rustypot)와 같은 이름의 함수를 둔다:
  ping · write_torque_enable · write_goal_speed · write_goal_position(ID, rad) · read_present_position(ID)
→ 실물에 보내던 명령을 그대로 넣으면 같은 자세가 나온다 (서보 ID 1~8 = 검지·중지·약지·엄지 × 모터1·2).
  부호도 실물과 같음: (+85°, −85°) 쥐기 · (−30°, +30°) 펴기 · 두 서보 같은 쪽 = 옆으로 벌림. 11/7 시뮬로 확인.
  끝마디는 실물처럼 링크로 이어져 따라 굽는다.

단독 실행 (웹캠 없이 손만 움직여 보기):
  python src/remi_sim.py
  키: 1~4 = 손가락 고르기 · W/S = 굽힘 ± · E/D = 벌림 ± · O = 전부 펴기 · C = 전부 쥐기 · A/F = 화면 돌리기 · Q = 종료

모델: sim/AH_Right/mjcf (제작사 pollen-robotics/AmazingHand, Apache-2.0 — sim/LICENSE-AmazingHand)
"""
import os
from pathlib import Path

import cv2
import numpy as np
import mujoco

SCENE = Path(__file__).resolve().parents[1] / "sim" / "AH_Right" / "mjcf" / "remi_scene.xml"
NAMES = {1: "finger1_motor1", 2: "finger1_motor2", 3: "finger2_motor1", 4: "finger2_motor2",
         5: "finger3_motor1", 6: "finger3_motor2", 7: "finger4_motor1", 8: "finger4_motor2"}


class SimRemi:
    def __init__(self, size=480):
        if not SCENE.exists():
            raise SystemExit(f"가상 REMI 모델이 없어요: {SCENE} → git pull")
        cwd = os.getcwd()
        try:
            os.chdir(SCENE.parent)              # 폴더 경로에 한글이 있어도 MuJoCo가 파일을 열 수 있게
            self.m = mujoco.MjModel.from_xml_path(SCENE.name)
        finally:
            os.chdir(cwd)
        self.d = mujoco.MjData(self.m)
        mujoco.mj_resetDataKeyframe(self.m, self.d, 0)
        self.act = {sid: mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for sid, n in NAMES.items()}
        self.jnt = {sid: self.m.joint(n).qposadr[0] for sid, n in NAMES.items()}
        self.r = mujoco.Renderer(self.m, size, size)
        self.r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0       # 그림자·반사 끄기 → 화면 그리기 약 5배 빨라짐
        self.r.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = 0
        self.cam = mujoco.MjvCamera()
        self.cam.lookat[:] = [0.035, 0.0, 0.11]
        self.cam.distance = 0.36
        self.cam.azimuth = 180.0
        self.cam.elevation = -12.0
        for sid in NAMES:
            self.write_goal_position(sid, np.deg2rad(-30.0 if sid % 2 else 30.0))   # 펴진 손으로 시작
        self.step(1.0)

    # ── 실물 컨트롤러와 같은 이름 ──
    def ping(self, sid):
        return sid in NAMES

    def write_torque_enable(self, sid, on):
        pass

    def write_goal_speed(self, sid, speed):
        pass

    def write_goal_position(self, sid, rad):
        lo, hi = self.m.actuator_ctrlrange[self.act[sid]]
        self.d.ctrl[self.act[sid]] = float(np.clip(rad, lo, hi))

    def read_present_position(self, sid):
        return [float(self.d.qpos[self.jnt[sid]])]

    # ── 시뮬 전용 ──
    def step(self, seconds):
        """실제로 흐른 시간만큼 물리 계산 (최대 0.1초)"""
        n = max(1, int(min(seconds, 0.1) / self.m.opt.timestep))
        for _ in range(n):
            mujoco.mj_step(self.m, self.d)

    def render(self, label="virtual REMI", mirror=True):
        """손바닥 쪽에서 본 모습. mirror=True 면 웹캠 거울 화면과 좌우를 맞춤 (화면 왼쪽 손가락 = 내 화면 왼쪽 손가락)"""
        self.r.update_scene(self.d, camera=self.cam)
        img = cv2.cvtColor(self.r.render(), cv2.COLOR_RGB2BGR)
        if mirror:
            img = np.ascontiguousarray(cv2.flip(img, 1))
        cv2.putText(img, label, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (40, 40, 40), 2, cv2.LINE_AA)
        return img

    def rotate(self, deg):
        self.cam.azimuth = (self.cam.azimuth + deg) % 360


def main():
    """웹캠 없이 키보드로 손가락을 움직여 보는 단독 모드"""
    import time
    sim = SimRemi(560)
    pairs = {1: (1, 2), 2: (3, 4), 3: (5, 6), 4: (7, 8)}
    names = {1: "Index", 2: "Middle", 3: "Ring", 4: "Thumb"}
    bend = {k: -30.0 for k in pairs}
    side = {k: 0.0 for k in pairs}
    cur = 1
    last = time.monotonic()
    while True:
        for k, (m1, m2) in pairs.items():
            sim.write_goal_position(m1, np.deg2rad(bend[k] + side[k]))
            sim.write_goal_position(m2, np.deg2rad(-bend[k] + side[k]))
        now = time.monotonic()
        sim.step(now - last)
        last = now
        a1 = np.rad2deg(sim.read_present_position(pairs[cur][0])[0])
        a2 = np.rad2deg(sim.read_present_position(pairs[cur][1])[0])
        img = sim.render(f"{names[cur]}  bend {bend[cur]:+.0f}  side {side[cur]:+.0f}   ID{pairs[cur][0]} {a1:+.0f} / ID{pairs[cur][1]} {a2:+.0f}")
        cv2.putText(img, "1-4 finger  W/S bend  E/D side  O open  C close  A/F rotate  Q quit", (12, img.shape[0] - 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (40, 40, 40), 1, cv2.LINE_AA)
        cv2.imshow("virtual REMI", img)
        k = cv2.waitKey(15) & 0xFF
        if k in (ord("q"), 27):
            break
        if ord("1") <= k <= ord("4"):
            cur = k - ord("0")
        elif k == ord("w"):
            bend[cur] = min(90.0, bend[cur] + 10)
        elif k == ord("s"):
            bend[cur] = max(-30.0, bend[cur] - 10)
        elif k == ord("e"):
            side[cur] = min(40.0, side[cur] + 10)
        elif k == ord("d"):
            side[cur] = max(-40.0, side[cur] - 10)
        elif k == ord("o"):
            bend.update({i: -30.0 for i in bend}); side.update({i: 0.0 for i in side})
        elif k == ord("c"):
            bend.update({i: 85.0 for i in bend}); side.update({i: 0.0 for i in side})
        elif k == ord("a"):
            sim.rotate(-15)
        elif k == ord("f"):
            sim.rotate(15)
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
