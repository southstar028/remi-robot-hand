"""리타게팅 A안 — 웹캠 손 21점 → 손가락 굽힘 → REMI 서보 8개 각도 (11/7 회의)

실행 (레포 폴더, 가상환경 켠 상태):
  python src/retarget_angle.py                           숫자만: 로봇 없이 화면에 서보 각도만 표시
  python src/retarget_angle.py --sim                     가상 REMI: 웹캠 옆에 MuJoCo 3D 손이 같이 움직임 (pip install mujoco)
  python src/retarget_angle.py --robot --fingers Index   실물, 검지만 (처음엔 꼭 이걸로)
  python src/retarget_angle.py --robot                   실물, 손가락 4개
  --cam 1 = 외장 웹캠 · --port COM5 = 로봇 포트(안 쓰면 환경변수 REMI_PORT → servo_bus.py 기본값)

키:
  O = 손 쫙 편 상태 기억 · F = 주먹 쥔 상태 기억  (사람마다 손이 달라서 처음에 한 번씩)
      누르고 3초 뒤에 기억 → 그동안 오른손을 카메라 앞에 (손이 화면에 잡혀 있어야 함)
  키는 창을 한 번 클릭한 뒤. 한글 입력·Caps Lock 이어도 됨. 결과는 창 안 노란 글씨로 보임
  R = 기록 시작/끝 → src/logs/*.csv (사람 굽힘과 로봇 명령, 1차 측정용)
  A / D = 가상 REMI 화면 돌리기 (--sim 일 때)
  Q / ESC = 종료 (실물이면 손 펴고 토크 OFF)

계산 순서 (A안):
  1) MediaPipe 실제 크기 좌표(m) 21점
  2) 손가락마다 마디 각도를 더해 굽힘(°) — 검지 = 5·6·7번 마디, 엄지 = 2·3번 마디
  3) 보정값으로 0~1 비율로 바꿈 (편 손 = 0, 주먹 = 1), 몇 프레임 평균으로 떨림 줄이기
  4) 비율 → 로봇 굽힘 각도 (−30° 펴기 ~ 85° 쥐기, 엄지는 65°까지)
  5) 서보 2개: 모터1 = 영점 + 굽힘 + 벌림, 모터2 = 영점 − 굽힘 + 벌림 (벌림은 아직 0)

실물 안전:
  - 움직이는 범위는 손가락마다 −30°(펴기) ~ 85°(쥐기). 벌림(옆으로)은 안 움직임
  - 손을 놓치면 마지막 자세 유지. 단 75° 넘게 쥔 시간이 모두 8초가 되면 (손을 놓쳐도) 그 손가락을 펴고,
    쥔 만큼 식힌 뒤 사람이 손을 펴야 다시 따라감
  - O·F 보정이 거꾸로 들어오면(O를 주먹으로 누름 등) 그 손가락 값은 무시
  - 분리할 땐 전원 케이블 먼저, 그다음 USB

카메라: 구글 미트·줌 등이 카메라를 쓰고 있으면 화면이 까맣고 아주 느려짐(키도 안 먹음) → 그쪽 카메라를 끄고 실행
"""
import argparse
import csv
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import mediapipe as mp
from mediapipe.tasks.python import BaseOptions, vision

HERE = Path(__file__).resolve().parent
MODEL = HERE / "hand_landmarker.task"
CONN = [(c.start, c.end) for c in vision.HandLandmarksConnections.HAND_CONNECTIONS]

# 손가락별로 굽힘을 잴 마디: (앞 점, 마디 점, 뒤 점)
JOINTS = {
    "Index":  [(0, 5, 6), (5, 6, 7), (6, 7, 8)],
    "Middle": [(0, 9, 10), (9, 10, 11), (10, 11, 12)],
    "Ring":   [(0, 13, 14), (13, 14, 15), (14, 15, 16)],
    "Thumb":  [(1, 2, 3), (2, 3, 4)],
}
# 보정 전 기본값(°): 편 손 / 주먹 — 11/5 포스터 사진 5장으로 잰 값. O·F 키로 내 손 값으로 바꾸기
OPEN_DEG = {"Index": 50.0, "Middle": 45.0, "Ring": 30.0, "Thumb": 15.0}
FIST_DEG = {"Index": 230.0, "Middle": 260.0, "Ring": 250.0, "Thumb": 60.0}

ROBOT_OPEN, ROBOT_CLOSE = -30.0, 85.0   # 로봇 굽힘 각도 범위(°) — pose.py와 같은 부호(+ 쥐기)
# 손가락별 최대 쥐기(°). 엄지는 덜 쥠: 사람 엄지는 움직이는 폭이 좁게 잡혀서 조금만 굽혀도 꽉 쥐게 되고,
# 꽉 쥐면 다른 손가락에 눌려 과열되기 쉬움 (11/7 실물 시험에서 엄지 과열 방지가 두 번 작동)
CLOSE_MAX = {"Index": ROBOT_CLOSE, "Middle": ROBOT_CLOSE, "Ring": ROBOT_CLOSE, "Thumb": 65.0}
SMOOTH = 0.35          # 0~1, 작을수록 부드럽지만 늦게 따라옴
SEND_EVERY = 0.05      # 실물에 명령 보내는 간격(초) = 초당 20번
COUNTDOWN = 3.0        # O·F 누르고 기억하기까지 기다리는 시간(초)
HOT_DEG, HOT_SEC = 75.0, 8.0   # 75° 넘게 쥔 누적 시간이 8초면 펴기. 75°까지는 손바닥에 안 눌림(poster_pose.py 기준), 엄지(최대 65°)는 해당 없음
MIN_SPAN = {"Index": 60.0, "Middle": 60.0, "Ring": 60.0, "Thumb": 25.0}   # 보정 시 주먹 - 편 손 최소 차이(°)


def joint_angle(p, a, b, c):
    """b 마디에서 a-b-c가 꺾인 각도. 쭉 펴면 0°, 굽힐수록 커짐"""
    v1 = np.array([p[a].x - p[b].x, p[a].y - p[b].y, p[a].z - p[b].z])
    v2 = np.array([p[c].x - p[b].x, p[c].y - p[b].y, p[c].z - p[b].z])
    cos = np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2) + 1e-9)
    return 180.0 - np.degrees(np.arccos(np.clip(cos, -1.0, 1.0)))


def finger_bends(world):
    """21점(실제 크기 좌표) → {손가락: 마디 각도 합(°)}"""
    return {f: sum(joint_angle(world, *j) for j in js) for f, js in JOINTS.items()}


def to_ratio(f, bend):
    """사람 굽힘(°) → 0(편 손)~1(주먹)"""
    span = FIST_DEG[f] - OPEN_DEG[f]
    if abs(span) < 1e-6:
        return 0.0
    return float(np.clip((bend - OPEN_DEG[f]) / span, 0.0, 1.0))


def robot_bend(ratio, f=None):
    top = CLOSE_MAX.get(f, ROBOT_CLOSE)
    return ROBOT_OPEN + ratio * (top - ROBOT_OPEN)


def servo_deg(f, bend, side=0.0, offset=None):
    """로봇 굽힘·벌림(°) → (모터1°, 모터2°). 영점 보정값 포함"""
    offset = offset or {}
    m1, m2 = FINGERS_IDS[f]
    return offset.get(m1, 0.0) + bend + side, offset.get(m2, 0.0) - bend + side


# 실물이 없어도 화면에 서보 번호를 보여 주려고 같은 배치를 둔다 (servo_bus.py FINGERS와 같아야 함)
FINGERS_IDS = {"Index": (1, 2), "Middle": (3, 4), "Ring": (5, 6), "Thumb": (7, 8)}


class Robot:
    """실물 REMI. hardware/bringup/servo_bus.py 설정(포트·영점)을 그대로 쓴다"""

    def __init__(self, fingers, port=None):
        root = HERE.parent
        for p in (root / "hardware" / "bringup", root / "bringup"):
            if p.exists():
                sys.path.insert(0, str(p))
        import servo_bus
        if port:
            servo_bus.PORT = port
        if servo_bus.FINGERS != FINGERS_IDS:
            sys.exit(f"servo_bus.py FINGERS {servo_bus.FINGERS} 와 이 파일 FINGERS_IDS 가 달라요 — 맞추고 다시")
        self.offset = servo_bus.OFFSET_DEG
        self.c = servo_bus.connect()
        self.ids = [sid for f in fingers for sid in FINGERS_IDS[f]]
        missing = [sid for sid in self.ids if not self.c.ping(sid)]
        if missing:
            sys.exit(f"ID {missing} 응답 없음 — 전원 어댑터·허브 연결 확인 → python hardware/bringup/scan_servos.py")
        for sid in self.ids:
            try:                                  # 11/27: 켤 때 지금 자리를 목표로 (지난번 목표로 확 움직이지 않게)
                p = self.c.read_present_position(sid)
                self.c.write_goal_position(sid, p[0] if isinstance(p, (list, tuple)) else p)
            except Exception:
                pass
            self.c.write_torque_enable(sid, 1)
            self.c.write_goal_speed(sid, 6)
        self.fingers = fingers

    def send(self, bends, sides=None):
        """sides = 손가락별 벌림(°). A안·B안은 없음(0) · C안(teleop.py --with-c)만 씀"""
        for f in self.fingers:
            a1, a2 = servo_deg(f, bends[f], (sides or {}).get(f, 0.0), self.offset)
            m1, m2 = FINGERS_IDS[f]
            self.c.write_goal_position(m1, np.deg2rad(a1))
            self.c.write_goal_position(m2, np.deg2rad(a2))

    def close(self):
        """손 펴기 → 토크 끄기. 서보 하나가 오류 나도 나머지는 끝까지 끈다"""
        def tryw(fn, sid, v):
            try:
                fn(sid, v)
            except Exception as e:
                print(f"ID {sid}: {e}")
        try:
            for f in self.fingers:
                for sid, a in zip(FINGERS_IDS[f], servo_deg(f, ROBOT_OPEN, 0.0, self.offset)):
                    tryw(self.c.write_goal_position, sid, np.deg2rad(a))
            time.sleep(1.0)
        finally:
            for sid in self.ids:
                tryw(self.c.write_torque_enable, sid, 2)
            print("손 펴기 · 토크 OFF")


HANGUL_KEYS = {"ㅐ": "o", "ㄹ": "f", "ㅂ": "q", "ㄱ": "r", "ㅁ": "a", "ㅇ": "d"}


def read_key():
    """눌린 키를 소문자 한 글자로. 한글 입력·Caps Lock 상태여도 같은 키로 받는다"""
    k = cv2.waitKeyEx(1)
    if k < 0:
        return ""
    if k == 27:
        return "esc"
    try:
        ch = chr(k)
    except ValueError:
        return ""
    return HANGUL_KEYS.get(ch, ch.lower() if k < 0x110000 else "")


def draw_hand(frame, hand):
    h, w = frame.shape[:2]
    pts = [(int(q.x * w), int(q.y * h)) for q in hand]
    for a, b in CONN:
        cv2.line(frame, pts[a], pts[b], (255, 255, 255), 2, cv2.LINE_AA)
    for x, y in pts:
        cv2.circle(frame, (x, y), 4, (77, 122, 31), -1, cv2.LINE_AA)


def text(img, s, xy, scale=0.6, color=(255, 255, 255)):
    """글자 한 줄. 11/27: 뒤를 어둡게 깔고 한 번만 그림 (전엔 굵은 검정 테두리와 가는 글자의 간격이 달라 글자가 두 겹으로 밀려 보였음)"""
    k = max(1.0, img.shape[1] / 640)          # 화면이 커도 글자가 같은 비율로 보이게
    xy = (int(xy[0] * k), int(xy[1] * k))
    if not s:
        return
    th_ = max(1, int(round(1.3 * k)))
    (tw, th), base = cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, scale * k, th_)
    pad = int(4 * k)
    x0, y0 = max(0, xy[0] - pad), max(0, xy[1] - th - pad)
    x1, y1 = min(img.shape[1], xy[0] + tw + pad), min(img.shape[0], xy[1] + base + pad)
    if x1 > x0 and y1 > y0:
        img[y0:y1, x0:x1] = (img[y0:y1, x0:x1] * 0.35).astype(img.dtype)
    cv2.putText(img, s, xy, cv2.FONT_HERSHEY_SIMPLEX, scale * k, color, th_, cv2.LINE_AA)


def draw_panel(frame, human, ratio, cmd, fingers, status):
    """가상 REMI: 손가락마다 사람 굽힘 · 비율 막대 · 서보 2개 각도"""
    x0, y0 = 15, 70
    for i, f in enumerate(JOINTS):
        y = y0 + i * 55
        on = f in fingers
        col = (255, 255, 255) if on else (140, 140, 140)
        if human.get(f) is None:
            text(frame, f"{f:6s}  -", (x0, y), color=col)
            continue
        a1, a2 = servo_deg(f, cmd[f])
        m1, m2 = FINGERS_IDS[f]
        text(frame, f"{f}  human {human[f]:.0f}  ->  robot {cmd[f]:+.0f}   "
                    f"ID{m1} {a1:+.0f} / ID{m2} {a2:+.0f}", (x0, y), 0.5, col)
        k = max(1.0, frame.shape[1] / 640)
        bx, by = int(x0 * k), int((y + 10) * k)
        cv2.rectangle(frame, (bx, by), (bx + int(200 * k), by + int(12 * k)), (60, 60, 60), -1)
        cv2.rectangle(frame, (bx, by), (bx + int(200 * k * ratio[f]), by + int(12 * k)), (77, 160, 31), -1)
    text(frame, status, (15, 35), 0.65)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", action="store_true", help="실물 REMI에 명령 보내기")
    ap.add_argument("--sim", action="store_true", help="가상 REMI(MuJoCo 3D 손)를 웹캠 옆에 띄우기")
    ap.add_argument("--fingers", default="Index,Middle,Ring,Thumb", help="움직일 손가락 (예: Index)")
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--port", default=None)
    args = ap.parse_args()
    fingers = [f.strip().capitalize() for f in args.fingers.split(",")]
    bad = [f for f in fingers if f not in JOINTS]
    if bad:
        sys.exit(f"손가락 이름 오류 {bad} — Index, Middle, Ring, Thumb 중에서")
    if not MODEL.exists():
        sys.exit(f"모델 파일이 없어요: {MODEL} → README의 다운로드 명령 먼저")

    try:
        sys.stdout.reconfigure(errors="replace")   # 콘솔 글자 문제로 멈추지 않게
    except Exception:
        pass
    sim = None
    if args.sim:
        from remi_sim import SimRemi      # 같은 tracking 폴더. mujoco 는 --sim 일 때만 필요
        sim = SimRemi()
    cap = cv2.VideoCapture(args.cam, cv2.CAP_DSHOW) if sys.platform == "win32" else cv2.VideoCapture(args.cam)
    if not cap.isOpened():
        sys.exit(f"카메라 {args.cam}번을 못 열었어요 → --cam 1")
    opts = vision.HandLandmarkerOptions(base_options=BaseOptions(model_asset_buffer=MODEL.read_bytes()),   # 한글 경로여도 열리게
                                        running_mode=vision.RunningMode.VIDEO, num_hands=1)
    # 실물은 맨 마지막에 연결 → 카메라·가상 손이 실패해도 토크가 켜진 채 끝나지 않음
    robot = Robot(fingers, args.port) if args.robot else None

    ratio = {f: 0.0 for f in JOINTS}
    cmd = {f: ROBOT_OPEN for f in JOINTS}
    human = {}
    heat = {f: 0.0 for f in JOINTS}      # 60° 넘게 쥔 누적 시간(초): 쥐면 늘고 펴면 줄어듦
    cooling = {f: False for f in JOINTS}
    calibrated = set()
    last_send, log, log_file = 0.0, None, None
    last_frame = time.monotonic()
    bad_cam, warned = 0, False           # 카메라가 까맣거나 아주 느리면 (다른 프로그램이 쓰는 중) 경고
    note = "click this window, then O = open hand / F = fist"   # 화면에 보여 줄 최근 키 결과
    pending = None                       # (o 또는 f, 기억할 시각) — 3초 카운트다운
    t0 = time.monotonic()
    print("O = 편 손 기억 · F = 주먹 기억 · R = 기록 · Q = 종료")
    try:
        with vision.HandLandmarker.create_from_options(opts) as det:
            while True:
                ok, frame = cap.read()
                if not ok:
                    break
                frame = cv2.flip(frame, 1)   # 거울 모드
                now = time.monotonic()
                raw_dt = now - last_frame
                dt = min(raw_dt, 0.2)
                last_frame = now
                bad_cam = bad_cam + 1 if (frame.mean() < 3 or raw_dt > 0.5) else 0
                if bad_cam >= 5 and not warned:
                    print("카메라 화면이 안 들어와요. 구글 미트·줌·카톡 등에서 카메라를 끄고 다시 실행하세요 (화면 공유는 괜찮아요)")
                    warned = True
                rgb = np.ascontiguousarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
                res = det.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), int((now - t0) * 1000))

                if res.hand_world_landmarks:
                    draw_hand(frame, res.hand_landmarks[0])
                    human = finger_bends(res.hand_world_landmarks[0])
                    for f in JOINTS:
                        ratio[f] = (1 - SMOOTH) * ratio[f] + SMOOTH * to_ratio(f, human[f])
                        cmd[f] = robot_bend(ratio[f], f)
                else:
                    human = {}                   # 손을 놓치면 cmd 는 마지막 값 유지

                # 과열 방지 — 손을 놓쳐도 매 프레임 잰다
                for f in JOINTS:
                    if cooling[f]:
                        cmd[f] = ROBOT_OPEN
                        heat[f] = max(0.0, heat[f] - dt)
                        if heat[f] == 0.0 and human and ratio[f] < 0.3:   # 쥔 만큼 식었고 사람이 손을 폈으면 다시 따라감
                            cooling[f] = False
                    else:
                        heat[f] = heat[f] + dt if cmd[f] > HOT_DEG else max(0.0, heat[f] - dt)
                        if heat[f] > HOT_SEC:
                            cooling[f] = True
                            cmd[f] = ROBOT_OPEN
                            print(f"{f}: 세게 쥔 시간이 {HOT_SEC:.0f}초라 펴요. 식은 뒤 손을 한 번 펴면 다시 따라가요")
                if log and human:
                    log.writerow([f"{now - t0:.3f}"] + [f"{v:.1f}" for f in JOINTS for v in (human[f], ratio[f], cmd[f])])

                if robot and now - last_send >= SEND_EVERY:
                    robot.send(cmd)
                    last_send = now

                mode = "ROBOT" if robot else ("SIM" if sim else "NUMBERS")
                cal = "calibrated" if calibrated == {"open", "fist"} else "press O (open) / F (fist)"
                rec = "  REC" if log else ""
                draw_panel(frame, human, ratio, cmd, fingers, f"{mode} [{','.join(fingers)}]  {cal}{rec}  Q: quit")
                if bad_cam >= 5:
                    text(frame, "NO CAMERA IMAGE - turn off camera in Meet/Zoom/Kakao", (15, 300), 0.6, (60, 60, 255))
                text(frame, note, (15, 290 if bad_cam < 5 else 325), 0.5, (120, 255, 255))
                resting = [f for f in fingers if cooling[f]]
                if resting:
                    text(frame, f"{', '.join(resting)} resting (gripped 8 s) - open your hand to resume", (15, 315 if bad_cam < 5 else 350), 0.5, (60, 60, 255))
                if sim:
                    # 실물과 같은 명령을 가상 손에 — 고른 손가락만 따라가고 나머지는 편 채로
                    for f in JOINTS:
                        a1, a2 = servo_deg(f, cmd[f] if f in fingers else ROBOT_OPEN)
                        m1, m2 = FINGERS_IDS[f]
                        sim.write_goal_position(m1, np.deg2rad(a1))
                        sim.write_goal_position(m2, np.deg2rad(a2))
                    sim.step(dt)
                    view = sim.render()
                    h = frame.shape[0]
                    frame = np.hstack([frame, cv2.resize(view, (h, h))])
                cv2.imshow("REMI retarget A", frame)

                k = read_key()
                if k in ("q", "esc"):
                    break
                if sim and k in ("a", "d"):
                    sim.rotate(-15 if k == "a" else 15)
                if k in ("o", "f"):
                    pending = (k, now + COUNTDOWN)   # 3초 뒤에 기억 → 키 누른 손을 카메라 앞으로 가져올 시간
                if pending:
                    left = pending[1] - now
                    if left > 0:
                        note = f"{'OPEN hand' if pending[0] == 'o' else 'FIST'} in {int(left) + 1}... show your RIGHT hand to the camera"
                    else:
                        is_open, pending = pending[0] == "o", None
                        if not human:
                            note = f"{'OPEN' if is_open else 'FIST'}: no hand in view - press again and show your hand"
                            print("손이 화면에 안 잡혀서 기억 못 했어요. 다시 누르고 손을 보여 주세요")
                        else:
                            table, other = (OPEN_DEG, FIST_DEG) if is_open else (FIST_DEG, OPEN_DEG)
                            good, bad = [], []
                            for f, v in human.items():   # 주먹 - 편 손 이 충분히 커야 저장 (거꾸로 누르면 무시)
                                span = (other[f] - v) if is_open else (v - other[f])
                                (good if span >= MIN_SPAN[f] else bad).append(f)
                            for f in good:
                                table[f] = human[f]
                            if good:
                                calibrated.add("open" if is_open else "fist")
                            print(("편 손" if is_open else "주먹"), "기억:", {f: round(human[f]) for f in good},
                                  ("| 무시(손 모양 확인. 편 손은 O, 주먹은 F): " + ", ".join(bad)) if bad else "")
                            note = (f"{'OPEN' if is_open else 'FIST'} saved: {', '.join(good) or '-'}"
                                    + (f"   ignored: {', '.join(bad)} (check hand shape)" if bad else ""))
                if k == "r":
                    if log:
                        log_file.close()
                        log = None
                        print("기록 끝")
                        note = "REC stopped"
                    else:
                        (HERE / "logs").mkdir(exist_ok=True)
                        path = HERE / "logs" / f"retarget_angle_{datetime.now():%m%d_%H%M%S}.csv"
                        log_file = open(path, "w", newline="", encoding="utf-8")
                        log = csv.writer(log_file)
                        log.writerow(["t"] + [f"{f}_{c}" for f in JOINTS for c in ("human_deg", "ratio", "robot_deg")])
                        print(f"기록 시작: {path}")
                        note = f"REC -> {path.name}"
    finally:
        if log_file:
            log_file.close()
        if robot:
            robot.close()
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
