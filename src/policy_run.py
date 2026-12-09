"""학습한 정책(ACT · Diffusion)으로 REMI 혼자 쥐기 시험 — 이 노트북 CPU 에서 (11/29)

준비 (한 번): 정책을 돌릴 파이썬에 lerobot 0.7.0 · torch(CPU) · rustypot · pyserial · 창이 되는 opencv
  pip install "lerobot[dataset,training,diffusion]==0.7.0" rustypot==1.11.0 pyserial
  pip install opencv-python==4.13.0.92     ← lerobot 이 창 없는 opencv(headless)를 깔아서, 같은 버전의 창 되는 것을 덮어씀
실행 (레포 폴더, 처음엔 반드시 --dry 로 화면만 보고):
  python src/policy_run.py --policy <체크포인트>/pretrained_model --name A --dry       로봇 없이 (서보 = 보낸 각도로 가정)
  python src/policy_run.py --policy <체크포인트>/pretrained_model --name A --robot     실물
  B·D(힘센서 정책)면 힘센서 보드도 꽂아 둠 (--fsr auto). A·C 는 힘센서를 안 씀
키 (로봇 카메라 창에서):
  1 컵 · 2 페트병 · 3 공 · 4 큐브 → 스페이스 = 시험 시작 → 사람이 시범 때와 같은 방향으로 건넴 → 2초 버티면 Y, 못 쥐면 N
  시험 중 스페이스 = 중단(안 셈) · Q / Esc = 손 천천히 펴고 끝
결과:
  --eval-csv (기본 = 최종발표 폴더 policy_eval.csv, make_final_figs.py 가 읽음): 시험 한 번 = 한 줄
     policy, object, success(1 성공 · 0 실패 · 빈칸 센서 오류), result, trial, time, duration_s, policy_path, note
  src/logs/policy_<이름>_<날짜>.csv: 0.1초마다 정책 출력 · 보낸 각도 · 서보 각도 · 힘센서

안전 (11/27 "민첩한 것보다 안전한 게 나아", 11/29 힘센서 정리):
  - 손가락 보호(finger_guard.FingerGuard)를 손가락 4개 모두 항상 거친다 (끄는 옵션 없음)
  - 기본 속도: 쥐기·펴기 초당 80° · 옆 30° (텔레옵 150° · 60° 보다 느리게) · 쥐는 쪽 명령은 실제 각도보다 12°까지만 앞섬 (텔레옵 20°)
    → 앞섬이 작을수록 서보가 덜 세게 민다 (finger_guard 설명). 켤 때·시험 시작·끝·센서 오류 때는 초당 40°
  - 시험 한 번 최대 20초, 그 뒤엔 정책을 멈추고 자세 그대로 Y/N 을 기다림
  - 힘센서 (B·D 정책일 때만): 시작 전 빈손 2초 동안 값이 50 넘거나 오르내리면 시작 안 함 → "○○ 힘센서 이상, 보드 다시 끼우기"
    쥐는 도중 2초 안에 크게(40 넘게) 오르내린 방향이 6번 바뀌면 손을 천천히 펴고 멈춤 → "센서 오류"로 기록 (실패로 안 셈)
  - 정책에 넣는 힘센서는 학습 데이터와 같은 보정 (dataset_rules.FsrFilter: 지금까지 5장 중앙값, 50 이하 0)
"""
import argparse
import csv
import datetime as dt
import math
import os
import re
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import demo_recorder as D  # noqa: E402
import dataset_rules  # noqa: E402
import finger_guard as TG  # noqa: E402

FINGERS = ("Index", "Middle", "Ring", "Thumb")
FINGER_IDS = {"Index": (1, 2), "Middle": (3, 4), "Ring": (5, 6), "Thumb": (7, 8)}   # retarget_angle.FINGERS_IDS 와 같음
ROBOT_OPEN = -30.0                                    # retarget_angle.ROBOT_OPEN (편 손)
CLOSE_MAX = {"Index": 85.0, "Middle": 85.0, "Ring": 85.0, "Thumb": 65.0}   # retarget_angle.CLOSE_MAX
SIDE_MAX = 20.0                                       # teleop.ABD_MAX
OBJ_KO = dataset_rules.OBJECTS_KO
HANDOVER = {1: "컵: 바닥 왼쪽, 손잡이 카메라 쪽", 2: "페트병: 가로, 뚜껑 오른쪽",
            3: "공: 손바닥 아래쪽, 엄지 위에 얹히게", 4: "큐브: 흰 면 카메라 쪽"}
POLICY_DT = 0.1                                       # 정책은 기록과 같은 10 Hz
SEND_DT = 0.05                                        # 로봇에 보내기·손가락 보호는 20 Hz (텔레옵과 같음)
CHECK_SEC = 2.0                                       # 시작 전 빈손 확인
SOFT_SPEED = 40.0                                     # 천천히 할 때 (finger_guard.START_SPEED)
DEFAULT_EVAL = HERE / "logs" / "policy_eval.csv"
EVAL_COLS = ["policy", "object", "success", "result", "trial", "time", "duration_s", "policy_path", "note"]


# ── 로봇 (retarget_angle.Robot 과 같은 방식. retarget_angle 는 mediapipe 를 불러서 정책 파이썬에선 못 씀) ──
class Robot:
    def __init__(self, port=None):
        for p in (HERE.parent / "hardware" / "bringup",):
            sys.path.insert(0, str(p))
        import servo_bus
        port = port or os.environ.get("REMI_PORT") or D.find_robot_port()
        if port:
            servo_bus.PORT = port
        self.port = servo_bus.PORT
        if servo_bus.FINGERS != FINGER_IDS:
            sys.exit(f"servo_bus.py FINGERS {servo_bus.FINGERS} 가 이 파일과 달라요")
        self.offset = servo_bus.OFFSET_DEG
        self.c = servo_bus.connect()
        self.ids = [sid for f in FINGERS for sid in FINGER_IDS[f]]
        missing = [sid for sid in self.ids if not self.c.ping(sid)]
        if missing:
            sys.exit(f"서보 {missing} 응답 없음 → 전원 어댑터·허브 확인 (python hardware/bringup/scan_servos.py)")
        for sid in self.ids:
            try:                                          # 켤 때 지금 자리를 목표로 (확 움직이지 않게)
                p = self.c.read_present_position(sid)
                self.c.write_goal_position(sid, p[0] if isinstance(p, (list, tuple)) else p)
            except Exception:
                pass
            self.c.write_torque_enable(sid, 1)
            self.c.write_goal_speed(sid, 6)
        print(f"로봇 연결: {servo_bus.PORT}")

    def send(self, sent):
        for f in FINGERS:
            b, s = sent[f]
            for sid, a in zip(FINGER_IDS[f], TG.to_servo(b, s, self.offset, FINGER_IDS[f])):
                self.c.write_goal_position(sid, np.deg2rad(a))

    def torque_off(self):
        for sid in self.ids:
            try:
                self.c.write_torque_enable(sid, 2)
            except Exception as e:
                print(f"서보 {sid}: {e}")
        print("토크 OFF")


# ── 힘센서 ──
class FsrSerial:
    """힘센서 나노 'Index:12 Middle:0 Ring:3 Thumb:0' 줄을 뒤에서 읽는다 (teleop.FsrReader 와 같은 형식)"""
    PAIR = re.compile(r"(Index|Middle|Ring|Thumb):(\d+)")

    def __init__(self, port):
        import serial
        self.ser = serial.Serial(port, 115200, timeout=0.2)   # 열면 나노가 재시작 → 약 2초 뒤부터 값
        self.val, self.stamp, self.alive = np.full(4, np.nan), 0.0, True
        threading.Thread(target=self._run, daemon=True).start()
        print(f"힘센서: {port}")

    def _run(self):
        while self.alive:
            try:
                got = dict(self.PAIR.findall(self.ser.readline().decode("ascii", "ignore")))
            except Exception:
                break
            if len(got) == 4:
                self.val, self.stamp = np.array([float(got[f]) for f in FINGERS]), time.monotonic()

    def read(self):
        return self.val.copy() if time.monotonic() - self.stamp < 0.5 else None    # 0.5초 넘게 안 오면 끊김

    def close(self):
        self.alive = False
        self.ser.close()


class FsrReplay:
    """시험용: 기록 csv 의 힘센서 값을 시간대로 다시 틀기 (--fsr-replay demo_x.csv:시작초)"""

    def __init__(self, spec):
        path, _, start = spec.partition(":")
        with open(path, encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        self.t = np.array([float(r["t"]) for r in rows])
        self.v = np.nan_to_num(np.array([[float(r[f"fsr_{f}"] or "nan") for f in FINGERS] for r in rows]))
        self.t0, self.start = None, float(start or 0)          # 처음 읽을 때(= 첫 시험 시작)부터 시간을 잼
        print(f"힘센서 다시 틀기: {Path(path).name} {self.start:g}초부터")

    def read(self):
        """기록 한 줄(약 0.1초) = 정책 한 걸음. 시간으로 찾으면 0.1초 기록을 0.1초로 다시 뽑아 짧은 출렁임이 빠지거나 겹침"""
        if self.t0 is None:
            self.t0 = time.monotonic()
        i0 = np.searchsorted(self.t, self.start)
        i = min(i0 + int(round((time.monotonic() - self.t0) / POLICY_DT)), len(self.t) - 1)
        return self.v[i].copy()

    def restart(self):
        self.t0 = time.monotonic()                            # 시험을 시작할 때마다 같은 곳부터

    def close(self):
        pass


def check_idle_fsr(samples):
    """시작 전 빈손 2초 (10 Hz 원래 값) → 문제 있는 손가락 [(이름, 이유)]"""
    x = np.asarray(samples, dtype=float)
    bad = []
    for j, f in enumerate(FINGERS):
        d = np.diff(x[:, j])
        big = np.sign(d[np.abs(d) >= dataset_rules.FSR_SWING_AMP])
        flips = int(np.sum(big[1:] != big[:-1])) if len(big) > 1 else 0
        if x[:, j].max() > dataset_rules.FSR_FLOOR:
            bad.append((f, f"빈손인데 {x[:, j].max():.0f}"))
        elif flips >= 2:
            bad.append((f, f"빈손인데 오르내림 {flips}번"))
    return bad


# ── 화면 ──
def draw(img, lines, color=(255, 255, 255)):
    y = 30
    for s in lines:
        cv2.putText(img, s, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(img, s, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2, cv2.LINE_AA)
        y += 30
    return img


def read_key(show=True):
    if not show:
        time.sleep(0.002)
        return ""
    k = cv2.waitKeyEx(1)
    if k < 0:
        return ""
    if k == 27:
        return "esc"
    if k == 32:
        return "space"
    try:
        ch = chr(k)
    except ValueError:
        return ""
    return {"ㅛ": "y", "ㅜ": "n", "ㅂ": "q"}.get(ch, ch.lower())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", required=True, help="체크포인트의 pretrained_model 폴더")
    ap.add_argument("--name", required=True, help="그래프에 쓸 조건 이름 (A, B, C, D)")
    ap.add_argument("--robot", action="store_true", help="실물 REMI 에 보냄")
    ap.add_argument("--dry", action="store_true", help="로봇 없이 화면만 (서보 각도 = 보낸 각도로 가정)")
    ap.add_argument("--port", default=None, help="로봇 포트 (기본: 자동, REMI_PORT)")
    ap.add_argument("--cam2", default="auto", help="로봇 카메라 번호 / auto / 영상 파일(시험용)")
    ap.add_argument("--fsr", default="auto", help="힘센서 포트 / auto (B·D 정책일 때만 엶)")
    ap.add_argument("--fsr-replay", default=None, help="시험용: 기록 csv:시작초 의 힘센서 값을 대신 씀")
    ap.add_argument("--close-speed", type=float, default=80.0, help="쥐기·펴기 최대 초당 각도 (텔레옵 150)")
    ap.add_argument("--side-speed", type=float, default=30.0, help="옆 움직임 최대 초당 각도 (텔레옵 60)")
    ap.add_argument("--lead-max", type=float, default=12.0, help="쥐는 쪽 명령이 실제 각도보다 앞설 수 있는 최대 (텔레옵 20)")
    ap.add_argument("--max-sec", type=float, default=20.0, help="시험 한 번 최대 시간")
    ap.add_argument("--eval-csv", default=str(DEFAULT_EVAL))
    ap.add_argument("--device", default="auto", help="auto (인텔 GPU → CUDA → CPU) / xpu / cpu")
    ap.add_argument("--log-dir", default=str(HERE / "logs"), help="0.1초 기록 csv 를 둘 폴더")
    ap.add_argument("--auto", type=int, default=0, help="시험용: 물체 1로 시험을 이 횟수만큼 저절로 시작 (결과는 안 남김)")
    ap.add_argument("--no-monitor", dest="monitor", action="store_false", help="정책 창 옆 터미널·진행 패널 끄기 (11/30)")
    ap.add_argument("--goals", default="10,10,10,10", help="이번 실행 물체별 목표 횟수 (컵,페트병,공,큐브) — 패널 표시만")
    a = ap.parse_args()
    mon_log = MP = None
    if a.monitor:
        try:
            import policy_monitor_panel as MP
            mon_log = MP.install_tee()
        except Exception as e:                                  # 패널이 안 돼도 시험은 그대로
            print(f"(모니터 화면 준비 실패 → 기본 화면: {e})")
            a.monitor = False
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    if a.robot == a.dry:
        sys.exit("--robot (실물) 또는 --dry (화면만) 중 하나를 골라요")

    # 느리고 약하게 (손가락 보호 값을 이번 실행에만 낮춤, 높이지는 못하게)
    TG.CLOSE_SPEED = min(TG.CLOSE_SPEED, a.close_speed)
    TG.OPEN_SPEED = min(TG.OPEN_SPEED, a.close_speed)
    TG.SIDE_SPEED = min(TG.SIDE_SPEED, a.side_speed)
    TG.LEAD_MAX = min(TG.LEAD_MAX, a.lead_max)
    print(f"손가락 보호: 쥐기·펴기 초당 {TG.CLOSE_SPEED:.0f}° · 옆 {TG.SIDE_SPEED:.0f}° · 앞섬 {TG.LEAD_MAX:.0f}° · "
          f"막히면 {TG.BLOCK_DEG:.0f}° 넘게 안 밂 · 천천히 할 땐 초당 {TG.START_SPEED:.0f}°")

    # 정책: --device auto = 인텔 GPU(xpu) → CUDA → CPU 순서로 있는 것 (11/30, lerobot-xpu-venv 에서 xpu)
    import torch
    from policy_eval_offline import load_policy
    dev = a.device
    if dev == "auto":
        dev = "xpu" if hasattr(torch, "xpu") and torch.xpu.is_available() else ("cuda" if torch.cuda.is_available() else "cpu")
    cfg, policy, pre, post = load_policy(a.policy, dev)
    print(f"계산 장치: {dev}")
    n_state = cfg.input_features["observation.state"].shape[0]
    _, H, W = cfg.input_features["observation.images.robot"].shape
    use_fsr = n_state == 12
    print(f"정책 {cfg.type} · 사진 {W}x{H} · 서보 각도 8" + (" + 힘센서 4 (B·D)" if use_fsr else " (힘센서 안 씀)"))

    # 카메라 → 로봇 → 힘센서 순서로 연결
    if a.cam2 == "auto":
        idx = D.find_robot_camera()
        if idx is None:
            sys.exit("세로 화면 카메라(폰 Camo)를 못 찾았어요 → --cam2 번호")
        cam = D.CamReader(idx)
    else:
        cam = D.CamReader(int(a.cam2) if a.cam2.isdigit() else a.cam2)
    robot = Robot(a.port) if a.robot else None
    offset = robot.offset if robot else {}
    fsr = None
    if use_fsr:
        if a.fsr_replay:
            fsr = FsrReplay(a.fsr_replay)
        else:
            port = a.fsr if a.fsr != "auto" else D.find_fsr_port(exclude=[robot.port] if robot else ())
            if not port:
                sys.exit("힘센서 보드를 못 찾았어요 → USB 확인 후 --fsr COM번호 (B·D 정책은 힘센서가 꼭 필요)")
            fsr = FsrSerial(port)
    servo = D.ServoReader(robot) if robot else None
    read = TG.SharedReader(TG.make_reader(robot.c, robot.ids)) if robot else None
    guards = {f: TG.FingerGuard(FINGER_IDS[f], read, offset=offset, bend_range=(ROBOT_OPEN, CLOSE_MAX[f]),
                                side_max=SIDE_MAX, name=TG.FINGER_KO[f]) for f in FINGERS}

    # 기록 파일
    stamp = dt.datetime.now().strftime("%m%d_%H%M%S")
    log_path = Path(a.log_dir) / f"policy_{a.name}_{stamp}.csv"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_f = open(log_path, "w", newline="", encoding="utf-8")
    log = csv.writer(log_f)
    log.writerow(["t", "trial", "object", "phase", "infer_ms"] + [f"act_{s}" for s in range(1, 9)]
                 + [f"sent_{s}" for s in range(1, 9)] + [f"pos_{s}" for s in range(1, 9)]
                 + [f"fsr_raw_{f}" for f in FINGERS] + [f"fsr_{f}" for f in FINGERS])
    eval_path = Path(a.eval_csv)
    no_eval = (bool(a.auto) or a.dry) and eval_path == DEFAULT_EVAL   # 자동 시험·--dry 연습은 발표용 파일에 안 씀 (다른 파일을 주면 씀, 11/30)
    if no_eval:
        print("연습(--dry 또는 --auto)이라 Y/N 결과는 발표용 policy_eval.csv 에 안 남겨요")
    if not no_eval:
        eval_path.parent.mkdir(parents=True, exist_ok=True)
        if not eval_path.exists():
            with open(eval_path, "w", newline="", encoding="utf-8-sig") as f:
                csv.writer(f).writerow(EVAL_COLS)
    done = {o: 0 for o in OBJ_KO if o <= 4}
    if eval_path.exists():
        with open(eval_path, encoding="utf-8-sig") as f:
            for r in csv.DictReader(f):
                o = next((k for k, v in OBJ_KO.items() if v == r.get("object")), None)
                if r.get("policy") == a.name and o in done and r.get("success") in ("0", "1"):
                    done[o] += 1

    run_n = {o: 0 for o in done}                              # 이번 실행 물체별 횟수·성공 (패널 표시용)
    run_s = {o: 0 for o in done}

    def write_eval(obj, success, result, t_run, note=""):
        if no_eval:
            return
        with open(eval_path, "a", newline="", encoding="utf-8-sig") as f:
            csv.writer(f).writerow([a.name, OBJ_KO[obj], success, result, trial_no, dt.datetime.now().strftime("%m-%d %H:%M:%S"),
                                    f"{t_run:.1f}", a.policy, note])
        if success in ("0", "1"):
            done[obj] += 1
            run_n[obj] += 1
            run_s[obj] += success == "1"
        print(f"→ {eval_path.name}: {a.name} {OBJ_KO[obj]} {result} (지금까지 {OBJ_KO[obj]} {done[obj]}번)")

    sent = {f: (ROBOT_OPEN, 0.0) for f in FINGERS}           # 지금 보낸 굽힘·옆 (dry 시작 = 편 손)
    if robot:                                                 # 실물은 지금 자세에서 시작 (켤 때 확 움직이지 않게)
        p = servo.read()
        sent = {f: TG.from_servo(p[FINGER_IDS[f][0]], p[FINGER_IDS[f][1]], offset, FINGER_IDS[f]) for f in FINGERS}
    target = {f: (ROBOT_OPEN, 0.0) for f in FINGERS}
    for g in guards.values():
        g.soften(time.monotonic() + 3.0)
    phase, obj, trial_no, t_run0, check, msg = "idle", 1, 0, 0.0, [], "1~4 = 물체 · 스페이스 = 시작 · Q = 끝"
    filt, swing = dataset_rules.FsrFilter(), dataset_rules.FsrSwing()
    next_policy = next_send = last = time.monotonic()
    infer_ms, auto_left = [], a.auto
    act = None
    win, show = f"REMI policy {a.name}", True
    try:
        cv2.namedWindow(win, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
        cv2.resizeWindow(win, 405, 720)                       # 세로 화면 비율 그대로 (11/30: 기본 창이 가로라 찌그러져 보임, 화면 표시만)
    except cv2.error:
        if not a.auto:
            sys.exit(f"화면 창을 못 열어요 (창 없는 opencv) → pip install opencv-python=={cv2.__version__} 하고 다시")
        show = False                                          # 자동 시험은 창 없이
    panel = None
    if a.monitor and show:
        try:
            gl = [int(v) for v in a.goals.split(",")]
            ks = sorted(done)
            panel = MP.Panel(a.name, [(o, OBJ_KO[o]) for o in ks], {o: (gl[i] if i < len(gl) else 10) for i, o in enumerate(ks)})
            cv2.resizeWindow(win, 405 + MP.PANEL_W, 720)
        except Exception as e:
            print(f"(모니터 화면 준비 실패 → 기본 화면: {e})")
            panel = None
    print(msg)

    def go_open(reason, new_phase="opening"):
        nonlocal phase, msg
        for f in FINGERS:
            target[f] = (ROBOT_OPEN, 0.0)
        for g in guards.values():
            g.soften(time.monotonic() + 30.0)                 # 펼 때는 천천히
        phase, msg = new_phase, reason
        print(reason)

    try:
        while True:
            now = time.monotonic()
            dts, last = now - last, now
            k = read_key(show)
            if a.auto and phase == "idle" and auto_left == 0 and now > next_policy + 1.0:
                break                                             # 자동 시험 끝
            if auto_left and phase == "idle" and now > next_policy + 1.0:
                k = "space"
                auto_left -= 1

            # ── 키 ──
            if k in ("q", "esc"):
                go_open("끝: 손을 천천히 펴요", "quit")
            elif phase == "idle" and k in ("1", "2", "3", "4"):
                obj = int(k)
                msg = f"{OBJ_KO[obj]} ({done[obj]}번 함) · 건네기 = {HANDOVER[obj]} · 스페이스 = 시작"
                print(msg)
            elif phase == "idle" and k == "space":
                trial_no += 1
                policy.reset()
                filt, swing, check = dataset_rules.FsrFilter(), dataset_rules.FsrSwing(), []
                if hasattr(fsr, "restart"):
                    fsr.restart()
                if fsr:
                    phase, msg = "check", f"시험 {trial_no}: 빈손 {CHECK_SEC:.0f}초 힘센서 확인 중 (아무것도 대지 마세요)"
                else:
                    phase, t_run0, msg = "run", now, f"시험 {trial_no} {OBJ_KO[obj]}: 건네 주세요 ({HANDOVER[obj]})"
                next_policy = now
                print(msg)
            elif phase in ("run", "judge") and k in ("y", "n"):
                ok = k == "y"
                write_eval(obj, "1" if ok else "0", "성공" if ok else "실패", now - t_run0)
                go_open("손을 펴요 → 다음 시험은 스페이스")
            elif phase in ("run", "judge", "check") and k == "space":
                go_open(f"시험 {trial_no} 중단 (안 셈)")
            elif a.auto and phase == "judge":
                go_open(f"시험 {trial_no} 끝 (자동 시험이라 안 셈)")

            # ── 0.1초마다: 빈손 확인 / 정책 ──
            if now >= next_policy and phase in ("check", "run"):
                next_policy = next_policy + POLICY_DT if now - next_policy < POLICY_DT else now + POLICY_DT
                raw = fsr.read() if fsr else None
                if fsr and raw is None:
                    go_open("힘센서 값이 안 들어와요 → 보드·USB 확인 (이 시험은 안 셈)")
                elif phase == "check":
                    check.append(raw)
                    if len(check) >= int(CHECK_SEC / POLICY_DT):
                        bad = check_idle_fsr(check)
                        if bad:
                            for f, why in bad:
                                print(f"⚠️ {TG.FINGER_KO[f]} 힘센서 이상, 보드 다시 끼우기 ({why})")
                            phase, msg = "idle", "힘센서 이상, 보드 다시 끼우기: " + ", ".join(TG.FINGER_KO[f] for f, _ in bad)
                            trial_no -= 1
                        else:
                            phase, t_run0 = "run", now
                            msg = f"시험 {trial_no} {OBJ_KO[obj]}: 건네 주세요 ({HANDOVER[obj]})"
                            print(msg)
                else:
                    img, _, _ = cam.latest()
                    if img is None or not cam.fresh():
                        go_open("로봇 카메라가 끊겼어요 → 이 시험은 안 셈")
                    else:
                        if robot:
                            p = servo.read()
                            pos = np.array([p[s] for s in D.SERVO_IDS], dtype=np.float32)
                            if np.isnan(pos).any():               # 못 읽은 서보는 보낸 각도로
                                goal = np.array([a_ for f in FINGERS for a_ in TG.to_servo(*sent[f], offset, FINGER_IDS[f])])
                                pos = np.where(np.isnan(pos), goal, pos).astype(np.float32)
                        else:                                     # dry: 서보가 보낸 각도에 있다고 봄
                            pos = np.array([a_ for f in FINGERS for a_ in TG.to_servo(*sent[f], offset, FINGER_IDS[f])],
                                           dtype=np.float32)
                        clean = filt.push(raw) if fsr else None
                        bad = swing.push(raw) if fsr else []
                        if bad:
                            names = ", ".join(TG.FINGER_KO[FINGERS[j]] for j in bad)
                            write_eval(obj, "", "센서 오류", now - t_run0, f"{names} 힘센서가 빠르게 오르내림")
                            go_open(f"⚠️ 센서 오류 ({names} 힘센서가 빠르게 오르내림) → 손을 천천히 펴고 멈춰요. 보드 다시 끼우기")
                        elif now - t_run0 > a.max_sec:
                            phase, msg = "judge", f"{a.max_sec:.0f}초 끝: 2초 버텼으면 Y, 아니면 N"
                            print(msg)
                        else:
                            state = np.concatenate([pos, clean.astype(np.float32)]) if fsr else pos
                            rgb = cv2.cvtColor(cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)
                            obs = {"observation.images.robot": torch.from_numpy(rgb).permute(2, 0, 1).float().div(255.0).unsqueeze(0),
                                   "observation.state": torch.from_numpy(state).unsqueeze(0),
                                   "task": [f"grasp the {dataset_rules.OBJECTS[obj]}"]}
                            t_inf = time.perf_counter()
                            with torch.inference_mode():
                                act = post(policy.select_action(pre(obs))).squeeze(0).float().cpu().numpy()
                            infer_ms.append((time.perf_counter() - t_inf) * 1000)
                            for f in FINGERS:
                                i1, i2 = FINGER_IDS[f]
                                b, s = TG.from_servo(act[i1 - 1], act[i2 - 1], offset, FINGER_IDS[f])
                                target[f] = (min(max(b, ROBOT_OPEN), CLOSE_MAX[f]), min(max(s, -SIDE_MAX), SIDE_MAX))
                            log.writerow([f"{now:.3f}", trial_no, obj, phase, f"{infer_ms[-1]:.0f}"]
                                         + [f"{v:.2f}" for v in act]
                                         + [f"{v:.2f}" for f in FINGERS for v in TG.to_servo(*sent[f], offset, FINGER_IDS[f])]
                                         + [f"{v:.2f}" for v in pos]
                                         + ([f"{v:.0f}" for v in raw] + [f"{v:.0f}" for v in clean] if fsr else [""] * 8))

            # ── 20 Hz: 손가락 보호 → 로봇 ──
            if now >= next_send:
                step_dt = max(min(now - (next_send - SEND_DT), 0.2), 1e-3)
                next_send = now + SEND_DT
                for f, g in guards.items():
                    sent[f] = g.step(now, step_dt, *sent[f], *target[f])
                if robot:
                    robot.send(sent)
                if phase in ("opening", "quit") and all(abs(sent[f][0] - ROBOT_OPEN) < 2 and abs(sent[f][1]) < 2 for f in FINGERS):
                    if phase == "quit":
                        break
                    phase = "idle"
                    for g in guards.values():
                        g.soften(now)                              # 다시 기본 속도
                    msg = f"준비: {OBJ_KO[obj]} · 스페이스 = 시작 · 1~4 = 물체 · Q = 끝"
                    if auto_left == 0 and a.auto:
                        break

            # ── 화면 ──
            img, _, _ = cam.latest()
            view = img.copy() if img is not None else np.zeros((640, 360, 3), np.uint8)
            view = cv2.resize(view, (int(view.shape[1] * 720 / view.shape[0]), 720))
            fs = (" ".join(f"{f[0]}{v:.0f}" for f, v in zip(FINGERS, fsr.read())) if fsr and fsr.read() is not None else "")
            draw(view, [f"{a.name} {phase.upper()} trial {trial_no} obj {obj}",
                        "bend " + " ".join(f"{sent[f][0]:.0f}" for f in FINGERS) + (f"  fsr {fs}" if fs else ""),
                        f"infer {np.mean(infer_ms[-10:]):.0f} ms" if infer_ms else ""],
                 (80, 80, 255) if phase in ("check", "run") else (255, 255, 255))
            if show:
                if panel is not None:
                    try:
                        view = np.hstack([view, panel.render(msg, phase, obj, run_n, run_s, mon_log.tail(40) if mon_log else [])])
                    except Exception as e:                      # 패널 오류면 기본 화면으로 (시험은 계속)
                        panel = None
                        print(f"(모니터 화면 오류 → 기본 화면으로: {e})")
                cv2.imshow(win, view)
    finally:
        if robot:
            robot.send(sent)
            time.sleep(0.3)
            robot.torque_off()
        cam.close()
        if fsr:
            fsr.close()
        log_f.close()
        if show:
            cv2.destroyAllWindows()
        if infer_ms:
            print(f"정책 계산 시간: 중앙 {np.median(infer_ms):.0f} ms · 최대 {np.max(infer_ms):.0f} ms ({len(infer_ms)}번)")
        print(f"기록 → {log_path}" + ("" if no_eval else f" · 시험 결과 → {eval_path}"))


if __name__ == "__main__":
    main()
