"""모방학습(ACT · Diffusion Policy)용 시범 기록 — teleop.py --cam2 와 같이 쓴다 (11/17)

같은 순간 = 같은 줄. 기록(R)하는 동안 초당 10번(--demo-fps) 아래를 한꺼번에 저장한다.
  - 로봇 카메라 사진 1장 (--cam2, 로봇 손과 물체를 보는 카메라)
  - 서보 실제 각도 8개 (실물은 서보에서 읽음, --sim 이면 가상 REMI에서 읽음)
  - 로봇에 보낸 각도 8개 (서보 모터 각도, 영점 포함)
  - 힘센서 4개 (--fsr 일 때만, 아니면 nan)

만들어지는 파일 (src/logs/, git에는 안 올림)
  demo_<날짜>.mp4   로봇 카메라 영상. 기록하는 동안 끊김 없이 이어짐 (발표 영상으로도 씀)
  demo_<날짜>.csv   한 줄 = 한 순간. frame 열 = mp4 의 몇 번째 장인지
  demo_<날짜>.json  잡기(에피소드)마다 물체 · 시작/끝 시각 · 성공 여부

잡기 하나 = 에피소드 하나
  숫자 키로 물체 번호 → 스페이스 = 잡기 시작 → 잡고 들어 올린 뒤 → 스페이스 = 잡기 끝 → Y 성공 / N 실패
학습용으로 바꾸기: python src/dataset_to_lerobot.py src/logs/demo_*.csv
"""
import csv
import json
import math
import queue
import sys
import threading
import time

import cv2
import numpy as np

FINGERS = ("Index", "Middle", "Ring", "Thumb")
SERVO_IDS = (1, 2, 3, 4, 5, 6, 7, 8)       # 검지 (1,2) · 중지 (3,4) · 약지 (5,6) · 엄지 (7,8)
OBJECTS = {1: "cup", 2: "bottle", 3: "ball", 4: "cube", 5: "tumbler", 6: "baseball"}   # 숫자 키 = 물체 번호 (5·6 은 11/18 추가)
OBJECTS_KO = {1: "컵", 2: "페트병", 3: "공", 4: "큐브", 5: "텀블러", 6: "야구공"}       # 3 = 가벼운 플라스틱 공, 6 = 같은 크기 야구공
DEMO_FPS = 10                     # 잡기는 느린 동작이라 초당 10번이면 충분 (손 추적 반복 ~20~30번 안에서 안정적)


def is_blank(img):
    """진짜 영상이 아닌 화면: 까만 화면, 또는 Camo 대기 화면(폰 연결이 끊기면 나오는 회색 + 카메라 아이콘).
    한 가지 밝기가 화면 절반 넘게 차지하면 빈 화면 (11/18 측정: Camo 대기 화면 97%, 실제 영상 1~2%)"""
    if img is None:
        return True
    g = cv2.cvtColor(cv2.resize(img, (64, 112), interpolation=cv2.INTER_NEAREST), cv2.COLOR_BGR2GRAY)
    return g.mean() < 3 or np.bincount(g.ravel(), minlength=256).max() > 0.5 * g.size


def open_camera(idx, width=None, height=None, wait=2.0):
    """카메라 번호로 열고, 사진이 실제로 들어오는지까지 확인한다 → (cap, 방식, 첫 사진) 또는 (None, None, None)

    윈도우는 MSMF 먼저, 안 되면 DSHOW. 아이폰 Camo 가상 카메라는 DSHOW 로 열면 까만 화면만 초당 1장 나오고,
    MSMF 로 열어야 진짜 영상(세로 720x1280, 초당 30장)이 들어온다 (11/18 확인). 크기 요청은 Camo 가 무시하고 폰 설정대로 보낸다.
    """
    backends = [(cv2.CAP_MSMF, "MSMF"), (cv2.CAP_DSHOW, "DSHOW")] if sys.platform == "win32" else [(cv2.CAP_ANY, "기본")]
    for api, name in backends:
        cap = cv2.VideoCapture(idx, api)
        if not cap.isOpened():
            cap.release()
            continue
        if width and height:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        t0 = time.time()
        while time.time() - t0 < wait:
            ok, img = cap.read()
            if ok and not is_blank(img):                       # 까만 화면·Camo 대기 화면이 아니면 진짜 영상
                return cap, name, img
        cap.release()
    return None, None, None


# ── 노트북마다 다른 번호 자동 찾기 (11/18: 아이폰 17 가진 팀원 3명의 노트북 어디서나 돌게) ──
ESPRESSIF_VID = 0x303A            # 로봇 손 XIAO ESP32-C3 (USB 장치 번호)


def find_robot_camera(skip=(), max_idx=6):
    """폰 카메라 번호: 세로 화면(높이 > 폭)으로 들어오는 첫 카메라. 노트북 웹캠은 가로라서 안 걸린다"""
    for i in range(max_idx):
        if i in skip:
            continue
        cap, how, img = open_camera(i)
        if cap is None:
            continue
        cap.release()
        if img.shape[0] > img.shape[1]:
            print(f"로봇 카메라 자동: {i}번 ({img.shape[1]}x{img.shape[0]})")
            return i
    return None


def usb_ports():
    try:
        from serial.tools import list_ports
    except ImportError:
        sys.exit("pyserial 이 필요해요 → pip install pyserial")
    return [p for p in list_ports.comports() if p.vid is not None]


def port_list_text():
    ps = usb_ports()
    return "\n".join(f"   {p.device}: {p.description}" for p in ps) if ps else "   (USB 포트가 없어요 — 케이블 확인)"


def find_robot_port():
    """로봇 손 XIAO 포트 (Espressif USB). 딱 하나일 때만"""
    ps = [p for p in usb_ports() if p.vid == ESPRESSIF_VID]
    return ps[0].device if len(ps) == 1 else None


def find_fsr_port(exclude=(), wait=3.0):
    """힘센서 나노 포트: 'Index:12,Middle:0,...' 줄을 보내는 USB 포트. 로봇 손 XIAO 포트는 열지 않는다"""
    import re
    import serial
    pat = re.compile(r"(Index|Middle|Ring|Thumb):(\d+)")
    for p in usb_ports():
        if p.vid == ESPRESSIF_VID or p.device in exclude:
            continue
        try:
            s = serial.Serial(p.device, 115200, timeout=0.2)     # 열면 나노가 재시작 → 약 2초 뒤부터 값
        except Exception:
            continue
        t0, ok = time.time(), False
        while time.time() - t0 < wait and not ok:
            ok = len(pat.findall(s.readline().decode("ascii", "ignore"))) == 4
        s.close()
        if ok:
            print(f"힘센서 자동: {p.device} ({p.description})")
            return p.device
    return None


class CamReader:
    """로봇 카메라를 뒤에서 계속 읽어 가장 새 사진만 들고 있는다 (손 추적 반복을 느리게 하지 않으려고)"""

    def __init__(self, src, width=1280, height=720):
        if isinstance(src, int):
            self.cap, how, first = open_camera(src, width, height)
            if self.cap is None:
                sys.exit(f"로봇 카메라 {src}번에서 영상이 안 들어와요 → python src/find_cameras.py 로 번호 확인 "
                         f"(폰 Camo 앱과 PC Camo Studio 가 켜져 있는지, 화면이 까맣지 않은지도)")
            print(f"로봇 카메라 {src}번: {first.shape[1]}x{first.shape[0]} ({how})")
        else:
            self.cap = cv2.VideoCapture(src)
            if not self.cap.isOpened():
                sys.exit(f"영상 파일을 못 열었어요: {src}")
        self.is_file = not isinstance(src, int)            # 시험용: 영상 파일을 카메라처럼
        self.file_fps = self.cap.get(cv2.CAP_PROP_FPS) or 30.0
        self.frame, self.stamp, self.seq = None, 0.0, 0
        self.blank = False
        self.lock = threading.Lock()
        self.alive = True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while self.alive:
            ok, img = self.cap.read()
            if not ok:
                if self.is_file:
                    break
                time.sleep(0.01)
                continue
            blank = not self.is_file and is_blank(img)
            with self.lock:
                if blank:
                    self.frame = None                       # 폰 연결 끊김(Camo 대기 화면) → 기록에 안 씀, 화면엔 LOST
                else:
                    self.frame, self.stamp, self.seq = img, time.monotonic(), self.seq + 1
            if blank != self.blank:
                self.blank = blank
                print("⚠️ 로봇 카메라: 폰 연결이 끊겼어요 (Camo 대기 화면) — 다시 연결될 때까지 시범 기록이 멈춰요" if blank
                      else "로봇 카메라 다시 들어옴")
            if self.is_file:
                time.sleep(1.0 / self.file_fps)

    def latest(self):
        with self.lock:
            return self.frame, self.stamp, self.seq

    def fresh(self):
        return self.frame is not None and time.monotonic() - self.stamp < 0.5

    def close(self):
        self.alive = False
        time.sleep(0.05)
        self.cap.release()


class ServoReader:
    """서보 실제 각도(°) 8개. 실물이면 서보에서, --sim 이면 가상 REMI에서 읽는다"""

    def __init__(self, robot=None, sim=None):
        self.robot, self.sim = robot, sim
        self.ids = list(robot.ids) if robot else list(SERVO_IDS)
        self.sync = False
        if robot:
            try:
                self.sync = bool(robot.c.supports_sync_read())
            except Exception:
                self.sync = False
        self.ms = 0.0                                      # 한 번 읽는 데 걸린 시간 (확인용)
        self.fails = 0

    def read(self):
        t = time.perf_counter()
        deg = {sid: math.nan for sid in SERVO_IDS}
        try:
            if self.robot:
                c = self.robot.c
                if self.sync:
                    vals = c.sync_read_present_position(self.ids)
                    for sid, v in zip(self.ids, vals):
                        deg[sid] = math.degrees(float(v))
                else:
                    for sid in self.ids:
                        deg[sid] = math.degrees(float(c.read_present_position(sid)[0]))
            elif self.sim:
                for sid in SERVO_IDS:
                    deg[sid] = math.degrees(float(self.sim.read_present_position(sid)[0]))
        except Exception as e:                              # 한 번 실패해도 기록은 계속 (nan 으로 남김)
            self.fails += 1
            if self.fails in (1, 10, 100):
                print(f"서보 각도 읽기 실패 {self.fails}번: {e}")
        self.ms = (time.perf_counter() - t) * 1000.0
        return deg


def header():
    cols = ["t", "frame", "cam_seq", "cam_age_ms", "episode", "object", "mode", "hand_seen", "servo_read_ms"]
    cols += [f"goal_{sid}" for sid in SERVO_IDS]          # 로봇에 보낸 서보 각도 (°, 영점 포함) = 학습 정답(action)
    cols += [f"pos_{sid}" for sid in SERVO_IDS]           # 서보 실제 각도 (°) = 학습 입력(state)
    cols += [f"bend_{f}" for f in FINGERS]                # 보낸 굽힘 (°, 손가락 기준)
    cols += [f"side_{f}" for f in FINGERS]                # 보낸 벌림 (°)
    cols += [f"fsr_{f}" for f in FINGERS]                 # 힘센서 0~1023 (없으면 nan)
    return cols


class DemoRecorder:
    """R 기록 하나 = demo_<날짜>.mp4/.csv/.json 한 벌. 잡기(에피소드) 여러 개를 담는다"""

    def __init__(self, stem, fps=DEMO_FPS):
        self.stem, self.fps = stem, fps
        self.csv_file = open(f"{stem}.csv", "w", newline="", encoding="utf-8")
        self.w = csv.writer(self.csv_file)
        self.w.writerow(header())
        self.video = None
        self.q = queue.Queue(maxsize=120)                  # 영상 쓰기는 뒤에서 (반복을 안 막으려고)
        self.writer_thread = threading.Thread(target=self._write_video, daemon=True)
        self.writer_thread.start()
        self.frames = 0
        self.dropped = 0
        self.episode, self.in_episode = 0, False
        self.meta = {"fps": fps, "objects": OBJECTS, "episodes": {}}
        self.t0 = None

    def _write_video(self):
        while True:
            img = self.q.get()
            if img is None:
                break
            if self.video is None:
                h, w = img.shape[:2]
                self.video = cv2.VideoWriter(f"{self.stem}.mp4", cv2.VideoWriter_fourcc(*"mp4v"), self.fps, (w, h))
            self.video.write(img)

    # 잡기(에피소드)
    def start_episode(self, obj, now):
        self.episode += 1
        self.in_episode = True
        self.meta["episodes"][str(self.episode)] = {"object": obj, "name": OBJECTS.get(obj, "?"),
                                                    "start_t": round(now - (self.t0 or now), 3),
                                                    "end_t": None, "success": None}
        return self.episode

    def end_episode(self, now):
        if not self.in_episode:
            return None
        self.in_episode = False
        self.meta["episodes"][str(self.episode)]["end_t"] = round(now - (self.t0 or now), 3)
        return self.episode

    def label(self, success):
        """가장 최근에 끝난 잡기에 성공/실패 표시. 바꾸고 싶으면 다시 누르면 덮어씀"""
        if self.episode == 0 or self.in_episode:
            return None
        self.meta["episodes"][str(self.episode)]["success"] = bool(success)
        self.save_meta()
        return self.episode

    def tick(self, now, img, cam_stamp, cam_seq, goal, pos, bend, side, fsr, seen, mode, servo_ms):
        """한 순간 = 사진 1장 + 한 줄. img 가 없으면(카메라 끊김) 줄도 안 쓴다 → 사진과 줄이 항상 짝"""
        if img is None:
            return False
        if self.t0 is None:
            self.t0 = now
        try:
            self.q.put_nowait(img)
        except queue.Full:                                 # 디스크가 너무 느리면 이번 순간은 건너뜀 (짝 유지)
            self.dropped += 1
            return False
        row = [f"{now - self.t0:.4f}", self.frames, cam_seq, f"{(now - cam_stamp) * 1000:.0f}",
               self.episode if self.in_episode else 0,
               self.meta["episodes"][str(self.episode)]["object"] if self.in_episode else 0,
               mode, int(bool(seen)), f"{servo_ms:.1f}"]
        row += [f"{goal[sid]:.2f}" for sid in SERVO_IDS]
        row += [f"{pos[sid]:.2f}" for sid in SERVO_IDS]
        row += [f"{bend[f]:.2f}" for f in FINGERS]
        row += [f"{side[f]:.2f}" for f in FINGERS]
        row += [f"{(fsr or {}).get(f, math.nan):.0f}" for f in FINGERS]
        self.w.writerow(row)
        self.frames += 1
        return True

    def save_meta(self):
        self.meta["frames"] = self.frames
        self.meta["dropped"] = self.dropped
        with open(f"{self.stem}.json", "w", encoding="utf-8") as f:
            json.dump(self.meta, f, ensure_ascii=False, indent=1)

    def count(self, obj):
        """이 기록에서 이 물체를 몇 번 잡았나 (Y/N 표시한 것만) — 화면에 "cup 7/20" 으로"""
        return sum(1 for e in self.meta["episodes"].values() if e["object"] == obj and e["success"] is not None)

    def summary(self):
        eps = self.meta["episodes"].values()
        ok = sum(1 for e in eps if e["success"] is True)
        bad = sum(1 for e in eps if e["success"] is False)
        return f"잡기 {len(self.meta['episodes'])}번 (성공 {ok} · 실패 {bad} · 표시 안 함 {len(self.meta['episodes']) - ok - bad})"

    def close(self, now):
        self.end_episode(now)
        self.q.put(None)
        self.writer_thread.join(timeout=10)
        if self.video is not None:
            self.video.release()
        self.csv_file.close()
        self.save_meta()


def thumbnail(frame, img, label, ok=True, width=240):
    """손 추적 화면 오른쪽 위에 로봇 카메라를 작게 보여 준다"""
    if img is None:
        return
    h = int(img.shape[0] * width / img.shape[1])
    small = cv2.resize(img, (width, h))
    H, W = frame.shape[:2]
    if h + 10 > H or width + 10 > W:
        return
    frame[10:10 + h, W - width - 10:W - 10] = small
    cv2.rectangle(frame, (W - width - 10, 10), (W - 10, 10 + h), (80, 190, 50) if ok else (60, 60, 255), 2)
    cv2.putText(frame, label, (W - width - 5, 28 + h), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                (80, 190, 50) if ok else (60, 60, 255), 1, cv2.LINE_AA)


