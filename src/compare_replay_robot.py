"""같은 원격조작 기록 하나를 A안·B안·C안으로 차례로 REMI 에 다시 틀고 로봇 카메라로 녹화 (11/30, 최종발표 따라 하기 장)

왜: 실물은 한 대라 세 방식을 동시에 못 돌린다. 기록(teleop.py R 키)엔 매 순간 A안·B안 각도, B안 벌림, 손 21점이 다 있으므로
    같은 손동작을 세 방식으로 다시 보내 찍으면 "같은 입력"이 된다. 11/13 영상(같은 순서를 세 번 따로 하고 손뼉으로 맞춤)보다 공정하다.

순서 (레포 폴더, 파이썬은 py -3.12 = mediapipe·mink·mujoco·rustypot 다 있는 것)
  1) 기록: py -3.12 src/teleop.py --robot   → F → O 맞추기 → R(기록 시작) → 동작 15초쯤 → R(끝) → Q
           B안(기본)으로 따라 하는 동안 기록. 파일 = src/logs/teleop_<날짜>.csv
  2) 구간 보기: py -3.12 src/compare_replay_robot.py <기록.csv> --list
  3) 로봇 없이 먼저: py -3.12 src/compare_replay_robot.py <기록.csv> --mode B --sim --start 3 --end 18
  4) 실물 (같은 구간으로 세 번, 로봇 카메라 = Camo):
       py -3.12 src/compare_replay_robot.py <기록.csv> --mode A --robot --cam2 auto --start 3 --end 18
       py -3.12 src/compare_replay_robot.py <기록.csv> --mode B --robot --cam2 auto --start 3 --end 18
       py -3.12 src/compare_replay_robot.py <기록.csv> --mode C --robot --cam2 auto --start 3 --end 18
  5) 붙이기: py -3.12 src/compare_video_real.py src/logs/replay_<기록 이름>
결과: src/logs/replay_<기록 이름>/<A|B|C>.mp4 · .json(재생 시작 프레임 등) · .csv(0.05초마다 목표·보낸 각도)

각 방식에서 보내는 값
  A안 = 기록의 <손가락>_a_deg (굽힘 비율, 벌림 0)
  B안 = 기록의 <손가락>_b_deg + 그때 보낸 벌림 <손가락>_sent_abd_deg (기록이 B안일 때)
  C안 = 기록의 손 21점으로 제작사 공식 방식(retarget_pollen_ik, mink IK)을 다시 계산 (--with-c 로 기록했으면 그 값)
안전 (11/27 "민첩한 것보다 안전한 게 나아")
  - 세 방식 모두 같은 손가락 보호(finger_guard.FingerGuard)를 거친다. 속도·앞섬은 원격조작과 같은 값(쥐기 150°/s, 옆 60°/s, 앞섬 20°)
    → C안도 이번엔 제한을 거친다 (11/13 처럼 원본 그대로 보내지 않음). 덱에 "세 방식 모두 같은 안전 단계"라고 적기
  - 굽힘은 −30°~최대(검지·중지·약지 85°, 엄지 65°), 벌림은 ±20° 안으로 자른다
  - 75° 넘게 쥔 시간이 8초면 그 손가락을 편다 (retarget_angle 과열 방지와 같은 규칙)
  - 시작 전 지금 자세 → 첫 자세로 천천히(초당 40°) 옮기고 1초 멈춘 뒤 재생, 끝나면 1초 멈추고 천천히 편다
  - Q / Esc = 바로 천천히 펴고 끝
"""
import argparse
import csv
import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import demo_recorder as D  # noqa: E402
import finger_guard as TG  # noqa: E402

FINGERS = ("Index", "Middle", "Ring", "Thumb")
FINGER_IDS = {"Index": (1, 2), "Middle": (3, 4), "Ring": (5, 6), "Thumb": (7, 8)}   # retarget_angle.FINGERS_IDS 와 같음
ROBOT_OPEN = -30.0                                     # retarget_angle.ROBOT_OPEN
CLOSE_MAX = {"Index": 85.0, "Middle": 85.0, "Ring": 85.0, "Thumb": 65.0}   # retarget_angle.CLOSE_MAX
SIDE_MAX = 20.0                                        # teleop.ABD_MAX
HOT_DEG, HOT_SEC = 75.0, 8.0                           # retarget_angle 과열 방지
SEND_DT = 0.05                                         # 20 Hz (원격조작과 같음)
FPS = 30                                               # 녹화
PREP_MAX, HOLD_SEC = 6.0, 1.0                          # 첫 자세로 옮기기 최대 시간 · 재생 앞뒤 멈춤
GAP_HOLD = 0.2                                         # 기록 줄 사이가 이보다 길면(손 놓침) 앞 값 유지, 짧으면 사이를 이음
MODE_KO = {"A": "A안 굽힘 비율", "B": "B안 손끝 위치 + 집기", "C": "C안 제작사 공식 방식"}


# ── 기록 읽기 ──
def load_log(path):
    with open(path, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        sys.exit(f"기록이 비어 있어요: {path}")

    def col(name):
        return np.array([float(r[name]) if r.get(name) not in (None, "") else np.nan for r in rows])

    L = {"t": col("t"), "mode": np.array([r["mode"] for r in rows]), "n": len(rows)}
    for f in FINGERS:
        for k in ("a_deg", "b_deg", "sent_abd_deg", "c_live_deg", "c_live_abd_deg"):
            L[f"{f}_{k}"] = col(f"{f}_{k}")
    L["world"] = np.stack([np.stack([col(f"lm{i}_{c}") for c in "xyz"], 1) for i in range(21)], 1)    # (n, 21, 3) mm
    L["norm"] = np.stack([np.stack([col(f"nlm{i}_{c}") for c in "xyz"], 1) for i in range(21)], 1)    # (n, 21, 3) 0~1
    return L


def c_angles(L, log_path, out_dir, start, end):
    """C안 (굽힘, 벌림): --with-c 기록이면 그 값, 아니면 손 21점으로 다시 계산.
    계산은 쓸 구간(앞 2초 여유)만: 원본 IK 를 첫 줄 전에 1초(500걸음) 돌려 두고 시작 → 그 뒤는 기록 전체를 돈 것과 같다 (11/13 compare_retargeting 방식)"""
    if not np.all(np.isnan(L["Index_c_live_deg"])):
        print("C안: 기록에 있는 실시간 C안 값을 써요 (--with-c 기록)")
        return {f: (L[f"{f}_c_live_deg"], L[f"{f}_c_live_abd_deg"]) for f in FINGERS}
    t_rel = L["t"] - L["t"][0]
    i0 = int(np.searchsorted(t_rel, start - 2.0))
    i1 = int(np.searchsorted(t_rel, end + 0.5, side="right"))
    cache = out_dir / f"c_angles_{i0}_{i1}.npz"
    nan = np.full(L["n"], np.nan)
    if cache.exists() and cache.stat().st_mtime >= Path(log_path).stat().st_mtime:
        z = np.load(cache)
        print(f"C안: 계산해 둔 값 {cache.name}")
        out = {}
        for f in FINGERS:
            fl, ab = nan.copy(), nan.copy()
            fl[i0:i1], ab[i0:i1] = z[f"{f}_flex"], z[f"{f}_abd"]
            out[f] = (fl, ab)
        return out
    try:
        import retarget_pollen_ik as Cm
    except ImportError as e:
        sys.exit(f"C안 계산에 mink 가 필요해요 ({e}) → py -3.12 로 실행 (또는 pip install mink quadprog)")
    print(f"C안: 손 21점으로 제작사 방식 다시 계산 중 ({i1 - i0}줄)...")
    t0 = time.time()
    r = Cm.replay(L["t"][i0:i1], L["world"][i0:i1], L["norm"][i0:i1])
    np.savez(cache, **{f"{f}_flex": r["flex"][f] for f in FINGERS}, **{f"{f}_abd": r["abd"][f] for f in FINGERS})
    print(f"C안 계산 끝 ({time.time() - t0:.0f}초) → {cache.name}")
    out = {}
    for f in FINGERS:
        fl, ab = nan.copy(), nan.copy()
        fl[i0:i1], ab[i0:i1] = r["flex"][f], r["abd"][f]
        out[f] = (fl, ab)
    return out


def mode_targets(L, mode, C=None):
    """→ {손가락: (굽힘[n], 벌림[n])} 를 안전 범위로 자른 것"""
    out = {}
    for f in FINGERS:
        if mode == "A":
            b, s = L[f"{f}_a_deg"], np.zeros(L["n"])
        elif mode == "B":
            b = L[f"{f}_b_deg"]
            s = np.where(L["mode"] == "B", np.nan_to_num(L[f"{f}_sent_abd_deg"]), 0.0)
        else:
            b, s = C[f]
        out[f] = (np.clip(np.nan_to_num(b, nan=ROBOT_OPEN), ROBOT_OPEN, CLOSE_MAX[f]),
                  np.clip(np.nan_to_num(s), -SIDE_MAX, SIDE_MAX))
    return out


def sample(t, series, tq):
    """기록 시각 tq 의 값. 줄 사이가 짧으면 직선으로 잇고, 길면(손 놓침) 앞 값 유지"""
    i = int(np.searchsorted(t, tq, side="right")) - 1
    if i < 0:
        return float(series[0])
    if i >= len(t) - 1 or t[i + 1] - t[i] > GAP_HOLD:
        return float(series[i])
    w = (tq - t[i]) / (t[i + 1] - t[i])
    return float(series[i] + w * (series[i + 1] - series[i]))


def segments(t, min_len=2.0):
    """손이 계속 보인(줄 사이 0.3초 이하) 구간들 [(시작, 끝)]"""
    cut = np.where(np.diff(t) > 0.3)[0]
    starts = np.r_[0, cut + 1]
    ends = np.r_[cut, len(t) - 1]
    return [(t[a], t[b]) for a, b in zip(starts, ends) if t[b] - t[a] >= min_len]


# ── 로봇 / 가상 REMI ──
class Robot:
    """retarget_angle.Robot · policy_run.Robot 과 같은 방식 (mediapipe 없이)"""

    def __init__(self, port=None):
        sys.path.insert(0, str(HERE.parent / "hardware" / "bringup"))
        import servo_bus
        port = port or os.environ.get("REMI_PORT") or D.find_robot_port()
        if port:
            servo_bus.PORT = port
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
            for sid, a in zip(FINGER_IDS[f], TG.to_servo(*sent[f], self.offset, FINGER_IDS[f])):
                self.c.write_goal_position(sid, np.deg2rad(a))

    def torque_off(self):
        for sid in self.ids:
            try:
                self.c.write_torque_enable(sid, 2)
            except Exception as e:
                print(f"서보 {sid}: {e}")
        print("토크 OFF")


class Sim:
    """가상 REMI (로봇 없이 시험). 녹화도 가상 화면으로"""

    def __init__(self):
        from remi_sim import SimRemi
        self.c, self.offset, self.ids = SimRemi(size=720), {}, [sid for f in FINGERS for sid in FINGER_IDS[f]]
        self.last = time.monotonic()

    def send(self, sent):
        for f in FINGERS:
            for sid, a in zip(FINGER_IDS[f], TG.to_servo(*sent[f], {}, FINGER_IDS[f])):
                self.c.write_goal_position(sid, np.deg2rad(a))

    def frame(self, label):
        now = time.monotonic()
        self.c.step(now - self.last)
        self.last = now
        return self.c.render(label)

    def torque_off(self):
        pass


def read_key(show):
    if not show:
        return ""
    k = cv2.waitKeyEx(1)
    if k < 0:
        return ""
    if k == 27:
        return "esc"
    try:
        return {"ㅂ": "q"}.get(chr(k), chr(k).lower())
    except ValueError:
        return ""


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("log", help="teleop.py 기록 (src/logs/teleop_*.csv)")
    ap.add_argument("--list", action="store_true", help="손이 계속 보인 구간만 보여 주고 끝")
    ap.add_argument("--mode", choices=("A", "B", "C"))
    ap.add_argument("--robot", action="store_true", help="실물 REMI")
    ap.add_argument("--sim", action="store_true", help="로봇 없이 가상 REMI (녹화도 가상 화면)")
    ap.add_argument("--start", type=float, default=None, help="기록 시작부터 몇 초 (기본 = 처음 손이 보인 때)")
    ap.add_argument("--end", type=float, default=None, help="기록 시작부터 몇 초까지 (기본 = start + 15)")
    ap.add_argument("--port", default=None, help="로봇 포트 (기본: 자동)")
    ap.add_argument("--cam2", default=None, help="로봇 카메라 번호 / auto / 영상 파일(시험용). --robot 이면 꼭")
    ap.add_argument("--out", default=None, help="결과 폴더 (기본 src/logs/replay_<기록 이름>)")
    ap.add_argument("--no-window", action="store_true", help="화면 창 없이 (시험용)")
    a = ap.parse_args()
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass

    log_path = Path(a.log)
    L = load_log(log_path)
    t_rel = L["t"] - L["t"][0]
    if a.list:
        print(f"{log_path.name}: {L['n']}줄 · {t_rel[-1]:.1f}초 · 방식 {', '.join(sorted(set(map(str, L['mode']))))}")
        print("손이 계속 보인 구간 (기록 시작부터 초):")
        for s, e in segments(t_rel):
            print(f"  {s:6.1f} ~ {e:6.1f}  ({e - s:.1f}초)")
        return
    if not a.mode:
        sys.exit("--mode A / B / C 를 골라요 (구간 먼저 보려면 --list)")
    if a.robot == a.sim:
        sys.exit("--robot (실물) 또는 --sim (가상 REMI) 중 하나를 골라요")
    if a.robot and a.cam2 is None:
        sys.exit("실물이면 로봇 카메라로 녹화해요 → --cam2 auto (또는 번호)")
    if a.mode == "B" and not np.any(L["mode"] == "B"):
        print("⚠️ 이 기록엔 B안으로 보낸 줄이 없어 B안 벌림은 0이에요")

    start = a.start if a.start is not None else segments(t_rel)[0][0] if segments(t_rel) else 0.0
    end = a.end if a.end is not None else start + 15.0
    end = min(end, t_rel[-1])
    if end - start < 1.0:
        sys.exit(f"구간이 너무 짧아요: {start:.1f}~{end:.1f}초")
    T = end - start
    out_dir = Path(a.out) if a.out else HERE / "logs" / f"replay_{log_path.stem}"
    out_dir.mkdir(parents=True, exist_ok=True)
    C = c_angles(L, log_path, out_dir, start, end) if a.mode == "C" else None
    tgt = mode_targets(L, a.mode, C)

    def target_at(tau):
        tq = start + tau
        return {f: (sample(t_rel, tgt[f][0], tq), sample(t_rel, tgt[f][1], tq)) for f in FINGERS}

    # 연결: 카메라 → 로봇
    cam = None
    if a.cam2 is not None:
        if a.cam2 == "auto":
            idx = D.find_robot_camera()
            if idx is None:
                sys.exit("세로 화면 카메라(폰 Camo)를 못 찾았어요 → --cam2 번호 (python src/find_cameras.py)")
            cam = D.CamReader(idx)
        else:
            cam = D.CamReader(int(a.cam2) if a.cam2.isdigit() else a.cam2)
    dev = Robot(a.port) if a.robot else Sim()
    read = TG.SharedReader(TG.make_reader(dev.c, dev.ids)) if a.robot else None
    guards = {f: TG.FingerGuard(FINGER_IDS[f], read, offset=dev.offset, bend_range=(ROBOT_OPEN, CLOSE_MAX[f]),
                                side_max=SIDE_MAX, name=TG.FINGER_KO[f]) for f in FINGERS}
    print(f"{MODE_KO[a.mode]} · 기록 {start:.1f}~{end:.1f}초 ({T:.1f}초) · 손가락 보호: 쥐기 초당 {TG.CLOSE_SPEED:.0f}° · "
          f"옆 {TG.SIDE_SPEED:.0f}° · 앞섬 {TG.LEAD_MAX:.0f}° · 천천히 {TG.START_SPEED:.0f}° · Q = 천천히 펴고 끝")

    # 지금 자세에서 시작
    sent = {f: (ROBOT_OPEN, 0.0) for f in FINGERS}
    if a.robot:
        try:
            p = TG.make_reader(dev.c, dev.ids)()
            sent = {f: TG.from_servo(p[FINGER_IDS[f][0]], p[FINGER_IDS[f][1]], dev.offset, FINGER_IDS[f]) for f in FINGERS}
        except Exception as e:
            print(f"지금 자세를 못 읽었어요 ({e}) — 편 손에서 시작한다고 보고 천천히")

    # 녹화
    stamp = datetime.now().strftime("%m%d_%H%M%S")
    vid_path, js_path, csv_path = (out_dir / f"{a.mode}.mp4", out_dir / f"{a.mode}.json", out_dir / f"{a.mode}.csv")
    writer, size, lost = None, None, 0
    log_f = open(csv_path, "w", newline="", encoding="utf-8")
    log = csv.writer(log_f)
    log.writerow(["t", "phase", "tau"] + [f"{f}_{k}" for f in FINGERS for k in ("tgt_bend", "tgt_side", "sent_bend", "sent_side")])
    show = not a.no_window
    win = f"replay {a.mode}"
    if show:
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)

    first = target_at(0.0)
    phase, t_phase = "prep", time.monotonic()
    for g in guards.values():
        g.soften(t_phase + PREP_MAX + HOLD_SEC)               # 첫 자세로는 천천히
    heat = {f: 0.0 for f in FINGERS}
    cooling = {f: False for f in FINGERS}
    heat_events = []
    rec_t0 = time.monotonic()
    next_send, last_send = rec_t0, rec_t0
    next_frame, vid_t0 = None, None                           # 영상 시간 0 = 첫 장면이 들어온 때
    frames, play_start_frame, play_t0 = 0, None, None
    target = dict(first)
    try:
        while True:
            now = time.monotonic()
            k = read_key(show)
            if k in ("q", "esc") and phase not in ("open",):
                print("Q: 천천히 펴고 끝")
                phase, t_phase = "open", now
                for g in guards.values():
                    g.soften(now + 30.0)

            # ── 단계 ──
            tau = None
            if phase == "prep":
                target = dict(first)
                near = all(abs(sent[f][0] - first[f][0]) < 2 and abs(sent[f][1] - first[f][1]) < 2 for f in FINGERS)
                if near or now - t_phase > PREP_MAX:
                    if not near:
                        print("첫 자세에 다 못 갔지만 시간이 돼서 시작해요 (막힘이면 Q)")
                    phase, t_phase = "hold0", now
            elif phase == "hold0" and now - t_phase >= HOLD_SEC:
                phase, play_t0 = "play", now
                for g in guards.values():
                    g.soft_until = now                        # 재생은 원격조작 속도로
                print("재생 시작")
            if phase == "play":
                tau = now - play_t0
                if tau >= T:
                    phase, t_phase, tau = "hold1", now, T
                    print("재생 끝")
                target = target_at(min(tau, T))
            elif phase == "hold1" and now - t_phase >= HOLD_SEC:
                phase, t_phase = "open", now
                for g in guards.values():
                    g.soften(now + 30.0)
            if phase == "open":
                target = {f: (ROBOT_OPEN, 0.0) for f in FINGERS}

            # ── 20 Hz: 과열 방지 → 손가락 보호 → 로봇 ──
            if now >= next_send:
                step_dt = max(min(now - last_send, 0.2), 1e-3)
                last_send, next_send = now, now + SEND_DT
                cmd = dict(target)
                for f in FINGERS:
                    if cooling[f]:
                        cmd[f] = (ROBOT_OPEN, cmd[f][1])
                        heat[f] = max(0.0, heat[f] - step_dt)
                        cooling[f] = heat[f] > 0.0
                    else:
                        heat[f] = heat[f] + step_dt if sent[f][0] > HOT_DEG else max(0.0, heat[f] - step_dt)   # 실제로 보낸 굽힘 기준
                        if heat[f] > HOT_SEC:
                            cooling[f] = True
                            heat_events.append({"finger": f, "tau": tau})
                            print(f"⚠️ {TG.FINGER_KO[f]}: {HOT_DEG:.0f}° 넘게 쥔 시간이 {HOT_SEC:.0f}초라 펴요 (이 영상은 기록과 달라짐)")
                for f, g in guards.items():
                    sent[f] = g.step(now, step_dt, *sent[f], *cmd[f])
                dev.send(sent)
                log.writerow([f"{now - rec_t0:.3f}", phase, "" if tau is None else f"{tau:.3f}"]
                             + [f"{v:.2f}" for f in FINGERS for v in (*cmd[f], *sent[f])])
                if phase == "open" and all(abs(sent[f][0] - ROBOT_OPEN) < 2 and abs(sent[f][1]) < 2 for f in FINGERS):
                    if now - t_phase > 0.5:
                        break

            # ── 30 fps 녹화 (밀리면 같은 장면을 한 번 더 = 시간이 늘 실제와 같게) ──
            if next_frame is None or now >= next_frame:
                if cam is not None:
                    img = cam.latest()[0]
                    if img is None:
                        lost += 1
                else:
                    img = dev.frame(f"virtual REMI ({a.mode})")
                if img is not None and size is None:
                    size = (img.shape[1], img.shape[0])
                    writer = cv2.VideoWriter(str(vid_path), cv2.VideoWriter_fourcc(*"mp4v"), FPS, size)
                    vid_t0 = next_frame = now
                if writer is not None:
                    shot = img if img is not None else np.zeros((size[1], size[0], 3), np.uint8)
                    if shot.shape[:2] != (size[1], size[0]):
                        shot = cv2.resize(shot, size)
                    while next_frame <= now:
                        writer.write(shot)
                        frames += 1
                        next_frame += 1.0 / FPS
                else:
                    next_frame = now + 1.0 / FPS
                if show and img is not None:
                    view = cv2.resize(img, (int(img.shape[1] * 640 / img.shape[0]), 640))
                    txt = f"{a.mode} {phase}" + (f" {tau:.1f}/{T:.1f}s" if tau is not None else "") + "  Q=stop"
                    cv2.putText(view, txt, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4, cv2.LINE_AA)
                    cv2.putText(view, txt, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (60, 220, 60), 2, cv2.LINE_AA)
                    cv2.imshow(win, view)
            time.sleep(0.002)
    finally:
        try:
            dev.send(sent)
            time.sleep(0.3)
        finally:
            dev.torque_off()
        if writer is not None:
            writer.release()
        if cam is not None:
            cam.close()
        log_f.close()
        if show:
            cv2.destroyAllWindows()
    if play_t0 is not None and vid_t0 is not None:
        play_start_frame = (play_t0 - vid_t0) * FPS           # 영상에서 재생이 시작된 장면 번호 (소수)
    meta = {"log": str(log_path.resolve()), "mode": a.mode, "start": start, "end": end, "duration": T, "fps": FPS,
            "play_start_frame": play_start_frame, "frames": frames, "lost_frames": lost, "size": size,
            "robot": bool(a.robot), "cam2": a.cam2, "heat_events": heat_events,
            "guard_blocks": {f: g.blocks for f, g in guards.items()}, "made": stamp,
            "guard": {"close": TG.CLOSE_SPEED, "open": TG.OPEN_SPEED, "side": TG.SIDE_SPEED, "lead": TG.LEAD_MAX}}
    js_path.write_text(json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8")
    full = play_start_frame is not None and frames >= play_start_frame + T * FPS
    print(f"녹화 → {vid_path} ({frames}장" + (f", 로봇 카메라 끊김 {lost}장" if lost else "") + ")"
          + ("" if full else " · ⚠️ 재생을 끝까지 못 찍음 (중간에 끝냄) → 다시 찍기"))
    print("손가락 보호 막힘: " + " · ".join(f"{TG.FINGER_KO[f]} {g.blocks}번" for f, g in guards.items())
          + (f" · 과열로 편 손가락 {len(heat_events)}번" if heat_events else ""))


if __name__ == "__main__":
    main()
