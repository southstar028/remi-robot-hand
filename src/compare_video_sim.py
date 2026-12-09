"""리타게팅 A안, B안, C안을 MuJoCo 가상 REMI 로 나란히 (sim2sim: MediaPipe 21점 → 리타게팅 → MuJoCo) → 발표용 mp4

왜 (11/30): 리타게팅이 하는 일은 "MediaPipe 손 21점 → REMI 관절 각도"다. 방식 차이만 보려면 같은 모델(MuJoCo REMI) 위에서 본다.
    실물 다시 틀기(compare_replay_robot.py + compare_video_real.py)는 손가락 보호(속도, 앞섬 제한), 서보 지연, 카메라 멈칫이 섞인다
    = sim2real 문제라 따로 본다. 실물에선 안전장치 때문에 B안 집기가 오히려 못나 보였다.
입력: teleop.py 기록 (R 키)의 손 21점(실제 크기, 화면 좌표)과 그 기록의 O, F 보정값(.json).
  A안, B안 = 손 21점을 teleop.Retargeter 에 처음부터 다시 넣어 계산 (손가락 보호와 과열 방지는 뺌)
      기록의 B안 벌림(sent_abd_deg)은 손가락 보호(옆 초당 60°)를 거친 값이라 그대로 쓰면 B안에만 안전장치가 섞인다.
      다시 계산해서 공통 출력 단계까지 거친 굽힘이 기록의 a_deg, b_deg 와 맞는지 매번 확인해서 출력한다 (11/30 기록: 최대 1°)
  C안 = 손 21점으로 제작사 공식 방식(retarget_pollen_ik, mink IK)을 다시 계산 (compare_replay_robot 와 같은 계산, 같은 캐시)
  출력 다듬기(화면 밖 손가락 유지, 다시 보인 뒤 연결, 초당 400° 제한)는 기본으로 아무도 안 거친다 (--stage none, 11/30).
      11/20, 11/30 기록에선 화면 밖, 다시 연결이 한 번도 안 일어났고 400° 제한만 B안을 최대 60° 늦췄다. --stage ab = 실시간과 같게
  세 방식 모두 관절 범위(굽힘 −30~85°, 엄지 65°, 벌림 ±20°)로만 자르고, 손가락 보호와 과열 방지는 거치지 않는다.
  기록 시각 그대로 30 fps 로 MuJoCo 에 넣고(장면마다 1/30초 물리 계산), 손바닥 쪽 카메라로 그린다.
  칸마다 엄지 검지 손끝 점 간격(mm)을 시뮬에서 재서 적는다. 20 mm 이하 = 닿음 (compare_retargeting 와 같은 기준, 손끝 점은 껍데기 안쪽)
  ⚠️ 시뮬 손에는 충돌 모양이 없어 손가락이 서로 겹쳐 보일 수 있다 → 닿았는지는 숫자로 말한다
  사람 손 칸 (11/30): 기록 옆에 <기록>_cam.mp4 (teleop.py / teleop.py --save-cam) 가 있으면 웹캠 원본을
      구간 전체 손 범위로 고정해서 잘라 넣고 손 인식 21점을 얇게 겹쳐 그린다 (--hand-view overlay, 기본).
      video = 원본만, skeleton = 예전처럼 흰 칸에 21점만. 웹캠 원본이 없으면 skeleton.

  py -3.12 src/compare_video_sim.py src/logs/teleop_1130_192309.csv --start 13 --end 28
  py -3.12 src/compare_video_sim.py <기록.csv> --list            손이 계속 보인 구간만 보기
결과: src/logs/sim_<기록 이름>_<시작>_<끝>/abc_sim.mp4 (H.264), abc_sim_poster.png, abc_sim.csv (장면마다 각도, 간격), abc_sim.json (요약)
"""
import argparse
import csv
import json
import shutil
import subprocess
import sys
from pathlib import Path

import cv2
import mujoco
import numpy as np
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import finger_guard as TG  # noqa: E402
from compare_video_real import CONN, GREEN, GREY, INK, fit, font, footer, hand_panel, header  # noqa: E402
from compare_replay_robot import (CLOSE_MAX, FINGER_IDS, FINGERS, ROBOT_OPEN, SIDE_MAX, c_angles, load_log,  # noqa: E402
                        mode_targets, sample, segments)
from remi_sim import SimRemi  # noqa: E402

LABEL = {"A": ("A안", "사람 손가락이 굽은 정도를\n로봇 손가락에 그대로 옮김"),          # 12/1: "손끝+집기" 같은 줄임말 대신 풀어 씀
         "B": ("B안", "로봇 손끝을 사람 손끝 자리에 맞춤\n사람이 집으면 로봇 엄지와 검지도 붙임"),
         "C": ("C안", "제작사 공식 방식\n손끝이 가리키는 방향을 따라감")}
LABEL_EN = {"A": ("A  joint angles", "copies how much each human finger\nbends onto the robot finger"),   # --en
            "B": ("B  fingertip positions", "puts robot fingertips where the human's are;\nthumb and index meet when you pinch"),
            "C": ("C  vendor IK (Pollen)", "official AmazingHand webcam demo:\nfollows fingertip direction vectors")}
TOUCH_R = 20.0            # 로봇 손끝 점 간격 이 아래 = 닿음 (compare_retargeting.TOUCH_R)
TOUCH_H, SHAPE_DEG = 25.0, 27.5   # 사람이 붙였다고 보는 간격, 집기 손 모양 = 중지 약지 A안 각도가 이 아래 (compare_retargeting 와 같음)
FPS = 30


class SimHand:
    """가상 REMI 하나 (방식 하나). 굽힘, 벌림 → 서보 각도 → 1/30초 물리 계산 → 그림, 엄지 검지 간격"""

    def __init__(self, size, zoom=1.0):
        self.s = SimRemi(size=size)
        self.s.cam.distance /= zoom
        m = self.s.m
        self.n_step = max(1, int(round(1.0 / FPS / m.opt.timestep)))
        self.tip_i, self.tip_t = m.site("tip1").id, m.site("tip4").id     # finger1 = 검지, finger4 = 엄지

    def set(self, tgt):
        for f in FINGERS:
            for sid, a in zip(FINGER_IDS[f], TG.to_servo(*tgt[f], {}, FINGER_IDS[f])):
                self.s.write_goal_position(sid, np.deg2rad(a))

    def step(self, seconds=None):
        n = self.n_step if seconds is None else max(1, int(round(seconds / self.s.m.opt.timestep)))
        for _ in range(n):
            mujoco.mj_step(self.s.m, self.s.d)

    def gap_mm(self):
        d = self.s.d
        return float(np.linalg.norm(d.site_xpos[self.tip_i] - d.site_xpos[self.tip_t]) * 1000.0)

    def angles(self):
        """지금 실제 (굽힘, 벌림) — 서보 관절 각도에서"""
        q = {sid: np.rad2deg(self.s.read_present_position(sid)[0]) for f in FINGERS for sid in FINGER_IDS[f]}
        return {f: TG.from_servo(q[FINGER_IDS[f][0]], q[FINGER_IDS[f][1]], {}, FINGER_IDS[f]) for f in FINGERS}

    def render(self, mirror):
        r = self.s.r
        r.update_scene(self.s.d, camera=self.s.cam)
        img = cv2.cvtColor(r.render(), cv2.COLOR_RGB2BGR)
        return np.ascontiguousarray(cv2.flip(img, 1)) if mirror else img


class CamVideo:
    """teleop --save-cam 의 <기록>_cam.mp4 + _cam.csv (장면마다 시각 t, 기록 csv 의 t 와 같은 기준).
    at(t) = 그 시각에 가장 가까운 장면. 영상은 앞으로만 읽고, 뒤로 가야 하면 그 장면으로 건너뜀"""

    def __init__(self, mp4, times_csv):
        self.t = np.loadtxt(times_csv, delimiter=",", skiprows=1, usecols=1, ndmin=1)
        self.cap = cv2.VideoCapture(str(mp4))
        if not self.cap.isOpened() or not len(self.t):
            raise IOError(f"{Path(mp4).name} 을 못 열었어요")
        self.W = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.H = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.k, self.img = -1, None

    def at(self, t):
        j = int(np.argmin(np.abs(self.t - t)))
        if j < self.k:
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, j)
            self.k = j - 1
        while self.k < j:
            ok, img = self.cap.read()
            if not ok:                                   # 영상이 csv 보다 짧으면 마지막 장면 유지
                break
            self.k, self.img = self.k + 1, img
        return self.img, float(self.t[min(j, len(self.t) - 1)])


def cam_crop(norm_sel, W, H, pad=0.18, min_frac=0.45):
    """구간 전체 손 범위(화면 좌표 0~1, 원래 카메라) → 고정 자르기 상자 (x0, y0, x1, y1) 픽셀. 정사각형, 화면 안으로 밀어 넣음"""
    x = norm_sel[:, :, 0] * W
    y = norm_sel[:, :, 1] * H
    bx0, bx1, by0, by1 = np.nanmin(x), np.nanmax(x), np.nanmin(y), np.nanmax(y)
    cx, cy = (bx0 + bx1) / 2, (by0 + by1) / 2
    side = max(bx1 - bx0, by1 - by0) * (1 + 2 * pad)
    side = min(max(side, min_frac * H), W, H)
    x0 = int(round(min(max(cx - side / 2, 0), W - side)))
    y0 = int(round(min(max(cy - side / 2, 0), H - side)))
    return x0, y0, x0 + int(round(side)), y0 + int(round(side))


def cam_panel(img, crop, P, pts=None, mirror=False):
    """웹캠 장면을 crop 으로 잘라 P×P 칸에. pts = 화면 좌표 21점 (0~1, 원래 카메라) 이면 그 위에 얇게 겹쳐 그림"""
    out = np.full((P, P, 3), 255, np.uint8)
    if img is None:
        return out
    x0, y0, x1, y1 = crop
    sub = img[y0:y1, x0:x1]
    if mirror:
        sub = cv2.flip(sub, 1)
    cw, ch = sub.shape[1], sub.shape[0]
    s = min(P / cw, P / ch)
    r = cv2.resize(sub, (max(1, int(cw * s)), max(1, int(ch * s))), interpolation=cv2.INTER_AREA)
    oy, ox = (P - r.shape[0]) // 2, (P - r.shape[1]) // 2
    out[oy:oy + r.shape[0], ox:ox + r.shape[1]] = r
    if pts is not None:
        H, W = img.shape[:2]
        Q = []
        for px, py in pts[:, :2]:
            u = px * W - x0
            Q.append((int(ox + s * ((cw - u) if mirror else u)), int(oy + s * (py * H - y0))))
        for a_, b_ in CONN:
            cv2.line(out, Q[a_], Q[b_], (40, 40, 40), 5, cv2.LINE_AA)
            cv2.line(out, Q[a_], Q[b_], (255, 255, 255), 2, cv2.LINE_AA)
        for i, q in enumerate(Q):
            big = i in (4, 8)                                # 엄지 끝, 검지 끝 = 녹색 (칸 아래 간격과 같은 두 점)
            cv2.circle(out, q, 8 if big else 4, (40, 40, 40), -1, cv2.LINE_AA)
            cv2.circle(out, q, 6 if big else 3, GREEN[::-1] if big else (255, 255, 255), -1, cv2.LINE_AA)
    return out


def stage_c(L, C):
    """C안에도 공통 출력 단계를 똑같이 (--stage all): 굽힘은 OutputStage, 벌림은 초당 400° 제한. 계산한 구간(nan 아닌 줄)만"""
    import teleop as RB
    ok = np.where(np.isfinite(C["Index"][0]))[0]
    out = {f: (C[f][0].copy(), C[f][1].copy()) for f in FINGERS}
    if not len(ok):
        return out
    st, side = RB.OutputStage(), {f: 0.0 for f in FINGERS}
    prev = L["t"][ok[0]] - 1.0 / FPS
    for i in ok:
        dt = min(max(L["t"][i] - prev, 1e-3), 0.2)
        prev = L["t"][i]
        seen = RB.seen_fingers(L["norm"][i])
        o = st({f: C[f][0][i] for f in FINGERS}, seen, dt)
        for f in FINGERS:
            side[f] = RB.step_toward(side[f], C[f][1][i] if f in seen else side[f], dt)
            out[f][0][i], out[f][1][i] = o[f], side[f]
    return out


def pure_ab(L, log_path, stage=True, keep=None):
    """손 21점 → teleop 의 A안, B안 계산을 기록 처음부터 다시 (O, F 보정값은 기록 옆 json).
    stage=True: 공통 출력 단계(화면 밖 손가락 유지, 다시 보이면 천천히 연결, 초당 400°)까지 실시간과 같이.
    stage=False: 리타게팅 계산 그대로 (rt.a, rt.b, rt.b_abd). 손가락 보호와 과열 방지는 둘 다 뺀다.
    → ({손가락: (굽힘[n], 벌림[n])} A안, B안, 기록과의 굽힘 차이 최대 ° (늘 공통 출력 단계를 거친 값으로 비교))"""
    from types import SimpleNamespace
    import teleop as RB
    import fingertip_table
    js = Path(log_path).with_suffix(".json")
    if not js.exists():
        sys.exit(f"{js.name} (O, F 보정값)이 없어 A안, B안을 다시 계산할 수 없어요")
    meta = json.loads(js.read_text(encoding="utf-8"))
    RB.ABD_CONVERGE_MAX = 2 * RB.ABD_MAX                 # 실시간 기본 = 이웃 모임 한도 없음 (--abd-limit 안 씀)
    RB.A.OPEN_DEG.update(meta["open_deg"])
    RB.A.FIST_DEG.update(meta["fist_deg"])
    rt = RB.Retargeter(RB.HandModel(fingertip_table.load()), abd=meta.get("abd", True))
    for f, v in meta["b_open_dir"].items():
        rt.human_open[f] = np.array(v)
    rt.R = {f: RB.rot_from_to(rt.human_open[f], rt.m.open_dir[f]) for f in RB.LONG}
    rt.spread_ref = meta.get("thumb_spread_ref_deg", rt.spread_ref)
    stage = {"A": RB.OutputStage(), "B": RB.OutputStage()}
    side = {f: 0.0 for f in FINGERS}
    n = L["n"]
    A_ = {f: (np.zeros(n), np.zeros(n)) for f in FINGERS}
    B_ = {f: (np.zeros(n), np.zeros(n)) for f in FINGERS}
    chk = {m: {f: np.zeros(n) for f in FINGERS} for m in "AB"}    # 기록과 맞춰 보기용 (공통 출력 단계 거친 굽힘)
    W = L["world"] / 1000.0
    prev = L["t"][0] - 1.0 / FPS
    for i in range(n):
        dt = min(max(L["t"][i] - prev, 1e-3), 0.2)
        prev = L["t"][i]
        seen = RB.seen_fingers(L["norm"][i])
        rt.update([SimpleNamespace(x=p[0], y=p[1], z=p[2]) for p in W[i]], dt, seen)
        oa, ob = stage["A"](rt.a, seen, dt), stage["B"](rt.b, seen, dt)
        for f in FINGERS:
            side[f] = RB.step_toward(side[f], rt.b_abd[f] if (rt.abd_on and f in seen) else side[f], dt)
            chk["A"][f][i], chk["B"][f][i] = oa[f], ob[f]
            if stage:
                A_[f][0][i], B_[f][0][i], B_[f][1][i] = oa[f], ob[f], side[f]
            else:
                A_[f][0][i], B_[f][0][i] = rt.a[f], rt.b[f]
                B_[f][1][i] = rt.b_abd[f] if rt.abd_on else 0.0
    # 맞춰 보기: 처음 몇 초는 실시간 쪽이 R 누르기 전부터 돌던 평균이라 다르다 (12/1 기록 13 fps 에서 7초까지)
    # → keep (영상 구간) 이 있으면 그 구간에서만, 없으면 처음 30줄만 뺌
    if keep is None:
        keep = np.arange(n) >= min(30, n // 10)
    diff = max(float(np.nanmax(np.abs(chk["A"][f] - L[f"{f}_a_deg"])[keep])) for f in FINGERS)
    diff = max(diff, max(float(np.nanmax(np.abs(chk["B"][f] - L[f"{f}_b_deg"])[keep])) for f in FINGERS))
    clip = {}
    for name, T_ in (("A", A_), ("B", B_)):
        clip[name] = {f: (np.clip(T_[f][0], ROBOT_OPEN, CLOSE_MAX[f]), np.clip(T_[f][1], -SIDE_MAX, SIDE_MAX))
                      for f in FINGERS}
    return clip["A"], clip["B"], diff


def readout(widths, items, height=64):
    """칸마다 한 줄 (글자, 색) — 사람 칸은 사람 간격, 로봇 칸은 로봇 간격"""
    img = Image.new("RGB", (sum(widths), height), "white")
    d = ImageDraw.Draw(img)
    x = 0
    for w, (text, color, bold) in zip(widths, items):
        d.text((x + 18, 14), text, font=font(28, bold), fill=color)
        x += w
    return cv2.cvtColor(np.array(img), cv2.COLOR_RGB2BGR)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("log", help="teleop.py 기록 (src/logs/teleop_*.csv)")
    ap.add_argument("--list", action="store_true", help="손이 계속 보인 구간만 보여 주고 끝")
    ap.add_argument("--start", type=float, default=None, help="기록 시작부터 몇 초 (기본 = 처음 손이 보인 때)")
    ap.add_argument("--end", type=float, default=None, help="몇 초까지 (기본 = 기록 끝)")
    ap.add_argument("--modes", default="A,B,C")
    ap.add_argument("--out", default=None, help="결과 폴더 (기본 src/logs/sim_<기록>_<시작>_<끝>)")
    ap.add_argument("--panel", type=int, default=640, help="칸 크기(픽셀, 정사각형)")
    ap.add_argument("--zoom", type=float, default=1.35, help="가상 REMI 확대 (remi_sim 기본 카메라 대비)")
    ap.add_argument("--stage", choices=("none", "ab", "all"), default="none",
                    help="출력 다듬기(화면 밖 손가락 유지, 다시 보인 뒤 연결, 초당 400° 제한)를 누구에게: "
                         "none = 아무도 (리타게팅 계산 그대로, 기본) · ab = A안, B안만 (실시간 원격조작과 같음) · all = 세 방식 모두")
    ap.add_argument("--lead", type=float, default=0.5, help="앞뒤로 붙일 초 (첫, 마지막 자세 유지)")
    ap.add_argument("--mirror", action="store_true", help="사람 손과 가상 REMI 를 둘 다 거울로 (기본 = 웹캠 원래 방향, 11/30)")
    ap.add_argument("--no-hand", action="store_true", help="사람 손 칸 빼기")
    ap.add_argument("--en", action="store_true", help="English labels (README video)")
    ap.add_argument("--hand-view", choices=("auto", "overlay", "video", "skeleton"), default="auto",
                    help="사람 손 칸: overlay = 웹캠 원본 + 21점 겹침, video = 웹캠 원본만, skeleton = 흰 칸에 21점만. "
                         "auto = <기록>_cam.mp4 가 있으면 overlay, 없으면 skeleton")
    ap.add_argument("--crop-pad", type=float, default=0.18, help="웹캠 자르기: 손 범위 바깥 여유 (손 크기 대비)")
    ap.add_argument("--cam-aspect", type=float, default=4 / 3, help="웹캠 가로/세로 (640x480 = 4/3)")
    ap.add_argument("--note", default=None, help="아래 설명줄 (기본: 시뮬, 기록 날짜, 안전장치 없음)")
    a = ap.parse_args()
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass

    log_path = Path(a.log)
    L = load_log(log_path)
    t_rel = L["t"] - L["t"][0]
    if a.list:
        print(f"{log_path.name}: {L['n']}줄, {t_rel[-1]:.1f}초")
        for s, e in segments(t_rel):
            print(f"  {s:6.1f} ~ {e:6.1f}  ({e - s:.1f}초)")
        return
    segs = segments(t_rel)
    start = a.start if a.start is not None else (segs[0][0] if segs else 0.0)
    end = min(a.end if a.end is not None else t_rel[-1], t_rel[-1])
    if end - start < 1.0:
        sys.exit(f"구간이 너무 짧아요: {start:.1f}~{end:.1f}초")
    T = end - start
    modes = [m.strip().upper() for m in a.modes.split(",")]
    out_dir = Path(a.out) if a.out else HERE / "logs" / f"sim_{log_path.stem}_{start:g}_{end:g}"
    out_dir.mkdir(parents=True, exist_ok=True)

    # 방식마다 목표 (굽힘, 벌림) — C안 계산은 compare_replay_robot 와 같은 캐시 폴더를 같이 씀
    cache_dir = HERE / "logs" / f"replay_{log_path.stem}"
    if "C" in modes:
        cache_dir.mkdir(parents=True, exist_ok=True)
    C = c_angles(L, log_path, cache_dir, start, end) if "C" in modes else None
    tgt = {}
    if "A" in modes or "B" in modes:
        keep = (t_rel >= max(start, 8.0)) & (t_rel <= end)
        tgt["A"], tgt["B"], diff = pure_ab(L, log_path, stage=a.stage != "none", keep=keep if keep.any() else None)
        print(f"A안, B안: 손 21점으로 다시 계산 (손가락 보호 없이, 출력 다듬기 {'거침' if a.stage != 'none' else '없이'}). "
              f"출력 다듬기 거친 굽힘이 기록과 (이 구간, 기록 8초 뒤) 최대 {diff:.1f}° 차이"
              + ("" if diff <= 2.0 else " ⚠️ 2° 넘음 → 그 뒤 B안 코드가 바뀌었거나 기록 중 보정을 다시 했을 수 있어요"))
    if "C" in modes:
        tgt["C"] = mode_targets(L, "C", stage_c(L, C) if a.stage == "all" else C)
        print(f"C안: 출력 다듬기 {'거침' if a.stage == 'all' else '없이'}")
    tgt = {m: tgt[m] for m in modes}

    def target_at(m, tq):
        return {f: (sample(t_rel, tgt[m][f][0], tq), sample(t_rel, tgt[m][f][1], tq)) for f in FINGERS}

    lead = int(round(a.lead * FPS))
    n_play = int(round(T * FPS))
    N = n_play + 2 * lead
    P = a.panel

    hands = {m: SimHand(P, a.zoom) for m in modes}
    for m in modes:                                    # 첫 자세에서 1초 기다려 시작 (펴진 손에서 확 움직이지 않게)
        hands[m].set(target_at(m, start))
        hands[m].step(1.0)

    show_hand = not a.no_hand
    cam_mp4 = log_path.with_name(log_path.stem + "_cam.mp4")
    if cam_mp4.exists():                                 # 웹캠 원본이 있으면 가로/세로 비율은 그 영상에서 (1280x720 이면 16/9)
        _c = cv2.VideoCapture(str(cam_mp4))
        if _c.isOpened() and _c.get(cv2.CAP_PROP_FRAME_HEIGHT) > 0:
            a.cam_aspect = _c.get(cv2.CAP_PROP_FRAME_WIDTH) / _c.get(cv2.CAP_PROP_FRAME_HEIGHT)
        _c.release()
    xy = L["norm"][:, :, :2].copy()
    xy[:, :, 0] = (1.0 - xy[:, :, 0] if a.mirror else xy[:, :, 0]) * a.cam_aspect
    sel = (t_rel >= start - 0.5) & (t_rel <= end + 0.5)
    box = (np.nanmin(xy[sel, :, 0]), np.nanmin(xy[sel, :, 1]), np.nanmax(xy[sel, :, 0]), np.nanmax(xy[sel, :, 1]))
    human_gap = np.array([float(v) for v in L.get("human_pinch_mm", np.full(L["n"], np.nan))]) \
        if "human_pinch_mm" in L else None
    if human_gap is None:                                # load_log 은 이 열을 안 읽음 → 직접
        with open(log_path, encoding="utf-8") as fh:
            rows = list(csv.DictReader(fh))
        human_gap = np.array([float(r["human_pinch_mm"]) if r.get("human_pinch_mm") not in (None, "") else np.nan
                              for r in rows])

    view, cam = a.hand_view, None
    if show_hand and view != "skeleton":
        if cam_mp4.exists() and cam_mp4.with_suffix(".csv").exists():
            cam = CamVideo(cam_mp4, cam_mp4.with_suffix(".csv"))
            view = "overlay" if view == "auto" else view
            crop = cam_crop(L["norm"][sel], cam.W, cam.H, a.crop_pad)
            print(f"사람 손 칸: 웹캠 원본 {cam_mp4.name} ({cam.W}x{cam.H}, {len(cam.t)}장) → 자르기 {crop}"
                  + (" + 21점 겹침" if view == "overlay" else ""))
        elif view == "auto":
            view = "skeleton"
        else:
            sys.exit(f"{cam_mp4.name} 이 없어요 → 녹화할 때 teleop.py --save-cam, 아니면 --hand-view skeleton")
    hand_sub = {"overlay": "웹캠 영상 위에\n손 인식 점 21개", "video": "웹캠 영상",
                "skeleton": "손 인식 점 21개\n(웹캠 기록)"}.get(view, "")
    if a.en:
        hand_sub = {"overlay": "webcam + 21 hand landmarks\n(MediaPipe)", "video": "webcam",
                    "skeleton": "21 hand landmarks\n(webcam log)"}.get(view, "")

    widths = ([P] if show_hand else []) + [P] * len(modes)
    LB = LABEL_EN if a.en else LABEL
    labels = ([("Human hand" if a.en else "사람 손", hand_sub, INK)] if show_hand else []) + \
             [(LB[m][0], LB[m][1], GREEN if m == "B" else INK) for m in modes]
    head = header(widths, labels, height=140)              # 설명 두 줄
    stem = log_path.stem.split("_")
    day = (f"{int(stem[-2][:2])}/{int(stem[-2][2:])}"          # <이름>_MMDD_HHMMSS (teleop_ · 옛 teleop_ 둘 다)
           if len(stem) > 2 and stem[-2].isdigit() and len(stem[-2]) == 4 else "")
    note = a.note or (f"MuJoCo 가상 REMI. {day} 웹캠 기록 하나를 세 방식에 똑같이 넣음. "
                      + ("리타게팅 계산 그대로, 속도 제한과 안전장치 없음 (실물이 아님)" if a.stage == "none" else
                         "출력 다듬기까지 거침, 안전장치 없음 (실물이 아님)"))
    if a.en and not a.note:
        note = (f"MuJoCo virtual REMI. One webcam recording ({day}) fed identically to all three methods. "
                + ("Raw retargeting output: no speed limits, no safety layer (simulation, not the real robot)"
                   if a.stage == "none" else "With output smoothing, no safety layer (simulation, not the real robot)"))
    foot = footer(sum(widths), note)
    W = sum(widths) - sum(widths) % 2
    H0 = head.shape[0] + P + 64 + foot.shape[0]
    H = H0 - H0 % 2

    out = out_dir / "abc_sim.mp4"
    tmp = out.with_name("abc_sim_tmp.mp4")
    vw = cv2.VideoWriter(str(tmp), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H))
    rec = open(out_dir / "abc_sim.csv", "w", newline="", encoding="utf-8")
    log = csv.writer(rec)
    log.writerow(["sec", "t_log", "human_gap_mm", "pinch_shape"] +
                 [f"{m}_{k}" for m in modes for k in ["gap_mm"] + [f"{f}_{x}" for f in FINGERS for x in ("bend", "side")]])
    gaps = {m: [] for m in modes}
    pinch_rows = []
    poster, poster_score = None, None
    for i in range(N):
        tau = min(max((i - lead) / FPS, 0.0), T)
        tq = start + tau
        j = int(np.argmin(np.abs(t_rel - tq)))
        seen = abs(t_rel[j] - tq) < 0.3 and not np.any(np.isnan(xy[j]))
        cols, items, row_g = [], [], {}
        if show_hand and cam is not None:
            img, t_img = cam.at(L["t"][0] + tq)
            near = seen and abs(L["t"][j] - t_img) < 0.05    # 21점은 그 장면에서 잰 것일 때만 겹침
            cols.append(cam_panel(img, crop, P, L["norm"][j] if (view == "overlay" and near) else None, a.mirror))
        elif show_hand:
            cols.append(hand_panel(xy[j], P, P, box, seen))
        if show_hand:
            hg = human_gap[j] if seen else np.nan
            if a.en:
                items.append((f"human thumb-index {hg:.0f} mm" if np.isfinite(hg) else "hand lost", INK, False))
            else:
                items.append((f"사람 엄지 검지 {hg:.0f} mm" if np.isfinite(hg) else "사람 손 놓침", INK, False))
        for m in modes:
            hands[m].set(target_at(m, tq))
            hands[m].step()
            g = hands[m].gap_mm()
            row_g[m] = g
            cols.append(fit(hands[m].render(a.mirror), P, P))
            hit = g <= TOUCH_R
            items.append(((f"thumb-index {g:.1f} mm" + ("  touch" if hit else "")) if a.en else
                          (f"엄지 검지 {g:.1f} mm" + ("  닿음" if hit else "")), GREEN if hit else INK, hit))
        frame = np.vstack([head, np.hstack(cols), readout(widths, items), foot])[:H, :W]
        sec = max(0.0, (i - lead) / FPS)
        cv2.putText(frame, f"{int(sec // 60)}:{sec % 60:04.1f}", (W - 130, H - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                    GREY[::-1], 2, cv2.LINE_AA)
        for k in range(1, len(widths)):
            x = sum(widths[:k])
            cv2.line(frame, (x, head.shape[0]), (x, head.shape[0] + P + 64), (210, 210, 210), 1)
        vw.write(frame)

        shape = bool(L["Middle_a_deg"][j] < SHAPE_DEG and L["Ring_a_deg"][j] < SHAPE_DEG)
        pinch = seen and shape and human_gap[j] <= TOUCH_H
        if lead <= i < lead + n_play:
            for m in modes:
                gaps[m].append(row_g[m])
            if pinch:
                pinch_rows.append([row_g[m] for m in modes])
            if pinch and "B" in modes:                   # 미리보기 = 사람이 붙인 장면 중 B안이 가장 가까운 때
                score = row_g["B"]
                if poster_score is None or score < poster_score:
                    poster, poster_score = frame.copy(), score
        ang = {m: hands[m].angles() for m in modes}
        log.writerow([f"{sec:.3f}", f"{tq:.3f}", f"{human_gap[j]:.1f}" if seen else "", int(shape)] +
                     [v for m in modes for v in [f"{row_g[m]:.1f}"] + [f"{x:.1f}" for f in FINGERS for x in ang[m][f]]])
        if i == lead + n_play // 2 and poster is None:
            mid = frame.copy()
    vw.release()
    rec.close()

    ff = shutil.which("ffmpeg")
    if ff:
        subprocess.run([ff, "-v", "error", "-y", "-i", str(tmp), "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20",
                        "-movflags", "+faststart", str(out)], check=True)
        tmp.unlink()
    else:
        tmp.replace(out)
        print("⚠️ ffmpeg 가 없어 mp4v 그대로 저장 (파워포인트에서 안 열리면 H.264 로 변환)")
    cv2.imwrite(str(out_dir / "abc_sim_poster.png"), poster if poster is not None else mid)

    pr = np.array(pinch_rows) if pinch_rows else np.zeros((0, len(modes)))
    summary = {"log": str(log_path.resolve()), "start": start, "end": end, "fps": FPS, "modes": modes,
               "hand_view": view if show_hand else None,
               "safety": "없음 (관절 범위로만 자름)", "touch_mm": TOUCH_R,
               "all": {m: {"gap_mean_mm": float(np.mean(gaps[m])), "gap_min_mm": float(np.min(gaps[m]))} for m in modes},
               "pinch_frames": int(len(pr)),
               "pinch": {m: {"gap_mean_mm": float(np.mean(pr[:, k])) if len(pr) else None,
                             "touch_pct": float(100 * np.mean(pr[:, k] <= TOUCH_R)) if len(pr) else None}
                         for k, m in enumerate(modes)}}
    (out_dir / "abc_sim.json").write_text(json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"→ {out} ({W}x{H}, {N / FPS:.1f}초), 미리보기 abc_sim_poster.png")
    if len(pr):
        print(f"사람이 엄지 검지를 붙인 장면 {len(pr)}장 (1/30초): " + ", ".join(
            f"{m}안 평균 {summary['pinch'][m]['gap_mean_mm']:.1f} mm, 닿음 {summary['pinch'][m]['touch_pct']:.0f}%" for m in modes))
    else:
        print("이 구간엔 사람이 엄지 검지를 붙인 장면이 없어요")


if __name__ == "__main__":
    main()
