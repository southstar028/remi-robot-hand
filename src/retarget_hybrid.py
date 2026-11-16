"""리타게팅 B안 (시험판) — 손끝 위치 맞추기. 가상 REMI 전용 (--robot 없음)

실행 (레포 폴더, 가상환경 켠 상태):
  python tracking/retarget_hybrid.py         웹캠 + 가상 REMI. 처음 한 번은 손끝 표를 만드느라 10초쯤 걸림
  python tracking/retarget_hybrid.py --rebuild 손끝 표 다시 만들기 (sim 모델을 바꿨을 때)
  python tracking/retarget_hybrid.py --sim     위와 같음 (항상 가상 REMI. retarget_a.py 처럼 --sim 을 붙여도 됨)
  --cam 1 = 외장 웹캠

키 (창을 클릭한 뒤, 한글 입력이어도 됨):
  F → O 순서로 처음에 한 번씩 (3초 뒤 기억, 오른손)
    F = 주먹: 손바닥 방향 확인 + 내 주먹 = 로봇 다 쥔 자세(+85°)
    O = 쫙 편 손: 내 편 손 = 로봇 다 편 자세(−30°)
    (MediaPipe 는 쫙 편 손가락도 조금 굽은 걸로 봐서, O 없으면 가상 손이 끝까지 안 펴짐)
  M = 가상 손을 A안 ↔ B안 으로 바꿔 보기 (비교용)
  0~9 = 지금 하는 시험 번호 표시 → 기록 파일 'test' 열 (한 번 녹화로 여러 시험)
  R = 기록 시작/끝 → tracking/logs/retarget_b_*.csv (A·B 결과 + 손 21점 좌표 → 나중에 A/B 비교)
  A / D = 화면 돌리기 · Q / ESC = 종료

방식 (A안과 차이):
  A안 = 손가락 굽힘 정도(각도 합)를 맞춤. B안 = 손끝 위치를 맞춤
  1) 처음에 가상 REMI를 굽힘 −30~85° × 벌림 −30~30° 로 움직여 보며 손끝 위치 표를 만듦 (tip_table_hybrid.npz)
  2) 매 프레임 사람 손끝을 손바닥 기준 좌표로 바꾸고 손가락 길이로 나눔 → 손 크기와 상관없게
  3) 표에서 사람 손끝과 가장 가까운 (굽힘, 벌림) 을 고름 + 이전 각도에서 크게 튀지 않게 벌점
  4) 서보 2개: 모터1 = 굽힘 + 벌림, 모터2 = −굽힘 + 벌림 (A안과 같은 공식). 벌림도 실제로 씀
  떨림: 표 칸 사이 가중 평균 + 벌림은 애매하면 0 쪽 + One Euro 필터 (화면의 A안 비교도 같은 필터)
  ※ 혼합안 (11/12 시험 뒤 기본): 굽힘 = A안 그대로 · 벌림 = B안(그 굽힘에서 손끝 방향이 가장 맞는 값) · 집기 = B안
     손끝 위치로 굽힘까지 정하면 주먹 근처에서 로봇 손끝 방향이 거의 안 바뀌어 끝까지 안 쥐고(평균 +60°) 더 떨렸음
  엄지는 로봇 엄지 구조가 사람과 많이 달라서 평소엔 A안 굽힘을 따라감
  집기: 사람 엄지 끝–검지 끝이 가까워지면(손바닥 길이의 0.6 → 0.25) 로봇 엄지·검지를 같이 골라 두 손끝 거리를 맞춤
        로봇은 벌림까지 써야 닿음(최소 약 3mm). 엄지–중지·약지는 로봇 구조상 안 닿아서(35mm 이상) 검지만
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

import retarget_a as A          # 같은 폴더. 그리기·키 입력·A안 계산을 그대로 씀

HERE = Path(__file__).resolve().parent
TABLE = HERE / "tip_table_hybrid.npz"   # *.npz 는 .gitignore 대상 → 각자 컴퓨터에서 처음 실행 때 만들어짐
TABLE_VERSION = 2               # 2 = 엄지 추가(집기)

B_FINGERS = ["Index", "Middle", "Ring"]
PINCH = ["Index", "Thumb"]      # 집기: 로봇 엄지는 검지와만 닿음 (중지·약지와는 구조상 35mm 이상, 11/12 sim 확인)
# 사람 손 21점: (손가락 뿌리, 손끝, 뿌리→끝 점들)
HUMAN = {"Index": (5, 8, (5, 6, 7, 8)), "Middle": (9, 12, (9, 10, 11, 12)), "Ring": (13, 16, (13, 14, 15, 16))}
# 가상 REMI: 손가락 뿌리 관절(굽혀도 안 움직이는 고정점) · 손끝 지점
ROBOT_ROOT = {"Index": "passive2 (1)", "Middle": "passive2 (2)", "Ring": "passive2 (3)", "Thumb": "passive2 (4)"}
ROBOT_TIP = {"Index": "tip1", "Middle": "tip2", "Ring": "tip3", "Thumb": "tip4"}
# 가상 REMI 손바닥 축 (sim 모델 좌표): 손가락 방향 +z · 검지 쪽 +y · 손바닥 쪽 +x
ROBOT_AXES = np.array([[0, 0, 1], [0, 1, 0], [1, 0, 0]], dtype=float)   # (위, 검지 쪽, 손바닥 쪽)

BEND_GRID = np.arange(-30.0, 85.01, 2.5)
SIDE_GRID = np.arange(-30.0, 30.01, 5.0)
SERVO_LIMIT = 90.0       # 서보 하나 = 굽힘 ± 벌림 이 ±90° 를 넘지 않게
JUMP_PENALTY = 2e-5      # 이전 각도에서 1° 멀어질 때 벌점 (크면 덜 튀지만 늦게 따라옴)
A.HANGUL_KEYS.setdefault("ㅡ", "m")   # 한글 입력일 때 M 자리


# ── 1) 손끝 표: 가상 REMI 로 미리 계산 ──
def build_table(path=TABLE):
    from sim_remi import SimRemi
    sim = SimRemi(64)
    m, d = sim.m, sim.d
    root = {f: d.xanchor[m.joint(ROBOT_ROOT[f]).id].copy() for f in B_FINGERS}
    tip_id = {f: m.site(ROBOT_TIP[f]).id for f in B_FINGERS}
    grid = []
    for i, b in enumerate(BEND_GRID):                       # 지그재그 순서 → 다음 자세가 가까워서 빨리 안정
        for s in (SIDE_GRID if i % 2 == 0 else SIDE_GRID[::-1]):
            if abs(b + s) <= SERVO_LIMIT and abs(s - b) <= SERVO_LIMIT:
                grid.append((b, s))
    vec = {f: [] for f in B_FINGERS}
    world = {f: [] for f in PINCH}                            # 집기용: 엄지·검지 손끝 실제 위치(m)
    tip_id.update({f: m.site(ROBOT_TIP[f]).id for f in PINCH})
    palm_len = float(np.linalg.norm(d.xanchor[m.joint(ROBOT_ROOT["Middle"]).id]))   # 손목(원점) → 중지 뿌리
    t0 = time.time()
    for b, s in grid:
        for f in B_FINGERS + ["Thumb"]:                       # 네 손가락을 같은 자세로 동시에 → 한 번에 네 표
            m1, m2 = A.FINGERS_IDS[f]
            sim.write_goal_position(m1, np.deg2rad(b + s))
            sim.write_goal_position(m2, np.deg2rad(-b + s))
        sim.step(0.1)
        sim.step(0.1)
        for f in B_FINGERS:
            vec[f].append(ROBOT_AXES @ (d.site_xpos[tip_id[f]] - root[f]))
        for f in PINCH:
            world[f].append(d.site_xpos[tip_id[f]].copy())
    grid = np.array(grid)
    out = {"version": TABLE_VERSION, "bend": grid[:, 0], "side": grid[:, 1], "palm_len": palm_len}
    for f in PINCH:
        out["w_" + f] = np.array(world[f])
    for f in B_FINGERS:
        v = np.array(vec[f])
        i_open = np.argmin(np.abs(grid[:, 0] - BEND_GRID[0]) + np.abs(grid[:, 1]))
        out[f] = v / np.linalg.norm(v[i_open])               # 편 손가락 길이 = 1 로 맞춤
    np.savez(path, **out)
    print(f"손끝 표 완성: {len(grid)}자세 · {time.time() - t0:.1f}초 → {path.name}")
    return out


def load_table(rebuild=False):
    t = None
    if not rebuild and TABLE.exists():
        t = dict(np.load(TABLE))
        if int(t.get("version", 0)) != TABLE_VERSION:
            t = None
    if t is None:
        print("가상 REMI로 손끝 표 만드는 중 (처음 한 번, 몇 초)…")
        t = build_table()
    # 엄지 자세 j × 검지 자세 i 의 손끝 거리(mm) — 집기 계산용, 매번 새로 계산 (551×551)
    t["pinch_mm"] = np.linalg.norm(t["w_Index"][:, None, :] - t["w_Thumb"][None, :, :], axis=2) * 1000
    return t


# ── 2) 사람 손끝 → 손바닥 기준 좌표 ──
def palm_axes(P, sign):
    """21점(N×3) → (위, 검지 쪽, 손바닥 쪽) 단위 벡터. sign 은 화면 뒤집기 때문에 손바닥 방향 부호"""
    up = P[9] - P[0]
    up /= np.linalg.norm(up) + 1e-9
    side = P[5] - P[17]                                      # 새끼 뿌리 → 검지 뿌리
    side -= side @ up * up
    side /= np.linalg.norm(side) + 1e-9
    palm = np.cross(side, up) * sign
    return np.array([up, side, palm])


def human_tips(P, sign):
    """손가락마다 (손끝 − 뿌리) 를 손바닥 축으로 · 손가락 길이(마디 합)로 나눔 → 손 크기와 무관"""
    ax = palm_axes(P, sign)
    out = {}
    for f, (root, tip, chain) in HUMAN.items():
        length = sum(np.linalg.norm(P[chain[i + 1]] - P[chain[i]]) for i in range(len(chain) - 1))
        out[f] = ax @ (P[tip] - P[root]) / (length + 1e-9)
    return out


def rotation_between(a, b):
    """a 방향을 b 방향으로 돌리는 회전 행렬 (로드리게스 공식)"""
    a = a / (np.linalg.norm(a) + 1e-9)
    b = b / (np.linalg.norm(b) + 1e-9)
    v, c = np.cross(a, b), float(a @ b)
    if c < -0.999:                       # 정반대면 아무 수직축으로 180° — 실제로는 거의 안 생김
        return -np.eye(3)
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx / (1 + c)


def open_correction(table, tips):
    """O(편 손) 보정: MediaPipe 는 쫙 편 손가락도 조금 굽은 걸로 봄 →
    그 순간 사람 손끝을 로봇이 다 편 손끝(−30°) 방향·길이로 맞추는 회전·배율을 손가락마다 저장"""
    i_open = int(np.argmin(np.abs(table["bend"] - BEND_GRID[0]) + np.abs(table["side"])))
    out = {}
    for f in B_FINGERS:
        r0, h0 = table[f][i_open], tips[f]
        # 굽힘 방향(위↔손바닥 평면)만 돌림. 옆 방향은 그대로 → '쫙 편' 손가락이 벌어져 있어도 벌림 0 으로 잡히지 않음
        # (11/13 웹캠: 전체 방향을 맞췄더니 O 때 벌어진 손가락이 0 이 돼서 평소 벌림이 약 20° 음수로 밀렸음)
        d = np.radians(curl(r0)[0] - curl(h0)[0])
        c, s = np.cos(d), np.sin(d)
        R = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])    # (위, 검지 쪽, 손바닥 쪽) 에서 검지 쪽 축 기준 회전
        out[f] = (R, np.linalg.norm(r0) / (np.linalg.norm(h0) + 1e-9))
    return out


def apply_open(tips, corr):
    if not corr:
        return tips
    return {f: (corr[f][1] * corr[f][0] @ v if f in corr else v) for f, v in tips.items()}


def curl(v):
    """손끝 벡터 (위, 검지 쪽, 손바닥 쪽) → 굽힘 방향 각(위에서 손바닥 쪽으로 몇 °) · 그 평면 길이"""
    return np.degrees(np.arctan2(v[2], v[0])), np.hypot(v[0], v[2])


def fist_gain(table, open_corr, fist_tips):
    """F(주먹) 보정: O 보정 뒤 내 주먹 손끝의 굽힘 방향 각을 로봇 다 쥔 자세(85°) 각으로 늘려 주는 배율.
    O 로 편 쪽 끝을, F 로 쥔 쪽 끝을 맞춤 (A안 O·F 와 같은 생각). 옆(벌림) 성분은 그대로"""
    if not open_corr or not fist_tips:
        return {}
    i_open = int(np.argmin(np.abs(table["bend"] - BEND_GRID[0]) + np.abs(table["side"])))
    i_fist = int(np.argmin(np.abs(table["bend"] - BEND_GRID[-1]) + np.abs(table["side"])))
    fist = apply_open(fist_tips, open_corr)
    out = {}
    for f in B_FINGERS:
        a0, a1, h1 = curl(table[f][i_open])[0], curl(table[f][i_fist])[0], curl(fist[f])[0]
        if h1 - a0 > 10:                       # 주먹이 편 손보다 충분히 굽었을 때만
            out[f] = (a0, (a1 - a0) / (h1 - a0))
    return out


def apply_fist(tips, gain):
    out = {}
    for f, v in tips.items():
        if f not in gain:
            out[f] = v
            continue
        a0, g = gain[f]
        ang, r = curl(v)
        ang = a0 + (ang - a0) * g
        out[f] = np.array([r * np.cos(np.radians(ang)), v[1], r * np.sin(np.radians(ang))])
    return out


def palm_sign_from_fist(P):
    """주먹일 때 손끝은 손바닥 쪽에 있어야 함 → 그렇게 되는 부호"""
    tips = human_tips(P, +1)
    return 1 if np.mean([tips[f][2] for f in B_FINGERS]) > 0 else -1


# ── 3) 표에서 가장 가까운 (굽힘, 벌림) 찾기 ──
# 손끝 '방향' 차이 + 손끝까지 '거리' 차이 × LENGTH_WEIGHT.
# 거리만 보면 주먹일 때 사람 손끝은 손목 쪽까지 말려 들어가는데 로봇은 거기 못 가서, 끝까지 안 쥐고 중간에서 멈춤
# → 방향을 주로 보고 거리는 조금만 반영 (11/12 가짜 손 시험: 거리만 = 주먹 +67.5°, 방향 위주 = +85°)
LENGTH_WEIGHT = 0.3


# 떨림 줄이기 (11/12 녹화 retarget_b_1112_143311 다시 넣어 조정)
SOFT_TEMP = 0.0005       # 가장 가까운 칸 하나 대신 비슷한 칸들을 가중 평균 → 2.5°·5° 계단 없앰
                         # (0.004 처럼 크면 주먹 끝이 +82°에서 멈춤. 0.0005 = 떨림 같고 +85° 도달)
SIDE_PENALTY = 5e-5      # 애매하면 벌림 0 쪽으로 (굽힌 손가락은 벌림이 손끝에 거의 영향 없음) → 벌림 떨림 약 1/4
FILTER = dict(min_cut=0.3, beta=0.05)   # One Euro 필터: 가만히 = 강하게, 움직임 = 약하게 거름


def finger_cost(table, f, target, prev):
    """표의 자세마다 벌점: 손끝 방향·거리 차이 + 이전 각도에서 튐 + 벌림"""
    vec = table[f]
    r_len = np.linalg.norm(vec, axis=1)
    h_len = np.linalg.norm(target) + 1e-9
    dir_err = np.sum((vec / r_len[:, None] - target / h_len) ** 2, axis=1)
    err = dir_err + LENGTH_WEIGHT * (r_len - h_len) ** 2
    return (err + JUMP_PENALTY * ((table["bend"] - prev[0]) ** 2 + (table["side"] - prev[1]) ** 2)
            + SIDE_PENALTY * table["side"] ** 2)


def soft(cost):
    """벌점이 가장 작은 쪽에 몰린 가중치 (가장 작은 칸 하나만 고르면 칸 사이에서 계단처럼 튐)"""
    w = np.exp(-(cost - cost.min()) / SOFT_TEMP)
    return w / w.sum()


def match(table, f, target, prev):
    w = soft(finger_cost(table, f, target, prev))
    tip_err = float(np.linalg.norm(w @ table[f] - target))   # 화면·기록용: 손끝 위치 차이 (손가락 길이 대비)
    return float(w @ table["bend"]), float(w @ table["side"]), tip_err


# ── 4) 집기: 엄지 끝 ↔ 검지 끝 ──
# 사람 엄지·검지 끝이 가까워지면(손바닥 길이 대비 PINCH_FAR → PINCH_NEAR) 로봇도 두 손끝 거리를 맞추도록
# 엄지 자세 × 검지 자세를 같이 고름. 로봇은 벌림을 같이 써야 닿음 (벌림 없이 최소 12.6mm, 벌림 쓰면 3mm)
PINCH_NEAR, PINCH_FAR = 0.25, 0.5
PINCH_WEIGHT = 20.0      # 집을 때 손끝 거리 맞추기 비중
PINCH_RELAX = 0.8        # 집는 동안 검지 개별 손끝 위치·벌림 벌점을 이만큼 약하게 (닿으려면 벌림이 필요)
THUMB_FOLLOW = 2e-5      # 안 집을 때 엄지는 A안 굽힘을 따라감 (1° 차이 벌점)
THUMB_MAX = A.CLOSE_MAX["Thumb"]   # 엄지 최대 +65° (과열 방지, A안과 같음)


def pinch_amount(P, index_ratio=0.0):
    """사람 엄지 끝(4)–검지 끝(8) 거리 / 손바닥 길이(0→9) · 집기 정도 0(안 집음)~1(집음)
    주먹도 엄지가 검지 근처라 집기로 착각함 (11/12 녹화: 주먹 프레임 100% 켜짐) → 두 가지로 거름
      · 엄지 끝이 검지 '끝'(8)에 붙었나, 검지 가운데 마디(6·7) 위에 얹혔나: 주먹은 마디 쪽이 더 가까움
      · 검지가 주먹만큼(A안 비율 0.85 이상) 굽었으면 집기 아님"""
    d = np.linalg.norm(P[4] - P[8]) / (np.linalg.norm(P[9] - P[0]) + 1e-9)
    near = np.clip((PINCH_FAR - d) / (PINCH_FAR - PINCH_NEAR), 0.0, 1.0)
    d_mid = min(np.linalg.norm(P[4] - P[6]), np.linalg.norm(P[4] - P[7]))
    q = np.linalg.norm(P[4] - P[8]) / (d_mid + 1e-9)
    # 11/13 웹캠: 실제 집기 q 중앙 0.7(끝 집기)~2.2(지문 쪽 집기) → 1.0 이하 통과, 3.0 이상 막음
    # (처음 기준 0.5~1.0 은 실제 집기의 46%만 인식). 주먹 오작동은 아래 검지 굽힘으로 막힘 (녹화 9개에서 0%)
    on_tip = np.clip((3.0 - q) / 2.0, 0.0, 1.0)
    not_fist = np.clip((0.85 - index_ratio) / 0.25, 0.0, 1.0)
    return d, float(near * on_tip * not_fist)


# ── 5) 혼합안 (11/12 시험 뒤): 굽힘 = A안, 벌림 = B안, 집기 = B안 ──
# B안만 쓰면 주먹 근처(+60~85°)에서 로봇 손끝 방향이 10°밖에 안 바뀌어서 끝까지 안 쥐고(주먹 평균 +60°) 더 떨림.
# → 굽힘은 A안(마디 각도 합) 그대로, 그 굽힘 근처 자세 중에서 손끝 방향이 가장 맞는 벌림만 B안으로 고름
BEND_LOCK = 5e-3         # 벌림을 고를 때 A안 굽힘에서 1° 멀어지는 벌점 (크면 A안 굽힘에 딱 붙음)
PINCH_FILTER = dict(min_cut=0.4, beta=2.0)   # 집기 정도 필터: 켜졌다 꺼졌다 깜빡임 방지 (11/12 T5: 31→57→0% 깜빡임)


def side_angle(v):
    """손끝 벡터 (위, 검지 쪽, 손바닥 쪽) → 굽힘 평면에서 옆으로 벗어난 각(°). + = 검지 쪽"""
    v = np.atleast_2d(v)
    return np.degrees(np.arctan2(v[:, 1], np.hypot(v[:, 0], v[:, 2])))


SIDE_TEMP = 2.0          # 벌림 고르기용 가중 평균 폭 (옆 각도 차이 °² 기준)
# 손가락마다 '모은 상태'의 옆 각도가 사람·로봇 모두 부채꼴로 다름 → 각자 기준에서 얼마나 벌렸나를 맞춤
#   로봇(sim, 벌림 0, 편 손): 검지 +1° · 중지 −5° · 약지 −12°  ← 표에서 자동으로 읽음
#   사람(11/13 웹캠, 편 손 평균, 정희운 손): 검지 +7° · 중지 +2° · 약지 −6°  ← 확인 필요: 사람마다 다를 수 있음
HUMAN_NEUTRAL_SIDE = {"Index": 7.0, "Middle": 2.0, "Ring": -6.0}


class PinchState:
    """집기 켜짐/꺼짐 (히스테리시스) + 0.25초에 걸쳐 부드럽게 넘어가기
    집기 정도가 30~60% 사이를 오가며 A안 자세 ↔ 집기 자세가 계속 섞였다 풀려서 검지가 12°씩 흔들렸음 (11/12 T5)"""
    ON, OFF, RAMP = 0.6, 0.3, 0.25

    def __init__(self):
        self.on, self.mix = False, 0.0

    def __call__(self, amount, dt):
        if not self.on and amount > self.ON:
            self.on = True
        elif self.on and amount < self.OFF:
            self.on = False
        step = dt / self.RAMP
        self.mix = min(1.0, self.mix + step) if self.on else max(0.0, self.mix - step)
        return self.mix


def hybrid_finger(table, f, target, prev, a_bend):
    """굽힘 = a_bend(A안) · 벌림 = 그 굽힘에서 손끝 '옆 방향 각'이 사람과 가장 같은 값
    (손끝 전체 방향으로 고르면 굽힘을 A안에 묶은 탓에 남는 굽힘 차이를 벌림으로 메우려 해서 ±30°로 흔들렸음)"""
    near = np.abs(table["bend"] - a_bend) <= 2.5
    bt, st = table["bend"][near], table["side"][near]
    lat_r = side_angle(table[f][near])
    robot_neutral = float(np.mean(lat_r[np.abs(st) < 1e-6])) if np.any(np.abs(st) < 1e-6) else 0.0
    want = side_angle(target)[0] - HUMAN_NEUTRAL_SIDE[f] + robot_neutral      # 사람이 기준에서 벌린 만큼 로봇도
    lat_err = (lat_r - want) ** 2
    cost = lat_err + 0.02 * (st - prev[1]) ** 2 + 0.01 * st ** 2     # 튀지 않게 · 애매하면 0 쪽
    w = np.exp(-(cost - cost.min()) / SIDE_TEMP)
    w /= w.sum()
    tip_err = float(np.linalg.norm(w @ table[f][near] - target))
    # 많이 굽히면 벌림은 로봇 손끝에 거의 영향이 없고, 사람 손끝 옆 각도도 의미 없이 흔들림 → +10°부터 줄여 +60°에서 0
    fade = float(np.clip((60.0 - a_bend) / 50.0, 0.0, 1.0))
    return a_bend, float(w @ st) * fade, tip_err


def match_pinch(table, index_target, prev_i, thumb_a, prev_t, d_h, amount, index_a=None):
    """검지·엄지 (굽힘, 벌림) 을 같이 고름. amount=0 이면 따로 고르는 것과 같음
    index_a 를 주면 혼합안: 안 집을 때 검지 굽힘은 A안, 집는 만큼 집기 계산 쪽으로 섞음"""
    tb, ts = table["bend"], table["side"]
    relax = 1.0 - PINCH_RELAX * amount
    ci = finger_cost(table, "Index", index_target, prev_i) * relax
    cj = (THUMB_FOLLOW * relax * (tb - thumb_a) ** 2 + SIDE_PENALTY * relax * ts ** 2
          + JUMP_PENALTY * ((tb - prev_t[0]) ** 2 + (ts - prev_t[1]) ** 2))
    cj = np.where(tb > THUMB_MAX, np.inf, cj)
    target_mm = max(0.0, d_h - PINCH_NEAR) * table["palm_len"] * 1000
    D = table["pinch_mm"]
    C = ci[:, None] + cj[None, :] + PINCH_WEIGHT * amount * ((D - target_mm) / (table["palm_len"] * 1000)) ** 2
    W = soft(C.ravel()).reshape(C.shape)
    wi, wj = W.sum(1), W.sum(0)
    ib, isd, tbend, tsd = float(wi @ tb), float(wi @ ts), float(wj @ tb), float(wj @ ts)
    gap = float((W * D).sum())
    if index_a is not None:
        # 혼합안: amount = 집기 상태(켜짐/꺼짐을 0.25초에 걸쳐 넘어가는 값, main 의 PinchState)
        #   0 = A안 굽힘 + 옆 방향 벌림 · 1 = 집기 계산 그대로 · 그 사이는 섞음
        mix = float(np.clip(amount, 0.0, 1.0))
        a_b, a_s, _ = hybrid_finger(table, "Index", index_target, prev_i, index_a)
        ib, isd = (1 - mix) * a_b + mix * ib, (1 - mix) * a_s + mix * isd
        tbend, tsd = (1 - mix) * thumb_a + mix * tbend, mix * tsd
        bi = int(np.argmin(np.abs(tb - ib) + np.abs(ts - isd) / 2))
        bj = int(np.argmin(np.abs(tb - tbend) + np.abs(ts - tsd) / 2))
        gap = float(D[bi, bj])                                    # 섞은 자세의 손끝 거리(가까운 칸)
    idx = (ib, isd, float(np.linalg.norm(wi @ table["Index"] - index_target)))
    return idx, (tbend, tsd), gap


class OneEuro:
    """One Euro 필터 (Casiez 2012): 값이 빨리 변하면 덜 거르고(지연 ↓), 가만히 있으면 많이 거름(떨림 ↓)"""

    def __init__(self, min_cut=0.3, beta=0.05, d_cut=1.0):
        self.min_cut, self.beta, self.d_cut = min_cut, beta, d_cut
        self.y = self.x_prev = None
        self.dx = 0.0

    @staticmethod
    def _alpha(cut, dt):
        return 1.0 / (1.0 + 1.0 / (2 * np.pi * cut * dt))

    def __call__(self, x, dt):
        if self.y is None:
            self.y = self.x_prev = x
            return x
        dt = max(dt, 1e-3)
        a_d = self._alpha(self.d_cut, dt)
        self.dx = (1 - a_d) * self.dx + a_d * (x - self.x_prev) / dt
        a = self._alpha(self.min_cut + self.beta * abs(self.dx), dt)
        self.y = (1 - a) * self.y + a * x
        self.x_prev = x
        return self.y


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--rebuild", action="store_true", help="손끝 표 다시 만들기")
    ap.add_argument("--sim", action="store_true",
                    help="가상 REMI (이 파일은 항상 가상 REMI — retarget_a.py 와 같은 명령으로 실행되게 받기만 함)")
    args = ap.parse_args()
    if not A.MODEL.exists():
        sys.exit(f"모델 파일이 없어요: {A.MODEL} → README의 다운로드 명령 먼저")
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass

    table = load_table(args.rebuild)
    from sim_remi import SimRemi
    sim = SimRemi()
    cap = cv2.VideoCapture(args.cam, cv2.CAP_DSHOW) if sys.platform == "win32" else cv2.VideoCapture(args.cam)
    if not cap.isOpened():
        sys.exit(f"카메라 {args.cam}번을 못 열었어요 → --cam 1")
    opts = vision.HandLandmarkerOptions(base_options=BaseOptions(model_asset_buffer=A.MODEL.read_bytes()),
                                        running_mode=vision.RunningMode.VIDEO, num_hands=1)

    sign = -1                    # 화면을 뒤집어서 오른손이 왼손 모양으로 들어옴 → 기본 −1, F 누르면 실제로 확인
    sign_checked = False
    open_corr = {}               # O 누르면 손가락별 (회전, 배율). F 로 부호가 바뀌면 다시 O 필요
    fist_tips, gain = {}, {}     # F 누른 순간 손끝 · O·F 둘 다 있으면 굽힘 각 배율
    use_b = True
    # A안 비교도 같은 필터로 (retarget_a.py 의 EMA 와는 다름 — 같은 조건 비교용)
    filt_a = {f: OneEuro(**FILTER) for f in A.JOINTS}
    filt_b = {f: (OneEuro(**FILTER), OneEuro(**FILTER)) for f in B_FINGERS + ["Thumb"]}
    a_cmd = {f: A.ROBOT_OPEN for f in A.JOINTS}
    b_cmd = {f: (A.ROBOT_OPEN, 0.0) for f in B_FINGERS + ["Thumb"]}   # (굽힘, 벌림). 엄지 = 집기 때문에 B 쪽에도
    b_raw = dict(b_cmd)
    b_err = {f: None for f in B_FINGERS}
    pinch = (1.0, 0.0, 0.0)      # (사람 거리/손바닥, 집기 정도 0~1, 로봇 엄지-검지 손끝 거리 mm)
    filt_pinch = OneEuro(**PINCH_FILTER)
    pinch_state = PinchState()
    test_no = 0                  # 숫자 키 0~9 = 지금 하는 시험 번호 → 기록 'test' 열 (한 번에 녹화해도 시험별로 나눔)
    human, P = {}, None
    pending, note = None, "click window -> F (fist) once, O (open) for thumb"
    log, log_file = None, None
    last_frame = t0 = time.monotonic()
    print("O = 편 손 · F = 주먹(손바닥 방향 확인) · M = A/B 바꾸기 · R = 기록 · Q = 종료")
    try:
        with vision.HandLandmarker.create_from_options(opts) as det:
            while True:
                ok, frame = cap.read()
                if not ok:
                    break
                frame = cv2.flip(frame, 1)
                now = time.monotonic()
                dt = min(now - last_frame, 0.2)
                last_frame = now
                rgb = np.ascontiguousarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
                res = det.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), int((now - t0) * 1000))

                if res.hand_world_landmarks:
                    A.draw_hand(frame, res.hand_landmarks[0])
                    world = res.hand_world_landmarks[0]
                    P = np.array([[q.x, q.y, q.z] for q in world])
                    # A안 굽힘 (A 모드 + 혼합안의 굽힘)
                    human = A.finger_bends(world)
                    a_raw = {f: A.robot_bend(A.to_ratio(f, human[f]), f) for f in A.JOINTS}
                    for f in A.JOINTS:
                        a_cmd[f] = filt_a[f](a_raw[f], dt)
                    # 혼합안: 중지·약지 = A안 굽힘 + B안 벌림
                    tips = apply_fist(apply_open(human_tips(P, sign), open_corr), gain)
                    for f in ("Middle", "Ring"):
                        b, s, e = hybrid_finger(table, f, tips[f], b_raw[f], a_raw[f])
                        b_raw[f] = (b, s)
                        b_err[f] = e
                    # 검지 + 엄지: 평소 A안 굽힘 + B안 벌림, 집는 만큼 집기 계산
                    d_h, amount_raw = pinch_amount(P, A.to_ratio("Index", human["Index"]))
                    amount = pinch_state(float(np.clip(filt_pinch(amount_raw, dt), 0.0, 1.0)), dt)
                    (b, s, e), b_raw["Thumb"], gap = match_pinch(table, tips["Index"], b_raw["Index"],
                                                                 a_raw["Thumb"], b_raw["Thumb"], d_h, amount,
                                                                 index_a=a_raw["Index"])
                    b_raw["Index"], b_err["Index"] = (b, s), e
                    pinch = (d_h, amount, gap)
                    for f in b_cmd:
                        b_cmd[f] = (filt_b[f][0](b_raw[f][0], dt), filt_b[f][1](b_raw[f][1], dt))
                    if log:
                        row = [f"{now - t0:.3f}", sign, "B" if use_b else "A", test_no]
                        for f in A.JOINTS:
                            row.append(f"{a_cmd[f]:.2f}")
                            if f in b_cmd:
                                row += [f"{b_cmd[f][0]:.2f}", f"{b_cmd[f][1]:.2f}"]
                            if f in B_FINGERS:
                                row.append(f"{b_err[f]:.4f}")
                        row += [f"{pinch[0]:.3f}", f"{pinch[1]:.2f}", f"{pinch[2]:.1f}"]
                        row += [f"{v:.5f}" for v in P.ravel()]
                        log.writerow(row)
                else:
                    human, P = {}, None

                # 가상 손에 보내기: B 모드면 네 손가락 모두 B안 (엄지는 평소 A안 굽힘을 따르다가 집을 때 벌림까지)
                for f in A.JOINTS:
                    if use_b and f in b_cmd:
                        bend, side = b_cmd[f]
                    else:
                        bend, side = a_cmd[f], 0.0
                    m1, m2 = A.FINGERS_IDS[f]
                    sim.write_goal_position(m1, np.deg2rad(bend + side))
                    sim.write_goal_position(m2, np.deg2rad(-bend + side))
                sim.step(dt)

                # 화면: 손가락마다 A안 굽힘 · B안 굽힘/벌림/손끝 오차
                A.text(frame, f"{'B hybrid (A bend + side + pinch)' if use_b else 'A (bend only)'} on sim  |  "
                              f"palm sign {sign:+d}{'' if sign_checked else ' (press F)'}"
                              f"{'' if open_corr else ' (O)'}{'' if gain else ' (F)'}  "
                              f"{'REC' if log else ''} test {test_no}  M: A/B  Q: quit", (15, 35), 0.55)
                for i, f in enumerate(A.JOINTS):
                    y = 70 + i * 40
                    if not human:
                        A.text(frame, f"{f:6s} -", (15, y), 0.5)
                        continue
                    if f in B_FINGERS:
                        b, s = b_cmd[f]
                        A.text(frame, f"{f:6s} A {a_cmd[f]:+4.0f} | B bend {b:+4.0f} side {s:+4.0f}  tip err {b_err[f]:.2f}",
                               (15, y), 0.5)
                    else:
                        b, s = b_cmd[f]
                        A.text(frame, f"{f:6s} A {a_cmd[f]:+4.0f} | B bend {b:+4.0f} side {s:+4.0f}", (15, y), 0.5)
                if human:
                    A.text(frame, f"pinch {pinch[1]:.0%}  (human thumb-index {pinch[0]:.2f} palm)  robot gap {pinch[2]:.0f} mm",
                           (15, 230), 0.5, (255, 200, 120) if pinch[1] > 0 else (200, 200, 200))
                A.text(frame, note, (15, 255), 0.5, (120, 255, 255))
                view = sim.render("virtual REMI - " + ("B" if use_b else "A"))
                h = frame.shape[0]
                cv2.imshow("REMI retarget B", np.hstack([frame, cv2.resize(view, (h, h))]))

                k = A.read_key()
                if k in ("q", "esc"):
                    break
                if k in ("a", "d"):
                    sim.rotate(-15 if k == "a" else 15)
                if k in tuple("0123456789"):
                    test_no = int(k)
                    note = f"test {test_no}" + (" (REC)" if log else " - press R to record")
                if k == "m":
                    use_b = not use_b
                    note = f"sim now follows {'B' if use_b else 'A'}"
                if k in ("o", "f"):
                    pending = (k, now + A.COUNTDOWN)
                if pending:
                    left = pending[1] - now
                    if left > 0:
                        note = f"{'OPEN hand' if pending[0] == 'o' else 'FIST'} in {int(left) + 1}... show your RIGHT hand"
                    else:
                        is_open, pending = pending[0] == "o", None
                        if not human:
                            note = "no hand in view - press again"
                        else:
                            table_a = A.OPEN_DEG if is_open else A.FIST_DEG
                            table_a.update(human)          # 엄지(A안)·비교용 A안 보정
                            if is_open:
                                open_corr = open_correction(table, human_tips(P, sign))
                                note = "OPEN saved" + ("" if fist_tips else " -> now F (fist)")
                            else:
                                new = palm_sign_from_fist(P)
                                if new != sign:
                                    b_raw.update({f: (A.ROBOT_OPEN, 0.0) for f in B_FINGERS})
                                    open_corr = {}          # 부호가 바뀌면 편 손 보정은 다시
                                sign, sign_checked = new, True
                                fist_tips = human_tips(P, sign)
                                note = f"FIST saved, palm sign {sign:+d}" + ("" if open_corr else " -> now O (open hand)")
                            gain = fist_gain(table, open_corr, fist_tips)
                            print(note)
                if k == "r":
                    if log:
                        log_file.close()
                        log = None
                        note = "REC stopped"
                    else:
                        (HERE / "logs").mkdir(exist_ok=True)
                        path = HERE / "logs" / f"retarget_b_{datetime.now():%m%d_%H%M%S}.csv"
                        log_file = open(path, "w", newline="", encoding="utf-8")
                        log = csv.writer(log_file)
                        head = ["t", "palm_sign", "sim_mode", "test"]
                        for f in A.JOINTS:
                            head.append(f"{f}_A_deg")
                            if f in b_cmd:
                                head += [f"{f}_B_bend", f"{f}_B_side"]
                            if f in B_FINGERS:
                                head.append(f"{f}_B_tip_err")
                        head += ["pinch_human", "pinch_amount", "pinch_robot_mm"]
                        head += [f"p{i}_{c}" for i in range(21) for c in "xyz"]
                        log.writerow(head)
                        note = f"REC -> {path.name}"
                        print(f"기록 시작: {path}")
    finally:
        if log_file:
            log_file.close()
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
