"""리타게팅 B안 — 손끝 위치를 맞추는 최적화 (A안과 비교용, 11/13~)

A안은 사람 손가락이 굽은 "비율"을 로봇 각도로 옮긴다. 그래서 로봇 손 모양(마디 길이·엄지 위치)이 사람과 다르면
사람이 엄지와 검지를 붙여도 로봇 손끝은 안 만난다 (11/7 영상 31초).
B안은 로봇 손끝이 "어디에 가야 하는지"를 먼저 정하고, 거기에 가장 가까이 가는 각도를 고른다.

실행 (레포 폴더, 가상환경 켠 상태) — 옵션은 retarget_angle.py 와 같다:
  python src/teleop.py                           숫자만 (로봇 없이)
  python src/teleop.py --sim                     가상 REMI (MuJoCo 3D 손)
  python src/teleop.py --robot --fingers Index,Thumb   실물, 검지·엄지만 (집기 시험은 이걸로 먼저)
  python src/teleop.py --robot                   실물, 손가락 4개
  python src/teleop.py --robot --sim --with-c    M 키로 C안(제작사 공식 방식)도 실물에 보냄 — 원본 그대로 (아래 ⚠️)
  python src/teleop.py --robot --sim --fsr COM9  힘센서 나노(COM9)도 같이: 창 아래에 힘센서 그래프(최근 10초),
                                                          R 기록에 fsr_ 열로 저장, 기록 중 터미널에 2초마다 상태 출력
                                                          (아두이노 IDE 시리얼 플로터·모니터는 닫아야 함 · pip install pyserial)
  python src/teleop.py --image a.png b.png       사진으로 A안·B안 결과만 출력 (--mirrored = 거울 모드로 저장된 사진)
  python src/teleop.py --robot --no-abd          벌림 끄기 (손가락 옆으로 안 움직임 = 11/18~19 시범 조건). 11/20부터는 벌림이 기본 (아래 6번)
  python src/teleop.py --robot --abd-limit       벌림에서 이웃 손가락이 서로 쪽으로 24°까지만 모이게 (안 쓰면 한도 없음)
  python src/teleop.py --robot --no-guard        손가락 보호 끄기 (11/27부터 손가락 4개 모두 기본으로 켬 — 아래 '실물 안전', finger_guard.py)
  python src/teleop.py --robot --no-thumb-load   엄지 부하 따로 기록 끄기 (11/27부터 실물이면 기본으로 켬 → src/logs/thumb_load_*.csv)
  처음 실행하면 손끝 위치표(fingertip_table.npz)를 만든다 (약 10초, mujoco 필요)

키: retarget_angle.py 와 같음 + M = 로봇에 보내는 방식 A↔B 바꾸기 (처음은 B)
  O / F = 편 손·주먹 기억 (엄지는 A안 각도를 기준으로 쓰므로 B안에서도 한 번씩 누르면 좋음)
  R = 기록 → src/logs/teleop_*.csv — A안·B안 각도, 손끝 오차, 엄지-검지 간격, 사람 손 21점을 같이 저장
      (같은 손동작에 대한 A·B 비교 = 경과보고서 2 · 7장). 요약: python src/compare_retargeting.py
      같은 이름의 .json = 그때의 O·F 보정값 (기록을 다시 돌려 계산할 때 씀)
      C안(제작사 공식 데모 방식, retarget_pollen_ik.py)은 compare_retargeting.py 가 이 기록을 다시 돌려 계산한다
  0~9 = 지금 하는 시험 번호 → 기록의 test 열 (한 번 기록에 펴기·쥐기·집기 시험을 나눠 담기)
  A / D = 가상 REMI 화면 돌리기 · Q / ESC = 종료

모방학습용 시범 기록 (--cam2, 11/17 · 자세한 건 demo_recorder.py):
  python src/teleop.py --robot --fsr auto --cam2 auto   힘센서 포트·로봇 카메라(세로 화면 아이폰 Camo)·로봇 포트 자동
  R = 기록 시작 → 위 csv 와 함께 src/logs/demo_<날짜>.mp4/.csv/.json 도 만든다
      (초당 10번, 같은 줄 = 같은 순간: 로봇 카메라 사진 · 서보 실제 각도 · 보낸 각도 · 힘센서)
  1~6 = 물체 번호 (1 컵 · 2 페트병 · 3 공 · 4 큐브 · 5 텀블러 · 6 야구공, 한 번 누르면 바꿀 때까지 유지)
  스페이스 = 잡기 시작 → Y = 성공하고 끝 / N = 실패하고 끝 (스페이스로 끝낸 뒤 Y/N 도 됨, 끝난 뒤 다시 누르면 표시 고침)
  자세한 실험 방법: docs/experiment/grasp-demo.md
  학습용으로 바꾸기: python src/dataset_to_lerobot.py src/logs/demo_*.csv

계산 순서 (B안):
  1) MediaPipe 실제 크기 좌표 21점 (mm) → 사람 손바닥 좌표: z = 손목→중지 뿌리, y = 검지 쪽, x = 손바닥 앞
     (B안은 손 모양을 3D로 쓰므로 거울 화면이 아닌 원래 카메라 화면으로 손을 찾는다. 화면 표시는 거울 그대로)
  2) 검지·중지·약지: 사람 손끝 위치(손가락 뿌리 기준)를 로봇 손가락 길이에 맞게 키우고, 사람의 쭉 편 방향을
     로봇의 가장 편 방향(−30°)에 맞춰 돌려서 → 로봇 손끝 목표 위치
  3) 로봇 손끝 위치표(fingertip_table.py)에서 목표에 가장 가까운 굽힘 각도를 고른다 (직전 각도에서 많이 바뀌면 벌점 = 떨림 줄이기)
  4) 엄지: 로봇 엄지는 손바닥 앞에 돌려 붙어 있어 사람 엄지와 움직이는 방향이 다르다 → 위치 대신 평소엔 A안 엄지 각도
     집기: 사람 엄지-검지 손끝 거리가 손바닥 길이의 0.5배 → 0.25배로 가까워지면 '집기 정도' 0 → 1.
       주먹(엄지 끝이 검지 가운데 마디 위에 얹힘 · 검지가 주먹만큼 굽음)은 집기에서 뺀다.
       집기 정도가 0.6을 넘으면 켜고 0.3 밑이면 끄며, 켜고 끌 때 0.25초에 걸쳐 넘어간다 (= 섞기 0~1).
       섞기만큼 '평소 답'과 '집기 답'(엄지·검지 각도를 같이 골라 간격을 맞춘 답)을 섞는다.
       사람이 손끝을 붙이면(25 mm 이하) 로봇 손끝 점 간격 15 mm = 살짝 닿음
       (집기 판단·켜고 끄기·0.25초 섞기는 팀원 PR #2 의 방식과 값을 가져옴, 11/13)
  5) 서보: 모터1 = 영점 + 굽힘 + 벌림, 모터2 = 영점 − 굽힘 + 벌림 (벌림은 기본 0 — A안과 같음)
  6) 벌림(옆으로), 손가락마다 ±20° (손끝 위치표가 계산한 범위). 11/20부터 기본 (실물 비교: 2배가 훨씬 낫다), --no-abd 면 끔
     O 키(편 손) 때 자세 = 엄지 벌림 0. O 는 손가락 곧게, 옆 간격은 평소대로 (단풍처럼 벌리지 않기). F → O 순서
     검지·중지·약지: 3)에서 굽힘만 고르던 걸 굽힘 × 벌림을 같이 골라 손끝 목표의 옆 방향까지 맞춘다
       목표의 옆 각도 = 사람 손가락 옆 각도 그대로(O 와 상관없이, C안처럼)에서 세 손가락이 같이 기운 만큼을 뺀 것 (spread_targets —
       11/20 실물: O 대비 차이만 따라가면 V 때 검지·중지 사이 4°뿐)
       (+ = 검지 쪽, 모델: 편 손가락 1°당 손끝 0.8 mm, 60° 넘게 굽히면 거의 0). 벌림 0 쪽으로 약한 벌점 W_ABD0
       사람 이웃 손가락 사이가 0°보다 좁으면(붙이는 중) 그 몫을 2배로 (CLOSE_GAIN — 로봇 뿌리 간격이 1.4~1.6배 넓어서),
       벌리면 그 몫도 2배로 (SPREAD_GAIN, 11/20 시험)
       이웃 손가락이 서로 쪽으로 모이는 한도: 기본 없음(손가락당 ±20°만, C안처럼 — 11/20), --abd-limit 이면 24°(ABD_CONVERGE_MAX)
       — 시뮬 모양(볼록 껍질)으로 잰 손가락 사이 최소 거리:
       서로 쪽 0~24° 1.3 mm(벌림 0과 같음) · 30° 검지-중지 −1.8 mm(겹침) · 40° −8.5 mm. 세 손가락을 한 번에 골라 이 조건을 지킨다
     엄지: 사람 엄지 뿌리 뼈(1→2번 점)가 손바닥 면에서 손가락 방향과 벌어진 각도를 잰다 (A안 엄지 굽힘은 2·3번 마디만 써서
       이 움직임을 안 씀). 사람 엄지가 1° 더 붙으면 로봇 벌림 +1°(손가락 쪽), 1° 더 벌어지면 −1°(바깥쪽).
       로봇 엄지 벌림은 엄지를 편 쪽일수록 손끝이 크게 움직인다 (모델: 굽힘 −30°에서 ±20° = 손끝 31 mm, 40°에서 4 mm)
       → 엄지 굽힘 20°까지 ±20°, 45°에서 0이 되게 줄인다 (주먹 때 엄지가 검지를 더 파고들지 않게: 모델 검지 85°·엄지 40°에서
       벌림 0 −11 mm → +20° −14 mm 겹침)
       평소 답: 엄지 굽힘은 6번이 없을 때와 똑같이 고르고, 벌림은 사람 값. 단 벌림 때문에 엄지-검지 손끝 점이 15 mm 안으로 붙으면 그 안쪽으론 안 감
       집기 답: 검지 굽힘·엄지 굽힘·엄지 벌림을 같이 골라 간격을 맞춘다 (검지 벌림은 평소 답 그대로. 모델: 벌림 0 최소 13 mm → +20° 최소 6 mm)
       11/13~19 기록으로 잰 사람 엄지 각도: 편 손 37~47° · 주먹 20~24° · 집기 18~29° — 사람은 엄지를 굽히면 뿌리도 같이 붙여서
       이 각도는 엄지 굽힘과 거의 같이 움직인다 (상관 −0.84~−0.98). 엄지만 따로 옆으로 움직이는 건 그 나머지

공통 출력 단계 (A안·B안 똑같이 거침 → 같은 조건 비교 + 실물 안전). 기록의 a_deg·b_deg = 거친 값, a_raw_deg·b_raw_deg = 거치기 전:
  - 손가락 점이 화면 밖이나 가장자리(2%)에 있으면 그 손가락은 직전 각도 유지. 손목·손가락 뿌리가 밖이면 손 전체 유지
    (MediaPipe 는 화면 밖 점도 짐작해서 21점을 다 준다. 11/13 사진 시험: 손끝이 잘린 편 손 → 로봇 검지가 약 20° 더 굽음)
  - 손을 처음 찾거나 0.3초 넘게 안 보이다 다시 보이면 0.5초 동안 '로봇이 있던 자세 → 사람 자세'로 천천히 옮긴다
    (안 그러면 주먹 쥔 손이 처음 잡힐 때 B안은 한 프레임에 108° 움직임)
  - 한 프레임에 초당 400°까지만 움직인다 (A↔B 바꿀 때, 과열 방지로 펼 때도)

실물 안전 (A안과 같음 + 집기):
  - 손가락마다 −30°(펴기) ~ 85°(쥐기), 엄지는 65°까지. 벌림(옆으로)은 B안일 때만 ±20° (--no-abd 면 안 움직임)
  - 손을 놓치면 마지막 자세 유지. 75° 넘게 쥔 시간이 모두 8초가 되면 그 손가락을 펴고, 식은 뒤 사람이 손을 펴야 다시 따라감
    (벌림: 화면 밖 손가락은 벌림도 유지, 펼 때·A안으로 바꿀 때는 벌림도 0으로. --abd-limit 이면 보내기 직전에 이웃 손가락 모임 한도를 한 번 더 확인.
     한도 없음(기본)이면 손가락을 꽉 붙일 때 손가락끼리 닿아 밀 수 있음 → 미는 소리 나면 바로 Q)
  - 로봇 엄지-검지 손끝 점이 20 mm 안으로 붙어 있는 시간이 모두 8초가 되면 둘 다 편다 (서로 밀며 과열 방지)
  - 손가락 보호 (11/27, 엄지·검지 뿌리 짐벌 부러짐 대응 · 손가락 4개 모두 기본 켬, 끄기 --no-guard · 자세한 건 finger_guard.py):
    1) 손가락마다 굽힘은 쥐는 쪽·펴는 쪽 모두 초당 150°까지, 옆 움직임(벌림)은 양쪽 다 초당 60°까지 (11/27, 검지가 옆으로 많이 흔들려서)
       켜고 처음 3초 · 손이 다시 보인 뒤 2초 · O/F 뒤 2초는 모두 초당 40°로 천천히. 켤 때는 지금 손가락 자리에서 시작 (11/27 "안전한 게 나아")
    2) 손가락 서보 2개 중 하나가 명령보다 6° 넘게 못 따라온 채 0.2초 멈춰 있으면(= 물체에 막혀 미는 중) 더 안 굽힘. 손을 펴면 풀림
       그때 같은 손가락의 다른 서보도 같이 막음 = 굽는 쪽으로 실제 각도보다 6° 넘게 안 앞섬 (11/27, 한 서보만 막혀 다른 서보가 세게 밀던 빈틈)
       (서보 8개 실제 각도를 초당 20번 읽음. 화면에 GUARD · 터미널에 '엄지 보호: 서보 7 막힘', '검지 보호: 서보 1 막힘')
       11/27 팀원 기록: 검지·중지·약지는 버틸 때도 명령보다 최대 3.9°만 덜 감 → 6° 막힘은 거의 안 걸리고 주로 속도 제한이 일함
    3) 쥐는 쪽으로는 서보에 보내는 각도가 실제 각도보다 20°까지만 앞섬 (11/27, 늘 · 펴는 쪽은 안 묶음)
       시범 기록 13개: 검지는 쥘 때 명령이 상위 5% 16~23°, 최대 88° 앞섬 (손가락 중 가장 큼) → 서보가 힘을 다 써서 쾅 닿지 않게
    4) 서보 7·8 부하·온도·전압을 켜자마자 끝날 때까지 src/logs/thumb_load_<날짜>.csv 에 따로 적음 (제어에는 안 씀, 끄기 --no-thumb-load)
  - ⚠️ 모델에는 손가락끼리 부딪히는 계산이 없다. 집기 시험은 --fingers Index,Thumb 로 먼저, 서로 세게 밀면 바로 Q
  - ⚠️ --with-c 의 C안은 비교를 위해 원본 그대로 보낸다: 위 안전장치(공통 출력 단계·과열 방지·속도 제한·벌림 0)를 하나도 안 거친다.
    원본 IK 의 모델 관절 범위만 지킨다. 11/13 기록 재계산: 굽힘 −32~87° (약지 2.2% 프레임이 −30° 밖) · 벌림 엄지 ±68° ·
    검지·중지가 서로 쪽으로 최대 28° → 손가락끼리 부딪힐 수 있다. 사람이 8초 넘게 쥐지 않고, 부딪히면 바로 Q (11/13 결정)
  - 분리할 땐 전원 케이블 먼저, 그다음 USB
"""
import argparse
import csv
import json
import os
import re
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import mediapipe as mp
from mediapipe.tasks.python import BaseOptions, vision

import retarget_angle as A      # 같은 폴더: A안 계산(비교용)·실물 연결·키 읽기·글자 그리기를 그대로 쓴다
import finger_guard as TG    # 엄지 보호 (11/27)
import fingertip_table

HERE = Path(__file__).resolve().parent
FINGERS = list(A.JOINTS)                       # Index, Middle, Ring, Thumb
LONG = ("Index", "Middle", "Ring")             # 손끝 위치를 맞추는 손가락
CHAIN = {"Index": (5, 6, 7, 8), "Middle": (9, 10, 11, 12), "Ring": (13, 14, 15, 16)}   # 뿌리 → 손끝
TABLE_ROW = {"Index": 0, "Middle": 1, "Ring": 2, "Thumb": 3}
GOAL_PER_OBJECT = 20   # 정식 실험: 한 사람(한 기록)당 물체마다 20번 — 화면에 "cup 7/20"
A.HANGUL_KEYS["ㅡ"] = "m"                       # 한글 입력 상태의 M

# ── B안 조절값 (단위: 손끝 위치는 mm, 각도는 °) ──
W_SMOOTH = 0.1      # 직전 각도에서 바뀐 각도²(°²)에 곱하는 벌점 — 클수록 덜 떨리지만 늦게 따라감 (손끝 오차는 mm²)
W_PRIOR = 1.0       # 엄지가 A안 엄지 각도에서 1° 벗어날 때 벌점
W_PINCH = 50.0      # 집는 중일 때 엄지-검지 간격 오차(mm)²에 곱하는 벌점 — 손끝 위치보다 훨씬 중요하게.
                    # 11/13 가짜 기록 비교: 20 → 붙여도 20 mm(닿음 30%), 50 → 17 mm(100%), 100 → 16 mm(100%)
TOUCH = 25.0       # 사람 손끝이 닿았다고 보는 간격(mm) — MediaPipe 손끝 점은 손톱 끝쪽이라 붙여도 0이 안 됨
PINCH_MM = 15.0     # 로봇 "살짝 닿음" = 손끝 점 간격(mm). 손끝 점이 껍데기 약 3 mm 안쪽이라 ⚠️ 실물로 확인할 값
PINCH_HOT = 20.0    # 로봇 엄지-검지 손끝 점이 이보다 가까운 누적 시간이 8초면 둘 다 펴기
OPEN_MIN_COS = float(np.cos(np.radians(50)))   # O 보정: 손바닥 길이 방향에서 50° 안쪽인 손가락만 '편 손가락'으로 인정

# 벌림 (11/20 시험 → 같은 날 기본으로, --no-abd 면 0)
ABD_MAX = 20.0            # 로봇 벌림 ±(°), 손가락 4개. 손끝 위치표가 계산한 범위
ABD_CONVERGE_MAX = 24.0   # --abd-limit 일 때 이웃 손가락(검지-중지·중지-약지)이 서로 쪽으로 합쳐 이만큼까지 (안 쓰면 한도 없음) — 시뮬(볼록 껍질) 최소 거리:
                          # 20~24° 검지-중지 1.2·중지-약지 0.8 mm(벌림 0과 같음) · 26° 0.4 mm · 28° −1.0 mm(겹침) → 겹치기 전 최대
                          # 손끝 점 사이(편 손가락): 벌림 0 41.5 mm · 20° 25.8 · 24° 22.8 · 30° 18.3 mm (손가락 폭 약 19 mm)
                          # 11/20 실물: 20°에선 붙일 때 86%가 한도에 걸리고 손끝 사이 27 mm → "생각보다 안 붙음" → 24°
                          # 로봇 손은 벌림 0에서도 검지-중지 6°·중지-약지 7° 벌어져 있음. 뿌리 간격 33 mm 라 겹치지 않고는 완전히 못 붙음
CLOSE_KNEE = 0.0          # 사람 이웃 손가락 사이 각도가 이보다 작으면 '붙이는 중' → 그 아래로는 CLOSE_GAIN 배로 더 모은다
                          # (5°로 하면 원래 약지를 덜 벌리는 사람은 편 손에서도 약지가 중지 쪽으로 6° 붙음 — 11/20 기록)
CLOSE_GAIN = 2.0          # 로봇 손가락 뿌리 사이가 사람보다 1.4~1.6배 넓어(33~34 mm vs 21~24 mm, 길이는 87 vs 83~97 mm 비슷)
                          # 같은 각도로 모으면 손끝이 덜 붙어 보임 → 붙일 때 키움 (벌릴 땐 SPREAD_GAIN)
                          # 11/20 실물 3회: 모임 한도 20°만 = 약지 붙음, 10° = 덜 따라감, 15° = 사람만큼(검지-중지 −8° vs −6°)
                          # → "C안처럼 붙일 땐 과장" (C안 −13°·−10°) → 붙일 때 로봇 검지-중지 −14°·중지-약지 −11°, 편 손·V 그대로
SPREAD_GAIN = 2.0         # 벌릴 때(이웃 사이가 CLOSE_KNEE 위) 그 위 몫을 이만큼 — 11/20 "벌림도 2배 해봐" (1.0 = 사람 그대로)
W_ABD0 = 0.01             # 검지·중지·약지 벌림이 0에서 1° 벗어날 때 벌점 (손끝이 안 움직이는 굽힌 자세에서 0으로 돌아오게)
ABD_GAIN = 1.0            # 로봇 손가락 옆 각도 = 사람 옆 각도(세 손가락이 같이 기운 만큼 뺀 것) × 이 값. C안은 약 1.2배로 따라감 (11/20 기록)
THUMB_SPREAD_REF = 40.0   # 사람 엄지 각도가 이만큼이면 로봇 엄지 벌림 0 (O 키 누르면 그때 각도로). 11/13~19 기록 편 손 37~47°
THUMB_SPREAD_OK = (30.0, 65.0)   # O 키 때 이 범위 안일 때만 기억 (주먹 20~24°는 안 받음)
THUMB_ABD_GAIN = 1.0      # 사람 엄지가 1° 더 붙으면 로봇 엄지 벌림 +1° (+ = 손가락 쪽, − = 바깥쪽)
THUMB_ABD_FADE = (20.0, 45.0)    # 엄지 굽힘이 20°까지는 ±20°, 45°면 0 (사이는 줄여 감)
W_ABD = 1.0               # 집기 답에서 엄지 벌림이 사람에게서 온 값을 1° 벗어날 때 벌점 (굽힘의 W_PRIOR 와 같게)

# 집기 판단 — 팀원 PR #2(리타게팅 혼합안 시험판)의 방식과 값을 가져옴 (11/13).
# 11/13 기록으로 다시 계산: 주먹을 집기로 착각 100% → 4%, 엄지가 한 프레임에 15° 넘게 건너뜀 39번 → 1번
PINCH_FAR, PINCH_NEAR = 0.5, 0.25            # 엄지-검지 손끝 거리 / 손바닥 길이(손목→중지 뿌리): 0.5 → 집기 정도 0, 0.25 → 1
PINCH_FILTER = dict(min_cut=0.4, beta=2.0)   # 집기 정도에 거는 One Euro 필터
PINCH_ON_AT, PINCH_OFF_AT, PINCH_RAMP = 0.6, 0.3, 0.25   # 0.6 넘으면 켜고 0.3 밑이면 끔 · 0.25초에 걸쳐 섞음

# 공통 출력 단계 (A안·B안 똑같이)
EDGE = 0.02         # 화면 가장자리 2% 안 = 화면 밖으로 봄 (11/13 기록에선 한 번도 안 닿음)
LOST_SEC = 0.3      # 이보다 오래 안 보이다 다시 보이면 천천히 연결
START_SEC = 0.5     # 천천히 연결하는 시간
MAX_SPEED = 400.0   # °/s. 11/13 기록 A안 빠르기 99% = 약 250°/s 보다 여유 있게. ⚠️ 실물 SCS0009 최고 속도는 확인 필요
FINGER_PTS = {"Index": (5, 6, 7, 8), "Middle": (9, 10, 11, 12), "Ring": (13, 14, 15, 16), "Thumb": (1, 2, 3, 4)}
PALM_PTS = (0, 5, 9, 13, 17)   # 손목 + 손가락 뿌리


def rot_from_to(a, b):
    """단위벡터 a를 b로 돌리는 가장 작은 회전행렬 (로드리게스)"""
    v, c = np.cross(a, b), float(a @ b)
    s = np.linalg.norm(v)
    if s < 1e-9:
        return np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K * ((1 - c) / s ** 2)


Z = np.array([0.0, 0.0, 1.0])


class HandModel:
    """로봇 손끝 위치표에서 손가락마다 '굽힘 각도 → 손끝 위치(mm)' 곡선(벌림 0) + 벌림까지 넣은 표 curve3 (--abd)"""

    def __init__(self, tb):
        jk = np.abs(tb["abd"]) <= ABD_MAX + 1e-6
        self.abd = tb["abd"][jk].astype(float)
        self.j0 = j0 = int(np.argmin(np.abs(self.abd)))
        self.flex, self.curve, self.curve3, self.pivot, self.open_dir, self.L = {}, {}, {}, {}, {}, {}
        for f in FINGERS:
            keep = (tb["flex"] >= A.ROBOT_OPEN - 1e-6) & (tb["flex"] <= A.CLOSE_MAX[f] + 1e-6)
            self.flex[f] = tb["flex"][keep].astype(float)
            self.curve3[f] = tb["tips"][TABLE_ROW[f]][keep][:, jk].astype(float)   # (굽힘, 벌림, 3)
            self.curve[f] = self.curve3[f][:, j0]
            self.pivot[f] = tb["pivots"][TABLE_ROW[f]].astype(float)
            d = self.curve[f][0] - self.pivot[f]            # 가장 편 자세(−30°)의 손가락 방향
            self.L[f] = float(np.linalg.norm(d))
            self.open_dir[f] = d / self.L[f]
        # 검지 각도 × 엄지 각도 → 손끝 점 간격(mm) (벌림 0)
        self.gap = np.linalg.norm(self.curve["Index"][:, None, :] - self.curve["Thumb"][None, :, :], axis=-1)
        self._gap_by_iabd = {}                              # 검지 벌림 칸 → (검지 굽힘, 엄지 굽힘, 엄지 벌림) 간격표
        # 엄지 벌림 허용: 굽힘 20°까지 ±20°, 45°면 0 (사이는 줄여 감) → (엄지 굽힘, 엄지 벌림) True/False
        lim = ABD_MAX * np.clip((THUMB_ABD_FADE[1] - self.flex["Thumb"]) / (THUMB_ABD_FADE[1] - THUMB_ABD_FADE[0]), 0.0, 1.0)
        self.thumb_ok = np.abs(self.abd)[None, :] <= lim[:, None] + 1e-6
        # 이웃 손가락이 서로 쪽으로 모이는 각도 = 중지 − 검지, 약지 − 중지 (+ 벌림 = 검지 쪽) → (검지, 중지, 약지 벌림) True/False
        a = self.abd
        self.long_ok = ((a[None, :, None] - a[:, None, None] <= ABD_CONVERGE_MAX + 1e-6)
                        & (a[None, None, :] - a[None, :, None] <= ABD_CONVERGE_MAX + 1e-6))

    def gap3(self, j_index=None):
        """(검지 굽힘, 엄지 굽힘, 엄지 벌림) → 손끝 점 간격(mm), 검지 벌림 칸 j_index (None = 벌림 0). 처음 쓸 때 계산해 둠"""
        j = self.j0 if j_index is None else j_index
        if j not in self._gap_by_iabd:
            self._gap_by_iabd[j] = np.linalg.norm(self.curve3["Index"][:, j][:, None, None, :] - self.curve3["Thumb"][None],
                                                  axis=-1).astype(np.float32)
        return self._gap_by_iabd[j]

    def idx(self, f, deg):
        return int(np.argmin(np.abs(self.flex[f] - deg)))

    def aidx(self, deg):
        return int(np.argmin(np.abs(self.abd - deg)))

    def tip(self, f, deg, abd=0.0):
        return self.curve3[f][self.idx(f, deg), self.aidx(abd)]

    def pinch_gap(self, deg_index, deg_thumb, abd_thumb=0.0, abd_index=0.0):
        return float(self.gap3(self.aidx(abd_index))[self.idx("Index", deg_index), self.idx("Thumb", deg_thumb), self.aidx(abd_thumb)])


def to_mm(world):
    return np.array([[q.x, q.y, q.z] for q in world]) * 1000.0


def palm_frame(P):
    """사람 손바닥 좌표축(행 = x, y, z). z = 손목→중지 뿌리, y = 새끼 뿌리→검지 뿌리(검지 쪽),
    x = y × z = 손바닥 앞 (실제 오른손일 때 — 거울 화면의 손은 왼손으로 보여 x가 뒤집힌다)"""
    z = P[9] - P[0]
    z /= np.linalg.norm(z) + 1e-9
    y = P[5] - P[17]
    y -= (y @ z) * z
    y /= np.linalg.norm(y) + 1e-9
    return np.stack([np.cross(y, z), y, z])


def human_features(P):
    """21점(mm) → 손가락별 (뿌리→손끝 벡터 [손바닥 좌표], 손가락 길이), 엄지-검지 손끝 간격"""
    R = palm_frame(P)
    vec, length = {}, {}
    for f, ch in CHAIN.items():
        vec[f] = R @ (P[ch[-1]] - P[ch[0]])
        length[f] = float(sum(np.linalg.norm(P[b] - P[a]) for a, b in zip(ch[:-1], ch[1:])))
    return vec, length, float(np.linalg.norm(P[4] - P[8]))


def thumb_spread(P):
    """사람 엄지 뿌리 뼈(1→2번 점)가 손바닥 면(y·z)에서 손가락 방향(z)과 벌어진 각도(°). 클수록 바깥(검지 쪽)으로 벌림.
    손바닥 앞(x)은 안 써서 거울·왼손 문제와 상관없음"""
    m = palm_frame(P) @ (P[2] - P[1])
    return float(np.degrees(np.arctan2(m[1], m[2])))


def safe_abd(model, deg_index, abd_index, deg_thumb, want):
    """평소 답의 엄지 벌림 = 사람에게서 온 값(want). 엄지 굽힘에 따른 허용 범위(THUMB_ABD_FADE) 안에서,
    벌림 때문에 엄지-검지 손끝 점이 PINCH_MM 보다 가까워지면 (벌림 0일 때 이미 더 가까우면 그 간격보다) 그 안쪽으로는 안 감
    → 허용되는 값 중 want 에 가장 가까운 것"""
    k = model.idx("Thumb", deg_thumb)
    g = model.gap3(model.aidx(abd_index))[model.idx("Index", deg_index), k]   # 엄지 벌림마다 간격
    floor = min(PINCH_MM, float(g[model.j0])) - 1e-6
    ok = model.thumb_ok[k] & (g >= floor)                       # 벌림 0은 항상 들어 있음
    lim = float(np.max(np.abs(model.abd[model.thumb_ok[k]])))
    want = float(np.clip(want, -lim, lim))
    if ok[model.aidx(want)]:
        return want
    cand = model.abd[ok]
    return float(cand[np.argmin(np.abs(cand - want))])


def targets(model, R, vec, length):
    """사람 뿌리→손끝 벡터 → 로봇 손끝 목표 위치(mm, 로봇 손바닥 좌표). R = 사람 편 방향 → 로봇 편 방향 회전"""
    return {f: model.pivot[f] + (model.L[f] / max(length[f], 1e-6)) * (R[f] @ vec[f]) for f in LONG}


def _elev(v):
    """로봇 손바닥 좌표 벡터의 옆(y) 쪽 각도(°). + = 검지 쪽"""
    return float(np.degrees(np.arctan2(v[1], np.hypot(v[0], v[2]))))


def spread_targets(model, tgt, vec, ratio):
    """--abd: 검지·중지·약지 손끝 목표의 옆 각도를 다시 정한다 (뿌리에서 거리·앞뒤 방향은 그대로).
    사람 손가락 옆 각도 = 손바닥 좌표에서 뿌리→손끝이 검지 쪽(y)으로 기운 각도 (O 와 상관없이 그대로 — C안처럼).
    세 손가락이 같이 기운 만큼(편 손가락일수록 크게 친 평균)을 빼고 ABD_GAIN 배 → 로봇 손가락도 그 옆 각도로.
    11/20 실물 기록: O 대비 차이만 따라가면 편 손 때 벌어져 있던 17°가 로봇 0°가 돼 V 가 4°만 벌어짐,
    또 V 때 검지·중지가 같이 약지 쪽으로 12°쯤 기울게 잡힘 (손바닥 좌표가 같이 돈 것). C안은 사람 각도를 거의 그대로 써서 V·벌렸다 오므리기를 따라함.
    vec = 사람 뿌리→손끝 (손바닥 좌표) · ratio = A안 굽힘 비율(0 편 손 ~ 1 주먹). → (새 목표, 사람 옆 각도, 같이 기운 각도)"""
    lat, w = {}, {}
    for f in LONG:
        lat[f] = _elev(vec[f])
        w[f] = float(np.clip(1.0 - ratio[f], 0.0, 1.0))
    sw = sum(w.values())
    common = sum(w[f] * lat[f] for f in LONG) / sw if sw > 1e-6 else 0.0
    want = {f: ABD_GAIN * (lat[f] - common) for f in LONG}
    # 과장: 이웃 사이 각도(검지−중지, 중지−약지)가 CLOSE_KNEE 아래(붙임)면 그 몫을 CLOSE_GAIN 배, 위(벌림)면 SPREAD_GAIN 배 (중지 기준).
    # 굽은 손가락은 옆 각도가 엉터리라 두 손가락이 편 만큼만 (w)
    for a, b, sign in (("Index", "Middle", 1.0), ("Ring", "Middle", -1.0)):
        gap = sign * (want[a] - want[b])                          # 이웃 사이 각도 (+ = 벌어짐)
        gain = CLOSE_GAIN if gap < CLOSE_KNEE else SPREAD_GAIN
        g = 1.0 + (gain - 1.0) * min(w[a], w[b])
        want[a] = want[b] + sign * (CLOSE_KNEE + g * (gap - CLOSE_KNEE))
    out = {}
    for f in LONG:
        u = tgt[f] - model.pivot[f]
        phi = np.radians(np.clip(want[f], -80.0, 80.0))
        xz = np.array([u[0], 0.0, u[2]])
        if np.linalg.norm(xz) < 1e-6:
            xz = np.array([model.open_dir[f][0], 0.0, model.open_dir[f][2]])
        xz /= np.linalg.norm(xz)
        out[f] = model.pivot[f] + np.linalg.norm(u) * (np.cos(phi) * xz + np.sin(phi) * np.array([0.0, 1.0, 0.0]))
    return out, lat, common


def solve_long_abd(model, tgt, prev, prev_abd, ws):
    """--abd: 검지·중지·약지의 굽힘 × 벌림을 같이 고른다. 손가락마다 벌림 칸별로 가장 좋은 굽힘을 구해 두고,
    이웃 손가락이 서로 쪽으로 ABD_CONVERGE_MAX 넘게 안 모이는(long_ok) 세 벌림 조합 중 합이 가장 작은 것 (21³ 조합)
    → (굽힘, 벌림, 벌림 칸 번호)"""
    a = model.abd
    best_k, best_c = {}, {}
    for f in LONG:
        C = (np.sum((model.curve3[f] - tgt[f]) ** 2, axis=-1)
             + (ws * (model.flex[f] - prev[f]) ** 2)[:, None]
             + (ws * (a - prev_abd[f]) ** 2 + W_ABD0 * a ** 2)[None, :])
        best_k[f], best_c[f] = np.argmin(C, axis=0), np.min(C, axis=0)
    E = best_c["Index"][:, None, None] + best_c["Middle"][None, :, None] + best_c["Ring"][None, None, :]
    j = dict(zip(LONG, np.unravel_index(int(np.argmin(np.where(model.long_ok, E, np.inf))), E.shape)))
    flex = {f: float(model.flex[f][best_k[f][j[f]]]) for f in LONG}
    return flex, {f: float(a[j[f]]) for f in LONG}, j


def solve_b(model, tgt, thumb_prior, pinch_h, s_index, prev, mix, smooth=None, abd_prior=None, prev_abd=None):
    """B안 각도 고르기. 중지·약지는 따로, 검지·엄지는 같이 (집기 간격 때문). 표 전체를 한 번에 계산 (1 ms 안쪽)
    mix = 집기 섞기 0~1: '평소 답'(집기 무시)과 '집기 답'(간격 맞춤)을 이만큼 섞는다.
    abd_prior = 사람에게서 온 엄지 벌림(°)이 있으면 --abd: 손가락 4개 벌림까지 고름 (prev_abd = 직전 벌림).
    None 이면 벌림 0 (옛 B안과 똑같은 답). → (굽힘, 목표 간격, 벌림)
    (11/13 전에는 집기 벌점을 사람 간격에 따라 바로 키웠다 → 켜지는 순간 로봇 간격 171 mm · 목표 60 mm 라
     벌점이 조금만 생겨도 엄지가 한 프레임에 37° 건너뜀)"""
    ws = W_SMOOTH if smooth is None else smooth
    out = {}
    cT = W_PRIOR * (model.flex["Thumb"] - thumb_prior) ** 2 + ws * (model.flex["Thumb"] - prev["Thumb"]) ** 2
    goal = PINCH_MM + s_index * max(0.0, pinch_h - TOUCH)     # 로봇 엄지-검지 손끝 점 목표 간격

    if abd_prior is None:                                       # 벌림 0 (--no-abd, 11/13 비교 조건)
        cost = {}
        for f in LONG:
            cost[f] = np.sum((model.curve[f] - tgt[f]) ** 2, axis=1) + ws * (model.flex[f] - prev[f]) ** 2
        for f in ("Middle", "Ring"):
            out[f] = float(model.flex[f][np.argmin(cost[f])])

        def pick(w):
            E = cost["Index"][:, None] + cT[None, :] + w * (model.gap - goal) ** 2
            i, k = np.unravel_index(int(np.argmin(E)), E.shape)
            return float(model.flex["Index"][i]), float(model.flex["Thumb"][k])

        out["Index"], out["Thumb"] = pick(0.0)
        if mix > 0:
            pi, pt = pick(W_PINCH)
            out["Index"] += mix * (pi - out["Index"])
            out["Thumb"] += mix * (pt - out["Thumb"])
        return out, goal, {f: 0.0 for f in FINGERS}

    # --abd: 평소 답 = 검지·중지·약지 굽힘×벌림 (이웃 조건) + 엄지 굽힘(벌림 0일 때와 같은 방식) + 엄지 벌림(사람 값, 안전 범위)
    out, abd, j = solve_long_abd(model, tgt, prev, prev_abd, ws)
    out["Thumb"] = float(model.flex["Thumb"][np.argmin(cT)])
    abd["Thumb"] = safe_abd(model, out["Index"], abd["Index"], out["Thumb"], abd_prior)
    if mix > 0:
        # 집기 답: 검지 벌림은 평소 답 그대로 두고 검지 굽힘·엄지 굽힘·엄지 벌림을 같이 골라 간격을 맞춘다
        # 표 약 23만 칸 → float32 · 제자리 계산 (그냥 쓰면 프레임마다 약 6 ms)
        jI = j["Index"]
        cI = (np.sum((model.curve3["Index"][:, jI] - tgt["Index"]) ** 2, axis=1)
              + ws * (model.flex["Index"] - prev["Index"]) ** 2)
        E = np.subtract(model.gap3(jI), np.float32(goal), dtype=np.float32)
        np.square(E, out=E)
        E *= np.float32(W_PINCH)
        E += (cI[:, None] + cT[None, :]).astype(np.float32)[:, :, None]
        E += np.where(model.thumb_ok, W_ABD * (model.abd - abd_prior) ** 2, np.inf).astype(np.float32)[None]
        i, k, ja = np.unravel_index(int(np.argmin(E)), E.shape)
        out["Index"] += mix * (float(model.flex["Index"][i]) - out["Index"])
        out["Thumb"] += mix * (float(model.flex["Thumb"][k]) - out["Thumb"])
        abd["Thumb"] += mix * (float(model.abd[ja]) - abd["Thumb"])
    return out, goal, abd


def pinch_amount(P, index_ratio):
    """사람 집기 정도 0~1 (팀원 PR #2 의 pinch_amount). P = 21점 (단위 상관없음), index_ratio = A안 검지 비율 0~1
    주먹도 엄지가 검지 근처라 집기로 착각하기 쉽다 → 두 가지로 거른다
      · 엄지 끝이 검지 끝(8)보다 검지 가운데 마디(6·7)에 훨씬 가까우면 = 주먹에서 엄지가 검지 위에 얹힌 것
      · 검지가 주먹만큼(A안 비율 0.85 이상) 굽었으면 집기 아님"""
    tip = np.linalg.norm(P[4] - P[8])
    near = np.clip((PINCH_FAR - tip / (np.linalg.norm(P[9] - P[0]) + 1e-9)) / (PINCH_FAR - PINCH_NEAR), 0.0, 1.0)
    q = tip / (min(np.linalg.norm(P[4] - P[6]), np.linalg.norm(P[4] - P[7])) + 1e-9)
    on_tip = np.clip((3.0 - q) / 2.0, 0.0, 1.0)
    not_fist = np.clip((0.85 - index_ratio) / 0.25, 0.0, 1.0)
    return float(near * on_tip * not_fist)


class OneEuro:
    """One Euro 필터 (Casiez 2012): 값이 빨리 변하면 덜 거르고, 가만히 있으면 많이 거름 (팀원 PR #2 와 같음)"""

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


class PinchState:
    """집기 켜짐/꺼짐 (0.6 넘으면 켜고 0.3 밑이면 끔) + PINCH_RAMP 초에 걸쳐 0↔1 로 넘어가는 섞기 값 (팀원 PR #2)"""

    def __init__(self):
        self.on, self.mix = False, 0.0

    def __call__(self, amount, dt):
        if not self.on and amount > PINCH_ON_AT:
            self.on = True
        elif self.on and amount < PINCH_OFF_AT:
            self.on = False
        step = dt / PINCH_RAMP
        self.mix = min(1.0, self.mix + step) if self.on else max(0.0, self.mix - step)
        return self.mix


def seen_fingers(N):
    """화면 좌표 21점(0~1) → 화면 안에 다 들어온 손가락 이름들. 손목·손가락 뿌리가 하나라도 밖이면 빈 집합"""
    inside = np.all((N[:, :2] > EDGE) & (N[:, :2] < 1 - EDGE), axis=1)
    if not inside[list(PALM_PTS)].all():
        return set()
    return {f for f, pts in FINGER_PTS.items() if inside[list(pts)].all()}


def keep_apart(side):
    """--abd 보내기 직전: 이웃 손가락(검지-중지·중지-약지)이 서로 쪽으로 ABD_CONVERGE_MAX 넘게 모여 있으면
    넘는 만큼 둘을 벌린다 (반씩, 한쪽이 ±ABD_MAX 에 닿으면 나머지를 다른 쪽이). 화면 밖 손가락은 벌림을 유지해서
    계산 답과 달라질 수 있어 한 번 더 확인. side 를 바로 고침"""
    for _ in range(50):
        done = True
        for a, b in (("Index", "Middle"), ("Middle", "Ring")):
            over = side[b] - side[a] - ABD_CONVERGE_MAX             # + 벌림 = 검지 쪽 → 중지 − 검지 = 모인 각도
            if over > 1e-9:
                done = False
                na = min(ABD_MAX, side[a] + over / 2)
                side[b] = max(-ABD_MAX, side[b] - (over - (na - side[a])))
                side[a] = na
        if done:
            return


def step_toward(cur, goal, dt):
    """한 프레임에 MAX_SPEED × dt 까지만 움직이기"""
    s = MAX_SPEED * dt
    return cur + float(np.clip(goal - cur, -s, s))


class OutputStage:
    """A안·B안 공통 출력 단계. 손가락마다:
      1) 화면 안에 없으면 직전 각도 유지
      2) 처음 보이거나 LOST_SEC 넘게 안 보이다 다시 보이면 START_SEC 동안 '그때 자세 → 사람 자세'로 섞어 옮김
      3) 속도 제한 (MAX_SPEED)"""

    def __init__(self):
        self.out = {f: A.ROBOT_OPEN for f in FINGERS}
        self.base = dict(self.out)
        self.mix = {f: 0.0 for f in FINGERS}
        self.unseen = {f: float("inf") for f in FINGERS}   # 안 보인 시간(초). 처음 = 무한

    def __call__(self, raw, seen, dt):
        for f in FINGERS:
            if f not in seen:
                self.unseen[f] += dt
                continue
            if self.unseen[f] > LOST_SEC:
                self.base[f], self.mix[f] = self.out[f], 0.0
            self.unseen[f] = 0.0
            self.mix[f] = min(1.0, self.mix[f] + dt / START_SEC)
            goal = self.base[f] + self.mix[f] * (raw[f] - self.base[f])
            self.out[f] = step_toward(self.out[f], goal, dt)
        return dict(self.out)


class Retargeter:
    """프레임마다 A안·B안을 같이 계산 (같은 손동작 비교용). 손 놓치면 마지막 값 유지"""

    def __init__(self, model, smooth=None, abd=False):
        self.m = model
        self.smooth = smooth                                   # None = W_SMOOTH. 사진 한 장 시험은 0
        self.abd_on = abd                                      # True = B안 벌림도 계산 (--abd)
        self.spread, self.spread_ref = None, THUMB_SPREAD_REF  # 사람 엄지 각도(평균) · 로봇 엄지 벌림 0 기준
        self.b_abd = {f: 0.0 for f in FINGERS}                 # B안 벌림(°)
        self.lat, self.lat_common = {f: 0.0 for f in LONG}, 0.0   # --abd: 사람 손가락 옆 각도 · 세 손가락이 같이 기운 각도
        self.ratio = {f: 0.0 for f in FINGERS}                 # A안 (retarget_angle.py 와 같은 방식)
        self.a = {f: A.ROBOT_OPEN for f in FINGERS}
        self.b = {f: A.ROBOT_OPEN for f in FINGERS}
        self.vec, self.len, self.pinch = None, None, None      # B안 입력 (A안과 같은 SMOOTH 로 평균)
        self.tgt, self.goal, self.ms = {}, PINCH_MM, 0.0
        self.amount, self.mix = 0.0, 0.0                       # 집기 정도(0~1) · 섞기(0~1)
        self.pinch_filter, self.pinch_state = OneEuro(**PINCH_FILTER), PinchState()
        self.human = {}
        self.calibrate_open(None)

    def calibrate_open(self, vec=None):
        """O 키: 지금 사람 손가락 방향을 '쭉 편 방향'으로 기억 → 로봇의 가장 편 자세(−30°) 방향에 맞춘다.
        누르기 전 기본값 = 손바닥 길이 방향(z). MediaPipe 는 편 손도 손바닥 쪽으로 15° 안팎 기울게 잡는 일이 많아 O 를 권장.
        손바닥 길이 방향에서 50° 넘게 굽은 손가락은 무시 (주먹으로 O 를 누른 경우). → 기억한 손가락 목록"""
        if vec is None:
            self.human_open, ok = {f: Z for f in LONG}, list(LONG)
        else:
            ok = []
            for f in LONG:
                u = vec[f] / (np.linalg.norm(vec[f]) + 1e-9)
                if u[2] > OPEN_MIN_COS:
                    self.human_open[f] = u
                    ok.append(f)
        self.R = {f: rot_from_to(self.human_open[f], self.m.open_dir[f]) for f in LONG}
        return ok

    def calibrate_spread(self):
        """O 키 (--abd): 지금 사람 엄지 각도를 '로봇 엄지 벌림 0'으로 기억. 엄지를 편 각도일 때만 → 기억했으면 True"""
        if self.spread is None or not (THUMB_SPREAD_OK[0] <= self.spread <= THUMB_SPREAD_OK[1]):
            return False
        self.spread_ref = self.spread
        return True

    def abd_prior(self):
        """사람 엄지 각도 → 로봇 엄지 벌림(°). 기준보다 붙으면 +(손가락 쪽), 벌어지면 −(바깥쪽)"""
        return float(np.clip(THUMB_ABD_GAIN * (self.spread_ref - self.spread), -ABD_MAX, ABD_MAX))

    def update(self, world, dt=0.05, seen=None):
        """dt = 직전 프레임에서 지난 시간(초) · seen = 화면 안에 다 들어온 손가락 (None = 전부)"""
        S = A.SMOOTH
        self.human = A.finger_bends(world)
        for f in FINGERS:                                      # A안
            self.ratio[f] = (1 - S) * self.ratio[f] + S * A.to_ratio(f, self.human[f])
            self.a[f] = A.robot_bend(self.ratio[f], f)
        t = time.perf_counter()                                # B안
        P = to_mm(world)
        vec, length, pinch = human_features(P)
        spread = thumb_spread(P)
        self.spread = spread if self.spread is None else (1 - S) * self.spread + S * spread
        if seen is None or {"Index", "Thumb"} <= seen:          # 엄지·검지가 화면 밖이면 집기 판단은 직전 값 유지
            self.amount = pinch_amount(P, float(np.clip(A.to_ratio("Index", self.human["Index"]), 0.0, 1.0)))
            self.mix = self.pinch_state(float(np.clip(self.pinch_filter(self.amount, dt), 0.0, 1.0)), dt)
        if self.vec is None:
            self.vec, self.len, self.pinch = vec, length, pinch
        else:
            self.vec = {f: (1 - S) * self.vec[f] + S * vec[f] for f in LONG}
            self.len = {f: (1 - S) * self.len[f] + S * length[f] for f in LONG}
            self.pinch = (1 - S) * self.pinch + S * pinch
        self.tgt = targets(self.m, self.R, self.vec, self.len)
        if self.abd_on:                                        # 옆 각도: 같이 기운 만큼 빼고 키우기 (V 손가락)
            self.tgt, self.lat, self.lat_common = spread_targets(self.m, self.tgt, self.vec, self.ratio)
        s_index = self.m.L["Index"] / max(self.len["Index"], 1e-6)
        self.b, self.goal, self.b_abd = solve_b(self.m, self.tgt, self.a["Thumb"], self.pinch, s_index, self.b, self.mix,
                                                self.smooth, self.abd_prior() if self.abd_on else None, self.b_abd)
        self.ms = (time.perf_counter() - t) * 1000.0

    def err(self, cmd, abd=None):
        """손끝 오차(mm) = 그 각도(·벌림)에서 로봇 손끝 ↔ 목표 위치 (검지·중지·약지)"""
        abd = abd or {}
        return {f: float(np.linalg.norm(self.m.tip(f, cmd[f], abd.get(f, 0.0)) - self.tgt[f])) for f in LONG}

    def gap(self, cmd, abd=None):
        abd = abd or {}
        return self.m.pinch_gap(cmd["Index"], cmd["Thumb"], abd.get("Thumb", 0.0), abd.get("Index", 0.0))


def draw_hand_mirror(img, hand):
    """원래 카메라 화면에서 찾은 21점을 거울 화면 위에 그림"""
    h, w = img.shape[:2]
    pts = [(int((1 - q.x) * w), int(q.y * h)) for q in hand]
    for a, b in A.CONN:
        cv2.line(img, pts[a], pts[b], (255, 255, 255), 2, cv2.LINE_AA)
    for x, y in pts:
        cv2.circle(img, (x, y), 4, (77, 122, 31), -1, cv2.LINE_AA)


def draw_panel(img, rt, oa, ob, sent, fingers, mode, status, seen, side=None, brief=False):
    """oa·ob = 공통 출력 단계를 거친 A안·B안 각도 · side = 보내는 벌림 (C안 · --abd 의 B안)
    brief = 맨 위 상태 한 줄만 (11/27: 시범 기록 중엔 손가락별 숫자를 빼서 손 화면을 깔끔하게)"""
    side = side or {}
    if brief:
        A.text(img, status, (15, 35), 0.6)
        return
    x0, y0 = 15, 70
    ea, eb = (rt.err(oa), rt.err(ob, rt.b_abd)) if rt.tgt else ({}, {})    # 손을 아직 한 번도 못 찾았으면 목표가 없음
    for i, f in enumerate(FINGERS):
        y = y0 + i * 50
        col = (255, 255, 255) if f in fingers else (140, 140, 140)
        if not rt.human:
            A.text(img, f"{f:6s}  -", (x0, y), color=col)
            continue
        a1, a2 = A.servo_deg(f, sent[f], side.get(f, 0.0))
        m1, m2 = A.FINGERS_IDS[f]
        if f in LONG:
            extra = f"tip err A {ea[f]:3.0f} / B {eb[f]:3.0f} mm"
        else:
            extra = f"pinch gap A {rt.gap(oa):3.0f} / B {rt.gap(ob, rt.b_abd):3.0f} mm (goal {rt.goal:.0f})"
        hold = "" if f in seen else "   OFF-SCREEN: hold"
        A.text(img, f"{f}  A {oa[f]:+4.0f}  B {ob[f]:+4.0f}   {extra}{hold}", (x0, y), 0.45,
               col if f in seen else (60, 160, 255))
        A.text(img, f"   -> {mode} sent  ID{m1} {a1:+.0f} / ID{m2} {a2:+.0f}"
               + (f"   side {side.get(f, 0.0):+.0f}" if rt.abd_on else ""), (x0, y + 18), 0.4, col)
    A.text(img, f"human pinch {rt.pinch:.0f} mm  pinch {rt.amount:.2f} -> mix {rt.mix:.2f}  solve {rt.ms:.2f} ms"
           if rt.human else "", (x0, y0 + 205), 0.45)
    A.text(img, status, (15, 35), 0.6)


def log_header():
    cols = ["t", "mode", "test", "solve_ms", "human_pinch_mm", "pinch_goal_mm", "pinch_amount", "pinch_mix", "gap_a_mm", "gap_b_mm"]
    cols += [f"{f}_{k}" for f in FINGERS
             for k in ("human_deg", "a_raw_deg", "b_raw_deg", "a_deg", "b_deg", "sent_deg", "seen",
                       "c_live_deg", "c_live_abd_deg", "sent_abd_deg")]   # c_live = --with-c 때 실시간 C안 (아니면 빈 값)
    cols += [f"{f}_{k}" for f in LONG for k in ("tgt_x", "tgt_y", "tgt_z", "err_a_mm", "err_b_mm")]
    cols += [f"lm{i}_{c}" for i in range(21) for c in "xyz"]      # 실제 크기 21점 (mm, 원래 카메라 화면)
    cols += [f"nlm{i}_{c}" for i in range(21) for c in "xyz"]     # 화면 좌표 21점 (0~1) — C안(공식 방식) 재계산용
    cols += [f"fsr_{f}" for f in FINGERS]                          # 힘센서 0~1023 (--fsr 일 때만, 아니면 nan)
    return cols


def norm_arr(lms):
    return np.array([[q.x, q.y, q.z] for q in lms])


def log_row(t, mode, test, rt, oa, ob, sent, seen, P, N, c_live=None, side=None, fsr=None):
    """oa·ob = 공통 출력 단계를 거친 A안·B안 · P = 실제 크기 21점 (mm), N = 화면 좌표 21점 — 둘 다 원래 카메라 화면 기준
    c_live = 실시간 C안 {손가락: (굽힘, 벌림)} (--with-c 때만) · side = 보낸 벌림 · fsr = 힘센서 {손가락: 0~1023} (없으면 nan)"""
    ea, eb = rt.err(oa), rt.err(ob, rt.b_abd)
    nan = float("nan")
    row = [f"{t:.3f}", mode, str(test), f"{rt.ms:.3f}", f"{rt.pinch:.1f}", f"{rt.goal:.1f}", f"{rt.amount:.3f}",
           f"{rt.mix:.3f}", f"{rt.gap(oa):.1f}", f"{rt.gap(ob, rt.b_abd):.1f}"]
    row += [f"{v:.1f}" for f in FINGERS
            for v in (rt.human[f], rt.a[f], rt.b[f], oa[f], ob[f], sent[f], float(f in seen),
                      *(c_live[f] if c_live else (nan, nan)), (side or {}).get(f, 0.0))]
    row += [f"{v:.1f}" for f in LONG for v in (*rt.tgt[f], ea[f], eb[f])]
    row += [f"{v:.1f}" for v in P.ravel()]
    row += [f"{v:.5f}" for v in N.ravel()]
    row += [f"{(fsr or {}).get(f, nan):.0f}" for f in FINGERS]
    return row


class FsrReader:
    """힘센서 나노 값을 뒤에서 계속 읽는다. 'Index:12 Middle:0 Ring:3 Thumb:0' (쉼표 구분도 OK) 한 줄 = 4개"""
    PAIR = re.compile(r"(Index|Middle|Ring|Thumb):(\d+)")

    def __init__(self, port, baud=115200):
        try:
            import serial
        except ImportError:
            sys.exit("--fsr 는 pyserial 이 필요해요 → pip install pyserial")
        try:
            self.ser = serial.Serial(port, baud, timeout=0.2)     # 열면 나노가 재시작 → 약 2초 뒤부터 값이 들어옴
        except serial.SerialException as e:
            sys.exit(f"힘센서 포트 {port} 를 못 열었어요 → 아두이노 IDE 시리얼 플로터·모니터를 닫고 다시 ({e})")
        self.val = {f: float("nan") for f in FINGERS}
        self.stamp = 0.0
        self.hist = deque(maxlen=1500)                           # (시각, 4개 값) — 그래프용
        self.lock = threading.Lock()
        self.alive = True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while self.alive:
            try:
                line = self.ser.readline().decode("ascii", "ignore")
            except Exception:
                break
            got = dict(self.PAIR.findall(line))
            if len(got) == 4:
                now = time.monotonic()
                self.val = {f: float(got[f]) for f in FINGERS}
                self.stamp = now
                with self.lock:
                    self.hist.append((now, tuple(self.val[f] for f in FINGERS)))

    def fresh(self):
        return time.monotonic() - self.stamp < 0.5               # 0.5초 넘게 안 들어오면 끊긴 것

    def history(self):
        with self.lock:
            return list(self.hist)

    def close(self):
        self.alive = False
        self.ser.close()


FSR_COL = {"Index": (20, 175, 240), "Middle": (80, 190, 50), "Ring": (235, 130, 55), "Thumb": (225, 95, 170)}  # 배선 그림 색 (BGR)
FSR_SEC = 10.0                                 # 그래프에 보이는 시간 (초)


def _put(img, s, xy, scale=0.5, color=(230, 230, 230)):
    cv2.putText(img, s, xy, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def fsr_graph(width, fsr, h=200):
    """창 아래에 붙일 힘센서 그래프 (아두이노 시리얼 플로터처럼 최근 10초, 0~1023)"""
    g = np.full((h, width, 3), 25, np.uint8)
    top, bot, left, right = 34, h - 12, 46, width - 12
    ypix = lambda v: int(bot - (bot - top) * min(max(v, 0.0), 1023.0) / 1023.0)
    for v in (0, 256, 512, 768, 1023):
        cv2.line(g, (left, ypix(v)), (right, ypix(v)), (60, 60, 60), 1)
        _put(g, str(v), (4, ypix(v) + 4), 0.38, (150, 150, 150))
    _put(g, f"FSR  last {FSR_SEC:.0f} s", (right - 120, 22), 0.45, (150, 150, 150))
    if not fsr.fresh():
        _put(g, "FSR: no data - check Nano USB / close Arduino plotter", (left, 22), 0.55, (60, 60, 255))
    else:
        step = max(120, min(170, (right - 140 - left) // 4))
        for i, f in enumerate(FINGERS):
            _put(g, f"{f} {fsr.val[f]:.0f}", (left + i * step, 22), 0.6, FSR_COL[f])
    now = time.monotonic()
    hist = [(t, v) for t, v in fsr.history() if now - t <= FSR_SEC]
    for i, f in enumerate(FINGERS):
        pts = [(int(right - (right - left) * (now - t) / FSR_SEC), ypix(v[i])) for t, v in hist]
        if len(pts) > 1:
            cv2.polylines(g, [np.array(pts, np.int32)], False, FSR_COL[f], 2, cv2.LINE_AA)
    return g


# ── 화면 가운데 큰 안내 (11/27: 캠 화면 작은 글자가 노트북에서 하나도 안 보임 → 지금 누를 키를 크게) ──
# 화면에만 그린다. 기록(teleop_*.csv · demo_*) 열·키·흐름은 그대로.
GUIDE_FONTS = ("C:/Windows/Fonts/malgunbd.ttf", "C:/Windows/Fonts/malgun.ttf",          # 윈도우 맑은 고딕
               "/System/Library/Fonts/AppleSDGothicNeo.ttc", "/Library/Fonts/AppleGothic.ttf")   # 맥
_guide_cache = {}


def _guide_font(px):
    try:
        from PIL import ImageFont
    except ImportError:
        return None
    path = next((p for p in GUIDE_FONTS if Path(p).exists()), None)
    try:
        return ImageFont.truetype(path, px) if path else None
    except OSError:
        return None


def _render_guide(main, sub, color, w, H):
    """반투명 검은 띠 + 큰 글자 → (BGR 그림, 0~1 투명도). 한글 글꼴이 없으면 영어 대신 쓰는 en 글자로"""
    big = int(H * (0.22 if len(main) <= 2 else 0.12))           # 1·2 세기는 더 크게
    small = int(H * 0.06)
    bh = big + (small + int(H * 0.03) if sub else 0) + int(H * 0.06)
    fm, fs = _guide_font(big), _guide_font(small)
    if fm is None or fs is None:                                 # 한글 글꼴 없음 → 대신 cv2 영어 (main/sub 가 영어일 때만 제대로 보임)
        img = np.zeros((bh, w, 3), np.uint8)
        for s, px, y in ((main, big, int(H * 0.03) + big), (sub, small, bh - int(H * 0.03))):
            if s:
                sc = px / 30.0
                tw = cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, sc, max(2, px // 12))[0][0]
                cv2.putText(img, s, ((w - tw) // 2, y), cv2.FONT_HERSHEY_SIMPLEX, sc, color, max(2, px // 12), cv2.LINE_AA)
        alpha = np.where(img.any(axis=2, keepdims=True), 1.0, 0.6)
        return img, alpha
    from PIL import Image, ImageDraw
    rgba = Image.new("RGBA", (w, bh), (0, 0, 0, 150))           # 손이 비쳐 보이게 (시범 기록 중엔 뒤 숫자 줄이 없음)
    d = ImageDraw.Draw(rgba)
    rgb = (color[2], color[1], color[0], 255)
    y = int(H * 0.03)
    for s, f, px, fill in ((main, fm, big, rgb), (sub, fs, small, (235, 235, 235, 255))):
        if not s:
            continue
        x0, y0, x1, y1 = d.textbbox((0, 0), s, font=f)
        if x1 - x0 > w - 16:                                     # 칸보다 길면 글자를 줄여서 다 보이게
            f = _guide_font(max(10, int(px * (w - 16) / (x1 - x0)))) or f
            x0, y0, x1, y1 = d.textbbox((0, 0), s, font=f)
        d.text(((w - (x1 - x0)) // 2 - x0, y - y0), s, font=f, fill=fill)
        y += (px if f is fm else (y1 - y0)) + int(H * 0.03)
    a = np.asarray(rgba).astype(np.float32)
    return a[:, :, 2::-1].copy(), a[:, :, 3:4] / 255.0


def draw_guide(frame, main, sub="", color=(255, 255, 255), right=0):
    """캠 화면 가운데에 크게 (반투명 검은 띠). right = 오른쪽에서 비워 둘 폭 (로봇 카메라 작은 화면 자리)"""
    if not main:
        return
    H, W = frame.shape[:2]
    w = W - right
    key = (main, sub, color, w, H)
    if key not in _guide_cache:
        if len(_guide_cache) > 64:
            _guide_cache.clear()
        _guide_cache[key] = _render_guide(main, sub, color, w, H)
    band, alpha = _guide_cache[key]
    y0 = max(0, (H - band.shape[0]) // 2)
    roi = frame[y0:y0 + band.shape[0], :w]
    roi[:] = (roi * (1.0 - alpha) + band * alpha).astype(np.uint8)


WIN = "REMI retarget B"


def screen_area():
    """작업 표시줄을 뺀 화면 크기 (x, y, 폭, 높이). 못 읽으면 1280x800"""
    try:
        import ctypes
        from ctypes import wintypes
        r = wintypes.RECT()
        ctypes.windll.user32.SystemParametersInfoW(0x30, 0, ctypes.byref(r), 0)    # SPI_GETWORKAREA
        return r.left, r.top, r.right - r.left, r.bottom - r.top
    except Exception:
        return 0, 0, 1280, 800


class TeeLog:
    """터미널에 찍히는 글을 그대로 내보내면서 최근 줄을 모아 둔다 → 창 오른쪽에 같이 보여 줌 (11/27: 터미널도 같이 보이게)"""

    def __init__(self, stream, n=300):
        self.stream, self.lines, self.buf, self.last_rec = stream, deque(maxlen=n), "", ""

    def write(self, s):
        self.stream.write(s)
        self.buf += s
        while "\n" in self.buf:
            line, self.buf = self.buf.split("\n", 1)
            line = re.sub("[\u2600-\u27bf\ufe0f\U0001F300-\U0001FAFF]", "", line).rstrip()   # 이모지는 창 글꼴에 없음
            if not line.strip():
                continue
            if line.startswith("REC "):                  # 2초마다 찍는 상태 줄은 따로 (터미널 칸이 넘치지 않게)
                self.last_rec = line
            else:
                self.lines.append(line)
        return len(s)

    def flush(self):
        self.stream.flush()

    def __getattr__(self, a):
        return getattr(self.stream, a)


def screen_layout(W, H, has_fsr, aspect=4 / 3):
    """창 하나에 나눠 담기: 왼쪽 = 손 카메라(크게) + 아래 힘센서 그래프, 오른쪽 = 로봇 카메라 · 상태 · 터미널
    aspect = 손 카메라 가로/세로 (640x480 = 4/3, --cam-size 1280x720 = 16/9). 그 비율 그대로 (늘어나지 않게, 12/1)"""
    rw = int(min(max(W * 0.30, 320), 560))
    lw = W - rw
    fh = int(min(max(H * 0.18, 110), 200)) if has_fsr else 0
    ch = H - fh
    s = min(lw / aspect, ch)                             # 세로 s, 가로 s × aspect
    cw, chh = int(s * aspect) // 2 * 2, int(s) // 2 * 2
    return {"cam": ((lw - cw) // 2, (ch - chh) // 2, cw, chh), "fsr": (0, ch, lw, fh),
            "right": (lw, 0, rw, H), "img_h": int(H * 0.46)}


_panel_cache = {}


def _font(px, bold=False):
    """맑은 고딕 (bold = 굵게). 없으면 None"""
    try:
        from PIL import ImageFont
    except ImportError:
        return None
    paths = [p for p in GUIDE_FONTS if Path(p).exists()]
    if bold:
        paths = [p for p in paths if "bd" in p] + paths
    try:
        return ImageFont.truetype(paths[0], px) if paths else None
    except OSError:
        return None


def right_panel(w, h, status, logs):
    """오른쪽 아래: 상태 (큰 글) + 터미널 최근 줄 (작은 글). 한글은 맑은 고딕"""
    key = (w, h, tuple(status), tuple(logs))
    if key in _panel_cache:
        return _panel_cache[key]
    if len(_panel_cache) > 32:
        _panel_cache.clear()
    big, small = max(16, int(h * 0.06)), max(13, int(h * 0.04))
    fb, fs = _font(big, bold=True), _font(small)
    if fb is None or fs is None:                         # 한글 글꼴 없음 → cv2 영어만
        img = np.full((h, w, 3), 24, np.uint8)
        y = 30
        for t, c in status:
            cv2.putText(img, t.encode("ascii", "ignore").decode(), (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, c, 1, cv2.LINE_AA)
            y += 28
        _panel_cache[key] = img
        return img
    from PIL import Image, ImageDraw
    im = Image.new("RGB", (w, h), (24, 24, 24))
    d = ImageDraw.Draw(im)
    pad, y = 14, 10
    for t, c in status:                                  # 상태: 한 줄씩, 넘치면 글자를 줄임
        f = fb
        tl = d.textlength(t, font=f)
        if tl > w - 2 * pad:
            f = _font(max(12, int(big * (w - 2 * pad) / tl)), bold=True) or fb
        d.text((pad, y), t, font=f, fill=(c[2], c[1], c[0]))
        y += int(big * 1.35)
    y += 6
    d.line((pad, y, w - pad, y), fill=(70, 70, 70), width=1)
    y += 8
    d.text((pad, y), "터미널", font=fs, fill=(140, 140, 140))
    y += int(small * 1.5)
    rows = []                                            # 새 줄이 맨 아래
    for line in logs:
        if "막힘" in line or "보호" in line:
            col = (255, 170, 90)
        elif any(k in line for k in ("읽기 실패", "끊김", "못 ", "못했", "경고", "식혀", "안 들어와")):
            col = (255, 110, 110)
        else:
            col = (215, 215, 215)
        cur, parts = "", []
        for ch in line:                                  # 폭에 맞게 줄바꿈 (한 줄 최대 2번)
            if d.textlength(cur + ch, font=fs) > w - 2 * pad:
                parts.append(cur)
                cur = ch
            else:
                cur += ch
        parts.append(cur)
        rows += [(p, col) for p in parts[:2]]
    room = max(0, (h - y - 6) // int(small * 1.3))
    for p, col in (rows[-room:] if room else []):
        d.text((pad, y), p, font=fs, fill=col)
        y += int(small * 1.3)
    out = np.ascontiguousarray(np.asarray(im)[:, :, ::-1])
    _panel_cache[key] = out
    return out


def compose_screen(W, H, L, cam, right_img, right_label, right_ok, fsr_img, status, logs):
    """창 전체 그림 (W x H): 왼쪽 손 카메라·힘센서, 오른쪽 로봇 카메라·상태·터미널"""
    canvas = np.full((H, W, 3), 18, np.uint8)
    x, y, w, h = L["cam"]
    canvas[y:y + h, x:x + w] = cam[:h, :w]
    if fsr_img is not None:
        fx, fy, fw, fh = L["fsr"]
        canvas[fy:fy + fh, fx:fx + fw] = fsr_img[:fh, :fw]
    rx, _, rw, _ = L["right"]
    ih = L["img_h"]
    if right_img is not None:
        sh, sw = right_img.shape[:2]
        sc = min((rw - 20) / sw, (ih - 34) / sh)
        tw, th = max(1, int(sw * sc)), max(1, int(sh * sc))
        small = cv2.resize(right_img, (tw, th), interpolation=cv2.INTER_AREA)
        ox, oy = rx + (rw - tw) // 2, 8
        canvas[oy:oy + th, ox:ox + tw] = small
        col = (80, 190, 50) if right_ok else (60, 60, 255)
        cv2.rectangle(canvas, (ox - 2, oy - 2), (ox + tw + 1, oy + th + 1), col, 2)
        cv2.putText(canvas, right_label, (ox, min(H - 4, oy + th + 22)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 1, cv2.LINE_AA)
    canvas[ih:H, rx:rx + rw] = right_panel(rw, H - ih, status, logs)
    return canvas


GIVER_MOTION = 2.0       # 로봇 카메라 그림에서 이만큼(%) 넘는 픽셀이 바뀌면 '아직 건네는 중' (11/27 팀원 영상: 건네는 중 중간 4~5%, 혼자 버틸 때 0%)
GIVER_WAIT = 0.7         # 손도 움직임도 없는 게 이만큼 이어져야 1 을 셈 (손만 볼 때 0.5초 → 일찍 센 잡기 16번, 손+움직임 0.7초 → 5번)


class GiverHand:
    """로봇 카메라에 건네는 사람 손이 보이는지, 그림이 움직이는지 따로 스레드에서 초당 약 6번 본다 → 화면 안내 '손 빼기 → 1 → 2 → Y/N' 용.
    기록에는 안 쓴다. 11/27 팀원 기록으로 확인: 빈 화면(로봇 손만)에서는 사람 손으로 안 잡힘(84번 중 82번), 가끔 손을 놓침
    → 11/27 "아직 건네는 중인데 1, 2 시작" → 손을 놓쳐도 그림이 움직이면 건네는 중으로 봄"""

    def __init__(self, cam2, every=0.16):
        self.cam2, self.every = cam2, every
        self.last_seen = -1e9                    # 마지막으로 사람 손이 보인 시각 (time.monotonic)
        self.ok, self.alive = True, True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        try:
            det = vision.HandLandmarker.create_from_options(vision.HandLandmarkerOptions(
                base_options=BaseOptions(model_asset_buffer=A.MODEL.read_bytes()), running_mode=vision.RunningMode.IMAGE,
                num_hands=2, min_hand_detection_confidence=0.5, min_hand_presence_confidence=0.5))
        except Exception as e:
            self.ok = False
            print(f"건네는 손 찾기를 못 켰어요 ({e}) — 화면의 1·2 세기만 안 나와요")
            return
        last_seq, prev_gray = None, None
        while self.alive:
            t = time.monotonic()
            img, stamp, seq = self.cam2.latest()
            if img is not None and seq != last_seq:
                last_seq = seq
                small = cv2.resize(img, (img.shape[1] // 2, img.shape[0] // 2))
                gray = cv2.GaussianBlur(cv2.cvtColor(cv2.resize(img, (90, 160)), cv2.COLOR_BGR2GRAY), (5, 5), 0)
                if prev_gray is not None and prev_gray.shape == gray.shape:
                    if (cv2.absdiff(gray, prev_gray) > 20).mean() * 100 > GIVER_MOTION:
                        self.last_seen = stamp           # 그림이 움직임 = 아직 건네거나 손을 빼는 중
                prev_gray = gray
                try:
                    r = det.detect(mp.Image(image_format=mp.ImageFormat.SRGB,
                                            data=np.ascontiguousarray(cv2.cvtColor(small, cv2.COLOR_BGR2RGB))))
                    if r.hand_landmarks:
                        self.last_seen = stamp
                except Exception:
                    pass
            time.sleep(max(0.0, self.every - (time.monotonic() - t)))

    def close(self):
        self.alive = False


def guide_now(now, bad_cam, load_log, resting, pending, cal_step, cam2, log, demo, test_no, giver, ep_t0, D=None):
    """지금 화면 가운데에 띄울 안내 → (큰 글, 작은 글, 색 BGR). 없으면 ("", "", ...)"""
    red, white, green, yellow = (60, 60, 255), (255, 255, 255), (80, 200, 60), (60, 220, 255)
    in_ep = bool(demo and demo.in_episode)
    if bad_cam >= 5:
        return "카메라 화면 없음", "미트·줌·카톡 카메라 끄기", red
    if pending:                                                       # O·F 누른 뒤 세는 중
        left = int(pending[1] - now) + 1
        return str(left), ("손가락 곧게 펴고 기다리기" if pending[0] == "o" else "주먹 꽉 쥐고 기다리기"), yellow
    if resting:
        return f"{', '.join(resting)} 쉬는 중", "손을 펴면 다시 따라가요", red
    if load_log is not None and load_log.hot and not in_ep:
        return f"엄지 {max(load_log.temp.values())}°C", "R → Q 로 끄고 몇 분 식히기", red
    if cal_step == 0:
        return "F", "주먹 꽉 쥐고 F", white
    if cal_step == 1:
        return "O", "손가락 곧게 펴고 O", white
    if not cam2:
        return "", "", white
    if not log:
        return "R", "기록 시작", white
    if test_no not in D.OBJECTS:
        return "1 ~ 4", "1 컵 · 2 병 · 3 공 · 4 큐브", white
    if not in_ep:
        return "스페이스", f"{D.OBJECTS_KO[test_no]} {demo.count(test_no)}/{GOAL_PER_OBJECT} · 빈 화면일 때", green
    gone = now - giver.last_seen if giver and giver.ok else None
    if gone is None:
        return "", "", white                                          # 손 찾기를 못 켬 → 세기 없음
    if giver.last_seen < ep_t0:
        return "건네기", "물체를 손바닥 앞에", white
    if gone < GIVER_WAIT:
        return "손 빼기", "건넨 손을 화면 밖으로", white
    if gone < GIVER_WAIT + 1.0:
        return "1", "", yellow
    if gone < GIVER_WAIT + 2.0:
        return "2", "", yellow
    return "Y / N", "Y 버팀 · N 떨어짐", green


def save_calibration(log_path, rt, fingers, guard=None):
    """기록 옆 .json = 지금 O·F 보정값 (A안 편 손·주먹 굽힘, B안 편 방향). 기록 중 O·F 를 다시 누르면 덮어씀
    guard = 엄지 보호 (켰으면 그 설정값, 껐으면 false 로 남김)"""
    meta = {"open_deg": A.OPEN_DEG, "fist_deg": A.FIST_DEG,
            "b_open_dir": {f: [float(v) for v in rt.human_open[f]] for f in LONG}, "fingers": fingers,
            "abd": rt.abd_on, "thumb_spread_ref_deg": rt.spread_ref,
            "finger_guard": guard.settings() if guard else False}
    Path(log_path).with_suffix(".json").write_text(json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8")


class CamSaver:
    """R 기록 동안 웹캠 원본(거울 아님, 손 그림 없음)을 <기록>_cam.mp4 로, 장면마다 시각(기록의 t 와 같은 기준)을 <기록>_cam.csv 로.
    손이 안 보이는 장면도 저장한다 (기록 csv 는 손이 보일 때만 적힘 → 시각으로 맞춘다). compare_video_sim.py 가 사람 손 칸에 씀 (11/30)"""

    def __init__(self, stem, fps=30.0):
        self.stem, self.fps = Path(stem), fps
        self.vw, self.n = None, 0
        self.tf = open(self.stem.with_name(self.stem.name + "_cam.csv"), "w", newline="", encoding="utf-8")
        self.tw = csv.writer(self.tf)
        self.tw.writerow(["frame", "t"])

    def write(self, raw, t):
        if self.vw is None:
            h, w = raw.shape[:2]
            self.vw = cv2.VideoWriter(str(self.stem.with_name(self.stem.name + "_cam.mp4")),
                                      cv2.VideoWriter_fourcc(*"mp4v"), self.fps, (w, h))
        self.vw.write(raw)
        self.tw.writerow([self.n, f"{t:.4f}"])
        self.n += 1

    def close(self):
        if self.vw is not None:
            self.vw.release()
            self.vw = None
        if not self.tf.closed:
            self.tf.close()
        return self.n


def detector(mode):
    return vision.HandLandmarker.create_from_options(vision.HandLandmarkerOptions(
        base_options=BaseOptions(model_asset_buffer=A.MODEL.read_bytes()), running_mode=mode, num_hands=1))


def run_images(paths, mirrored, model, open_path=None, abd=False):
    """사진으로 A안·B안 결과 출력. 한 장씩 평균·벌점 없이. open_path = O 보정에 쓸 편 손 사진(없으면 기본값)"""
    def world_of(det, p):
        img = cv2.imdecode(np.fromfile(p, np.uint8), cv2.IMREAD_COLOR)   # 한글 경로
        if img is None:
            print(f"{p}: 못 읽음")
            return None
        if mirrored:
            img = cv2.flip(img, 1)
        res = det.detect(mp.Image(image_format=mp.ImageFormat.SRGB, data=np.ascontiguousarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))))
        if not res.hand_world_landmarks:
            print(f"{Path(p).name}: 손 없음")
            return None
        return res.hand_world_landmarks[0]

    A_SMOOTH, A.SMOOTH = A.SMOOTH, 1.0                    # 사진 한 장 = 평균 없이
    try:
        with detector(vision.RunningMode.IMAGE) as det:
            open_vec, open_spread = None, None
            if open_path:
                w = world_of(det, open_path)
                if w is not None:
                    open_vec, open_spread = human_features(to_mm(w))[0], thumb_spread(to_mm(w))
                    print(f"O 보정: {Path(open_path).name}")
            for p in paths:
                w = world_of(det, p)
                if w is None:
                    continue
                rt = Retargeter(model, smooth=0.0, abd=abd)
                if open_vec is not None:
                    rt.calibrate_open(open_vec)
                    rt.spread = open_spread
                    rt.calibrate_spread()
                    rt.spread = None
                rt.update(w, dt=PINCH_RAMP)                   # 사진 한 장 = 집기 켜짐/꺼짐을 바로 끝까지
                _report(p, rt)
    finally:
        A.SMOOTH = A_SMOOTH


def _report(p, rt):
    ea, eb = rt.err(rt.a), rt.err(rt.b, rt.b_abd)
    print(f"\n{Path(p).name}  사람 엄지-검지 {rt.pinch:.0f} mm · 집기 정도 {rt.amount:.2f} · 계산 {rt.ms:.2f} ms")
    for f in FINGERS:
        more = (f"손끝 오차 A {ea[f]:5.1f} / B {eb[f]:5.1f} mm   사람 손끝(손바닥 좌표) {np.round(rt.vec[f]).astype(int)}"
                if f in LONG else f"엄지-검지 간격 A {rt.gap(rt.a):5.1f} / B {rt.gap(rt.b, rt.b_abd):5.1f} mm (목표 {rt.goal:.0f})"
                + (f"   사람 엄지 각도 {rt.spread:.0f}° (기준 {rt.spread_ref:.0f}°)" if rt.abd_on else ""))
        side = f" 벌림 {rt.b_abd[f]:+3.0f}°" if rt.abd_on else ""
        print(f"  {f:6s} 사람 굽힘 {rt.human[f]:5.0f}°  A {rt.a[f]:+5.0f}°  B {rt.b[f]:+5.0f}°{side}   {more}")


def main():
    global ABD_CONVERGE_MAX
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", action="store_true", help="실물 REMI에 명령 보내기")
    ap.add_argument("--sim", action="store_true", help="가상 REMI(MuJoCo 3D 손)를 웹캠 옆에 띄우기")
    ap.add_argument("--fingers", default="Index,Middle,Ring,Thumb", help="움직일 손가락 (예: Index,Thumb)")
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--port", default=None)
    ap.add_argument("--image", nargs="+", help="사진으로 결과만 출력")
    ap.add_argument("--mirrored", action="store_true", help="--image 사진이 거울 모드로 저장된 것 (capture_hand21.py 사진)")
    ap.add_argument("--open", default=None, help="--image 와 함께: O 보정에 쓸 편 손 사진")
    ap.add_argument("--with-c", action="store_true",
                    help="M 키로 C안(제작사 공식 방식)도 보내기 — 원본 그대로: 각도 제한·과열 방지·속도 제한 없음 (mink 필요)")
    ap.add_argument("--fsr", default=None,
                    help="힘센서 나노 포트 (예: COM9, auto = 자동으로 찾기) — 창 아래 그래프 + R 기록에 fsr_ 열로 저장")
    ap.add_argument("--cam2", default=None,
                    help="로봇 손을 보는 카메라 번호 (예: 1, auto = 세로 화면 카메라 자동) — R 기록 때 모방학습용 demo_*.mp4/.csv/.json 도 만든다")
    ap.add_argument("--cam2-size", default="1280x720",
                    help="로봇 카메라 해상도 요청 (기본 1280x720) — 아이폰 Camo 는 이 값을 무시하고 폰 설정대로 보냄 (세로 720x1280)")
    ap.add_argument("--demo-fps", type=float, default=None, help="시범 기록: 초당 몇 번 (기본 10)")
    ap.add_argument("--cam-size", default=None, help="웹캠 해상도 요청 (예: 1280x720, 안 쓰면 카메라 기본 = 보통 640x480)")
    ap.add_argument("--save-cam", action="store_true",
                    help="R 기록 때 웹캠 원본도 저장 → <기록>_cam.mp4 + _cam.csv (장면 시각). compare_video_sim.py 사람 손 칸용")
    ap.add_argument("--no-abd", dest="abd", action="store_false",
                    help="벌림 끄기 = 손가락 옆으로 안 움직임 (11/18~19 시범 조건). 안 쓰면 벌림 켬 (11/20부터 기본)")
    ap.add_argument("--abd", dest="abd", action="store_true", help=argparse.SUPPRESS)   # 11/20 시험 때 쓰던 이름 (지금은 기본)
    ap.set_defaults(abd=True)
    ap.add_argument("--no-guard", "--no-thumb-guard", dest="finger_guard", action="store_false",
                    help="손가락 보호 끄기 (11/27부터 손가락 4개 모두 기본으로 켬: 쥐는 쪽 초당 150°까지 · 서보가 물체에 막히면 더 안 굽힘, finger_guard.py)")
    ap.add_argument("--no-thumb-load", dest="thumb_load", action="store_false",
                    help="엄지 서보 7·8 부하 따로 기록 끄기 (11/27부터 실물이면 기본으로 켬: src/logs/thumb_load_*.csv, 제어에는 안 씀)")
    ap.add_argument("--abd-limit", type=float, nargs="?", const=ABD_CONVERGE_MAX, default=None,
                    help=f"벌림: 이웃 손가락이 서로 쪽으로 모이는 한도 걸기. 그냥 쓰면 {ABD_CONVERGE_MAX:.0f}° (시뮬상 겹치기 직전), "
                         "숫자도 됨 (예: --abd-limit 30). 안 쓰면 한도 없음 (C안처럼 — 28°부터 손가락끼리 부딪힐 수 있음)")
    args = ap.parse_args()
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    fingers = [f.strip().capitalize() for f in args.fingers.split(",")]
    bad = [f for f in fingers if f not in A.JOINTS]
    if bad:
        sys.exit(f"손가락 이름 오류 {bad} — Index, Middle, Ring, Thumb 중에서")
    if not A.MODEL.exists():
        sys.exit(f"모델 파일이 없어요: {A.MODEL} → README의 다운로드 명령 먼저")
    # 이웃 손가락 모임 한도: 기본 없음(11/20 — C안처럼), --abd-limit 이면 걸기. HandModel 이 이 값으로 조합표를 만들므로 그 전에
    ABD_CONVERGE_MAX = args.abd_limit if args.abd_limit and args.abd_limit > 0 else 2 * ABD_MAX   # 2×20° = 한도 없음 (손가락당 ±20° 만)
    model = HandModel(fingertip_table.load())
    if args.image:
        return run_images(args.image, args.mirrored, model, args.open, args.abd)

    sim = None
    if args.sim:
        from remi_sim import SimRemi
        sim = SimRemi()
    cap = cv2.VideoCapture(args.cam, cv2.CAP_DSHOW) if sys.platform == "win32" else cv2.VideoCapture(args.cam)
    if not cap.isOpened():
        sys.exit(f"카메라 {args.cam}번을 못 열었어요 → --cam 1")
    if args.cam_size:                                        # 11/30: --save-cam 영상을 손 주변만 잘라 쓰려면 큰 화면이 좋음
        cw0, ch0 = (int(v) for v in args.cam_size.lower().split("x"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, cw0)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, ch0)
        print(f"웹캠 해상도: 요청 {cw0}x{ch0} → 실제 {int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}")
    D = None
    if args.cam2 is not None or args.fsr == "auto" or args.robot:
        import demo_recorder as D                              # 시범 기록 + 노트북마다 다른 번호 자동 찾기
    robot_port = args.port
    if args.robot and not robot_port and not os.environ.get("REMI_PORT"):
        robot_port = D.find_robot_port()                     # 노트북마다 COM 번호가 달라서 (11/18)
        print(f"로봇 손 포트 자동: {robot_port}" if robot_port else
              "로봇 손 포트를 못 찾았어요 → servo_bus.py 기본값으로 시도. 안 되면 --port COM번호\n" + D.port_list_text())
    if args.fsr == "auto":
        args.fsr = D.find_fsr_port(exclude=(robot_port,) if robot_port else ())
        if not args.fsr:
            sys.exit("힘센서 나노를 못 찾았어요 → USB 연결 확인, 아두이노 IDE 시리얼 창 닫기. 아니면 --fsr COM번호\n"
                     + D.port_list_text())
    fsr = FsrReader(args.fsr) if args.fsr else None
    cam2 = None
    if args.cam2 is not None:                                # 모방학습용 시범 기록 (demo_recorder.py)
        cam2_idx = D.find_robot_camera(skip=(args.cam,)) if args.cam2 == "auto" else int(args.cam2)
        if cam2_idx is None:
            sys.exit("세로 화면 카메라(아이폰 Camo)를 못 찾았어요 → 폰 Camo 앱 · PC Camo Studio(세로 화면) 확인, "
                     "python src/find_cameras.py 로 번호를 보고 --cam2 번호")
        cw, ch = (int(v) for v in args.cam2_size.lower().split("x"))
        cam2 = D.CamReader(cam2_idx, cw, ch)
    robot = A.Robot(fingers, robot_port) if args.robot else None   # 실물은 맨 마지막에 연결
    servo_reader = D.ServoReader(robot, sim) if cam2 else None
    guards = {}                                              # 손가락 보호 (11/27 엄지 → 같은 날 검지 짐벌도 부러져서 손가락 4개 모두)
    if args.finger_guard:                                     # 실제 각도는 실물 → 없으면 가상 REMI 에서 (서보 8개를 한 번에 읽어 나눠 씀)
        dev = robot.c if robot else (sim if sim else None)
        ids = [sid for f in fingers for sid in A.FINGERS_IDS[f]]
        read = TG.SharedReader(TG.make_reader(dev, ids)) if dev is not None else None
        for f in fingers:
            guards[f] = TG.FingerGuard(A.FINGERS_IDS[f], read, offset=robot.offset if robot else {},   # 가상 REMI 는 영점 없이
                                       bend_range=(A.ROBOT_OPEN, A.CLOSE_MAX[f]), side_max=ABD_MAX, name=TG.FINGER_KO[f])
        print(f"손가락 보호 켬 ({'·'.join(TG.FINGER_KO[f] for f in guards)}): 쥐는 쪽 초당 {TG.CLOSE_SPEED:.0f}°, 옆 움직임 초당 {TG.SIDE_SPEED:.0f}°까지"
              + (f" · 쥐는 쪽 명령은 실제 각도보다 {TG.LEAD_MAX:.0f}°까지만 앞섬 · 서보가 {TG.BLOCK_DEG:.0f}° 넘게 막히면 더 안 굽힘"
                 if dev is not None else " (실제 각도 없음 → 막힘 판단 안 함)")
              + " (끄기: --no-guard)")
    else:
        print("⚠️ 손가락 보호 끔 (--no-guard)")
    guard = guards.get("Thumb")                              # 엄지 부하 기록·기록 json 은 엄지 보호 것 (11/27 처음 그대로)
    load_log = None
    if args.thumb_load and robot and "Thumb" in robot.fingers:   # 엄지 부하 따로 기록 (11/27): 실물 서보만 부하를 줌
        (HERE / "logs").mkdir(exist_ok=True)
        load_log = TG.LoadLog(HERE / "logs" / f"thumb_load_{datetime.now():%m%d_%H%M%S}.csv",
                              TG.make_load_reader(robot.c), TG.make_reader(robot.c), robot.offset)
        print(f"엄지 부하 따로 기록: src/logs/{load_log.path.name} (끝날 때까지 · 제어에는 안 씀 · 끄기: --no-thumb-load)")
        lim = TG.read_temp_limit(robot.c)                     # 서보에 저장된 최고 온도 한도 (읽기만, 11/27)
        print(f"엄지 온도: {TG.TEMP_WARN}°C 넘으면 화면·터미널에 쉬라는 경고 · 서보에 저장된 한도 "
              + (" · ".join(f"{k}번 {v}°C" for k, v in lim.items()) if lim else "못 읽음"))
    demo_every = 1.0 / (args.demo_fps or (D.DEMO_FPS if D else 10))
    demo, next_demo = None, 0.0

    rt = Retargeter(model, abd=args.abd)
    if args.abd:
        print(f"벌림 켬 (B안일 때만, 손가락마다 ±{ABD_MAX:.0f}°, 벌릴 때·붙일 때 2배 · 끄기: --no-abd) — F → O 순서, "
              "O 는 손가락 곧게·옆 간격 평소대로. 손가락끼리 세게 닿으면 바로 Q")
        if ABD_CONVERGE_MAX >= 2 * ABD_MAX:
            print("⚠️ 이웃 손가락 모임 한도 없음 (C안처럼) — 시뮬상 28°부터 손가락끼리 겹침. 붙일 때 미는 소리 나면 바로 Q "
                  "(한도 걸기: --abd-limit)")
        else:
            print(f"이웃 손가락 모임 한도 {ABD_CONVERGE_MAX:.0f}° (--abd-limit)")
    else:
        print("벌림 끔 (--no-abd) — 손가락 옆으로 안 움직임")
    stage = {"A": OutputStage(), "B": OutputStage()}         # 공통 출력 단계 (A안·B안 각자, 같은 규칙)
    mode = "B"
    sent = {f: A.ROBOT_OPEN for f in FINGERS}
    out = {"A": dict(sent), "B": dict(sent)}
    seen, N, test_no, log_path = set(), None, 0, None
    side = {f: 0.0 for f in FINGERS}                         # 벌림(°) — C안 + (--abd 면) B안
    if robot:                                                # 11/27: 지금 손가락 자리에서 시작 → 처음 3초는 천천히 (켜자마자 확 움직이지 않게)
        try:
            now_pos = TG.make_reader(robot.c, [sid for f in fingers for sid in A.FINGERS_IDS[f]])()
            for f in fingers:
                b0, s0 = TG.from_servo(*(now_pos[s] for s in A.FINGERS_IDS[f]), robot.offset, A.FINGERS_IDS[f])
                sent[f] = min(max(b0, A.ROBOT_OPEN), A.CLOSE_MAX[f])
                side[f] = min(max(s0, -ABD_MAX), ABD_MAX)
        except Exception as e:
            print(f"지금 손가락 자리를 못 읽었어요 ({e}) — 편 손에서 시작")
    ik, c_live = None, None
    if args.with_c:
        try:
            import retarget_pollen_ik as Cm
            ik = Cm.OfficialIK()
        except ImportError:
            sys.exit("--with-c 는 mink·quadprog 가 필요해요 → pip install mink quadprog")
        print("⚠️ C안은 원본 그대로 보내요 — 각도 제한·과열 방지·속도 제한 없음. 8초 넘게 쥐지 말고, 손가락끼리 부딪히면 바로 Q")
    modes = ("A", "B", "C") if ik else ("A", "B")
    heat = {f: 0.0 for f in FINGERS}
    cooling = {f: False for f in FINGERS}
    pinch_heat = 0.0
    calibrated = set()
    last_send, log, log_file = 0.0, None, None
    cam_rec = None                                   # --save-cam: 기록 중 웹캠 원본
    rec_t0, rec_rows, last_print = 0.0, 0, 0.0      # 기록 중 터미널 상태 출력용
    last_frame = time.monotonic()
    bad_cam, warned = 0, False
    note = "click this window, then O = open hand / F = fist   M = switch A/B"
    pending = None
    placed = False
    area = screen_area()                             # 11/27: 창을 처음부터 화면 가득
    canvas_w, canvas_h = max(960, area[2] - 16), max(600, area[3] - 40)
    tee = sys.stdout if isinstance(sys.stdout, TeeLog) else TeeLog(sys.stdout)
    sys.stdout = tee                                 # 터미널 글을 창 오른쪽에도
    cal_step, ep_t0 = 0, 0.0                         # 화면 안내: 0 = F 차례, 1 = O 차례, 2 = 보정 끝 · 이번 잡기 시작 시각
    giver = GiverHand(cam2) if cam2 else None        # 로봇 카메라에 건네는 손이 보이나 (화면 안내 1·2 세기용, 기록엔 안 씀)
    t0 = time.monotonic()
    for g in guards.values():                                # 켜고 처음 3초는 천천히 (11/27)
        g.soften(t0 + 3.0)
    had_hand, lost_since = False, -1e9                       # 손이 다시 보이면 잠깐 천천히 (11/27)
    print("O = 편 손 기억 · F = 주먹 기억 · M = A/B 바꾸기 · R = 기록 · Q = 종료")
    try:
        with detector(vision.RunningMode.VIDEO) as det:
            while True:
                ok, raw = cap.read()
                if not ok:
                    break
                now = time.monotonic()
                raw_dt = now - last_frame
                dt = min(raw_dt, 0.2)
                last_frame = now
                bad_cam = bad_cam + 1 if (raw.mean() < 3 or raw_dt > 0.5) else 0
                if bad_cam >= 5 and not warned:
                    print("카메라 화면이 안 들어와요. 구글 미트·줌·카톡 등에서 카메라를 끄고 다시 실행하세요")
                    warned = True
                # 손 찾기는 원래 카메라 화면으로 (3D 손 모양이 실제 오른손이 되도록), 보여 주기는 거울로
                rgb = np.ascontiguousarray(cv2.cvtColor(raw, cv2.COLOR_BGR2RGB))
                res = det.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), int((now - t0) * 1000))
                frame = np.ascontiguousarray(cv2.flip(raw, 1))
                L = screen_layout(canvas_w, canvas_h, fsr is not None,        # 11/27: 창 하나 배치 (보여 주기만, 기록과 무관)
                                  raw.shape[1] / raw.shape[0])                 # 12/1: 웹캠 비율 그대로 (1280x720 이 찌그러지던 것)
                frame = cv2.resize(frame, tuple(L["cam"][2:]), interpolation=cv2.INTER_LINEAR)

                if res.hand_world_landmarks:
                    if not had_hand and now - lost_since >= 0.5:   # 처음 보이거나 0.5초 넘게 놓쳤다가 다시 보임 → 잠깐 천천히
                        for g in guards.values():
                            g.soften(now + TG.SOFT_SEC)
                    had_hand = True
                    N = norm_arr(res.hand_landmarks[0])
                    seen = seen_fingers(N)                         # 화면 밖·가장자리 손가락은 아래 출력 단계가 직전 각도 유지
                    draw_hand_mirror(frame, res.hand_landmarks[0])
                    rt.update(res.hand_world_landmarks[0], dt, seen)
                    if ik:                                         # C안: 원본처럼 2 ms마다 IK 한 걸음 (지난 시간만큼)
                        steps = int(np.clip(round(dt / Cm.STEP_SEC), 1, Cm.MAX_STEPS))
                        c_live = ik.update(Cm.official_vectors(res.hand_world_landmarks[0], res.hand_landmarks[0]), steps)
                else:
                    rt.human, seen = {}, set()                     # 손을 놓치면 마지막 자세 유지
                    if had_hand:
                        lost_since = now
                    had_hand = False
                out = {m: stage[m](rt.a if m == "A" else rt.b, seen, dt) for m in ("A", "B")}

                if mode == "C":
                    # C안 = 원본 그대로: 공통 출력 단계·과열 방지·속도 제한 없이 IK 의 굽힘·벌림을 바로 보낸다 (비교용, 11/13 결정)
                    if c_live:
                        for f in FINGERS:
                            sent[f], side[f] = c_live[f]
                else:
                    target = dict(out[mode])
                    prev = {f: (sent[f], side[f]) for f in FINGERS}   # 손가락 보호 속도 제한 기준 = 직전에 보낸 값
                    # 과열 방지 (A안과 같음) + 집기 8초 — 손을 놓쳐도 매 프레임 잰다
                    gap_t = model.pinch_gap(target["Index"], target["Thumb"], side["Thumb"], side["Index"])
                    pinch_heat = pinch_heat + dt if gap_t < PINCH_HOT and not cooling["Index"] else max(0.0, pinch_heat - dt)
                    if pinch_heat > A.HOT_SEC:
                        for f in ("Index", "Thumb"):
                            cooling[f] = True
                            heat[f] = max(heat[f], A.HOT_SEC)
                        pinch_heat = 0.0
                        print(f"엄지·검지를 붙인 시간이 {A.HOT_SEC:.0f}초라 펴요. 식은 뒤 손을 한 번 펴면 다시 따라가요")
                    for f in FINGERS:
                        if cooling[f]:
                            target[f] = A.ROBOT_OPEN
                            heat[f] = max(0.0, heat[f] - dt)
                            if heat[f] == 0.0 and rt.human and rt.ratio[f] < 0.3:
                                cooling[f] = False
                        else:
                            heat[f] = heat[f] + dt if target[f] > A.HOT_DEG else max(0.0, heat[f] - dt)
                            if heat[f] > A.HOT_SEC:
                                cooling[f] = True
                                target[f] = A.ROBOT_OPEN
                                print(f"{f}: 세게 쥔 시간이 {A.HOT_SEC:.0f}초라 펴요. 식은 뒤 손을 한 번 펴면 다시 따라가요")
                        sent[f] = step_toward(sent[f], target[f], dt)      # A↔B 바꿀 때·펼 때·C에서 돌아올 때도 속도 제한
                        abd_goal = 0.0                                     # A·B는 벌림 0 (C에서 돌아오면 천천히 0으로)
                        if args.abd and mode == "B" and not cooling[f]:
                            abd_goal = rt.b_abd[f] if f in seen else side[f]   # --abd B안 벌림 · 화면 밖 손가락은 유지
                        side[f] = step_toward(side[f], abd_goal, dt)
                    if args.abd:
                        keep_apart(side)                                   # 보내기 직전 이웃 손가락 모임 한도 한 번 더
                    for f, g in guards.items():                        # 손가락 보호: 쥐는 쪽 속도 제한 + 막히면 더 안 굽힘 (기록·로봇·가상 REMI 모두 이 값)
                        sent[f], side[f] = g.step(now, dt, *prev[f], sent[f], side[f])
                if log and rt.human:
                    log.writerow(log_row(now - t0, mode, test_no, rt, out["A"], out["B"], sent, seen,
                                         to_mm(res.hand_world_landmarks[0]), N, c_live, side,
                                         fsr.val if fsr and fsr.fresh() else None))
                    rec_rows += 1
                if log and cam_rec:                            # 웹캠 원본은 손이 안 보여도 저장 (시각은 기록 t 와 같은 기준)
                    cam_rec.write(raw, now - t0)
                if log and now - last_print >= 2.0:            # 기록 중 2초마다 터미널에 상태
                    last_print = now
                    fs = ("  힘센서 " + " ".join(f"{f} {fsr.val[f]:.0f}" for f in FINGERS) if fsr and fsr.fresh()
                          else ("  힘센서 끊김!" if fsr else ""))
                    print(f"REC {now - rec_t0:5.1f}초 · {rec_rows}줄 · test {test_no} · {mode}안"
                          + ("" if rt.human else " · 손 안 보임(이 동안은 안 적힘)") + fs
                          + (f" · 손가락 막힘 {sum(g.blocks for g in guards.values())}번" if any(g.blocks for g in guards.values()) else "")
                          + (f"  · 시범 {demo.frames}장 · {demo.summary()} · 서보 읽기 {servo_reader.ms:.0f} ms"
                             + ("" if cam2.fresh() else " · 로봇 카메라 끊김!") if demo else ""))

                if robot and now - last_send >= A.SEND_EVERY:
                    robot.send(sent, side)
                    last_send = now
                    if load_log:                               # 엄지 부하 따로 기록 (방금 보낸 각도와 같이)
                        load_log.tick(now, now - t0, sent["Thumb"], side["Thumb"], guard, rec=bool(log), demo=demo)

                if demo and now >= next_demo:                  # 시범 한 순간 = 로봇 카메라 사진 1장 + 한 줄
                    # 정해진 시각표대로 (반복 속도가 고르지 않아도 평균 간격 유지), 많이 밀리면 지금부터 다시
                    next_demo = next_demo + demo_every if now - next_demo < demo_every else now + demo_every
                    img, cam_stamp, cam_seq = cam2.latest()
                    off = robot.offset if robot else None
                    goal = {}
                    for f in FINGERS:
                        a1, a2 = A.servo_deg(f, sent[f] if f in fingers else A.ROBOT_OPEN,
                                             side[f] if f in fingers else 0.0, off)
                        m1, m2 = A.FINGERS_IDS[f]
                        goal[m1], goal[m2] = a1, a2
                    demo.tick(now, img, cam_stamp, cam_seq, goal, servo_reader.read(), sent, side,
                              fsr.val if fsr and fsr.fresh() else None, bool(rt.human), mode, servo_reader.ms)

                where = "ROBOT" if robot else ("SIM" if sim else "NUMBERS")
                cal = "calibrated" if calibrated == {"open", "fist"} else "press O / F"
                rec = f"  REC test {test_no}" if log else f"  test {test_no}"
                draw_panel(frame, rt, out["A"], out["B"], sent, fingers, mode,
                           f"{where} [{','.join(fingers)}]  sending {mode}  {cal}{rec}  Q: quit", seen, side, brief=bool(cam2))
                resting = [f for f in fingers if cooling[f]]
                held = [f"{TG.FINGER_KO[f]} {'/'.join(map(str, g.blocked))}" for f, g in guards.items() if g.blocked]
                red, gray, green, yellow, orange = (60, 60, 255), (170, 170, 170), (80, 200, 60), (90, 230, 255), (60, 150, 255)
                status = [(f"● 기록 중 · test {test_no}", red) if log else (f"기록 안 함 · R 로 시작 · test {test_no}", gray)]
                if mode == "C":
                    status.append(("C안: 제한 없음 · 8초 안에 놓고, 부딪히면 Q", red))
                if bad_cam >= 5:
                    status.append(("카메라 화면 없음 · 미트·줌·카톡 카메라 끄기", red))
                if cam2:
                    if not demo:
                        status.append(("시범 기록: R 로 시작", gray))
                    elif test_no not in D.OBJECTS:
                        status.append(("물체 번호를 누르세요 (1~4)", yellow))
                    elif demo.in_episode:
                        status.append((f"잡는 중 · {D.OBJECTS_KO[test_no]} {demo.count(test_no) + 1}/{GOAL_PER_OBJECT}", green))
                    else:
                        status.append((f"{D.OBJECTS_KO[test_no]} {demo.count(test_no)}/{GOAL_PER_OBJECT} 끝", green))
                if held:                                       # 손가락 보호가 막고 있음 (잡을 때 정상)
                    status.append((f"GUARD {', '.join(held)} · 보호 중 (잡을 때 정상)", orange))
                if resting:
                    status.append((f"{', '.join(resting)} 쉬는 중 · 손을 펴면 다시 따라가요", red))
                if load_log is not None and load_log.temp:
                    status.append((f"엄지 온도 {load_log.temp[7]}/{load_log.temp[8]}°C (경고 {TG.TEMP_WARN}°C)",
                                   red if load_log.hot else gray))
                if note:
                    status.append((note, yellow))
                g_main, g_sub, g_col = guide_now(now, bad_cam, load_log, resting, pending, cal_step, cam2, log, demo,
                                                 test_no, giver, ep_t0, D)
                draw_guide(frame, g_main, g_sub, g_col)        # 가운데 큰 안내
                right_img, right_label, right_ok = None, "", True
                if cam2:                                       # 오른쪽 위 = 로봇 카메라
                    right_img = cam2.latest()[0]
                    right_ok = cam2.fresh()
                    right_label = "robot cam" if right_ok else "robot cam LOST"
                if sim:
                    for f in FINGERS:
                        a1, a2 = (A.servo_deg(f, sent[f], side[f]) if f in fingers else A.servo_deg(f, A.ROBOT_OPEN))
                        m1, m2 = A.FINGERS_IDS[f]
                        sim.write_goal_position(m1, np.deg2rad(a1))
                        sim.write_goal_position(m2, np.deg2rad(a2))
                    sim.step(dt)
                    view = sim.render(f"virtual REMI ({mode})")
                    if right_img is None:
                        right_img, right_label = view, "virtual REMI"
                fsr_img = fsr_graph(L["fsr"][2], fsr, h=L["fsr"][3]) if fsr else None
                screen = compose_screen(canvas_w, canvas_h, L, frame, right_img, right_label, right_ok, fsr_img,
                                        status, list(tee.lines)[-40:])
                if not placed:                                 # 11/27: 처음부터 화면 가득 (작업 표시줄 빼고), 크기 바꿔도 비율 그대로
                    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
                    cv2.resizeWindow(WIN, canvas_w, canvas_h)
                    cv2.moveWindow(WIN, area[0], area[1])
                cv2.imshow(WIN, screen)
                placed = True
                try:                                           # 사용자가 창 크기를 바꾸면 다음 그림부터 그 크기로 다시 배치
                    _, _, ww, wh = cv2.getWindowImageRect(WIN)
                    if ww >= 640 and wh >= 400 and (ww, wh) != (canvas_w, canvas_h):
                        canvas_w, canvas_h = ww, wh
                except Exception:
                    pass

                k = A.read_key()
                if k in ("q", "esc"):
                    break
                if sim and k in ("a", "d"):
                    sim.rotate(-15 if k == "a" else 15)
                if len(k) == 1 and k.isdigit():
                    if demo and demo.in_episode:
                        print("잡는 중에는 물체 번호를 못 바꿔요 → 스페이스로 잡기를 먼저 끝내세요")
                    else:
                        test_no = int(k)
                        note = f"test {test_no}"
                        print(f"시험 번호 {test_no}" + (f" = {D.OBJECTS_KO[test_no]}" if cam2 and test_no in D.OBJECTS_KO else ""))
                if k == " " and cam2:                          # 잡기(에피소드) 시작·끝
                    if not demo:
                        print("먼저 R 로 기록을 시작하세요")
                    elif demo.in_episode:
                        ep = demo.end_episode(now)
                        note = f"grasp {ep} ended - Y = success / N = fail"
                        print(f"잡기 {ep} 끝 → 성공이면 Y, 실패면 N")
                    elif test_no not in D.OBJECTS:
                        print("물체 번호를 먼저 누르세요: 1 컵 · 2 페트병 · 3 공 · 4 큐브 · 5 텀블러 · 6 야구공")
                    else:
                        ep = demo.start_episode(test_no, now)
                        ep_t0 = now
                        note = f"grasp {ep} ({D.OBJECTS[test_no]}) recording"
                        print(f"잡기 {ep} 시작 ({D.OBJECTS_KO[test_no]})")
                if k in ("y", "ㅛ", "n", "ㅜ") and demo:              # 잡는 중이면 Y/N 이 바로 "끝 + 표시" (11/18, 키 하나 줄임)
                    ok_grasp = k in ("y", "ㅛ")                        # 끝난 뒤에 누르면 마지막 잡기 표시를 고침
                    if demo.in_episode:
                        demo.end_episode(now)
                    ep = demo.label(ok_grasp)
                    if ep:
                        obj = demo.meta["episodes"][str(ep)]["object"]
                        note = f"grasp {ep}: {'SUCCESS' if ok_grasp else 'FAIL'}"
                        print(f"잡기 {ep}: {'성공' if ok_grasp else '실패'} · {D.OBJECTS_KO.get(obj, '?')} "
                              f"{demo.count(obj)}/{GOAL_PER_OBJECT} · {demo.summary()}")
                    else:
                        print("표시할 잡기가 없어요")
                if k == "m":
                    mode = modes[(modes.index(mode) + 1) % len(modes)]
                    note = f"now sending {mode}"
                    print(f"로봇에 보내는 방식: {mode}안" + (" — 원본 그대로 (제한 없음)" if mode == "C" else ""))
                if k in ("o", "f"):
                    pending = (k, now + A.COUNTDOWN)
                if pending:
                    left = pending[1] - now
                    if left > 0:
                        note = f"{'OPEN hand' if pending[0] == 'o' else 'FIST'} in {int(left) + 1}... show your RIGHT hand to the camera"
                    else:
                        is_open, pending = pending[0] == "o", None
                        if not rt.human:
                            note = f"{'OPEN' if is_open else 'FIST'}: no hand in view - press again and show your hand"
                            print("손이 화면에 안 잡혀서 기억 못 했어요. 다시 누르고 손을 보여 주세요")
                        else:
                            table, other = (A.OPEN_DEG, A.FIST_DEG) if is_open else (A.FIST_DEG, A.OPEN_DEG)
                            good, badf = [], []
                            for f, v in rt.human.items():
                                span = (other[f] - v) if is_open else (v - other[f])
                                (good if span >= A.MIN_SPAN[f] else badf).append(f)
                            for f in good:
                                table[f] = rt.human[f]
                            if good:
                                calibrated.add("open" if is_open else "fist")
                                cal_step = (2 if cal_step >= 1 else cal_step) if is_open else 1   # 화면 안내: F 다음 O
                                for g in guards.values():                 # 보정이 바뀌면 목표가 확 바뀜 → 잠깐 천천히 (11/27)
                                    g.soften(now + TG.SOFT_SEC)
                            print(("편 손" if is_open else "주먹"), "기억:", {f: round(rt.human[f]) for f in good},
                                  ("| 무시: " + ", ".join(badf)) if badf else "")
                            note = (f"{'OPEN' if is_open else 'FIST'} saved: {', '.join(good) or '-'}"
                                    + (f"   ignored: {', '.join(badf)}" if badf else ""))
                            if is_open:                    # B안: 편 손가락 방향도 기억
                                okb = rt.calibrate_open(rt.vec)
                                print("B안 편 방향 기억:", ", ".join(okb) or "-",
                                      ("| 무시(손가락을 쭉 펴고 다시): " + ", ".join(f for f in LONG if f not in okb)) if len(okb) < 3 else "")
                                if rt.abd_on:
                                    print(f"엄지 벌림 0 기준: {rt.spread_ref:.0f}°" if rt.calibrate_spread() else
                                          f"엄지 각도 {rt.spread:.0f}°는 편 엄지로 안 봐서 기준 그대로 {rt.spread_ref:.0f}° "
                                          f"({THUMB_SPREAD_OK[0]:.0f}~{THUMB_SPREAD_OK[1]:.0f}°일 때만 기억)")
                            if log_path:
                                save_calibration(log_path, rt, fingers, guard)
                if k == "r":
                    if log:
                        log_file.close()
                        print(f"기록 끝: {log_path.name} · {now - rec_t0:.1f}초 · {rec_rows}줄")
                        if cam_rec:
                            print(f"웹캠 원본: {log_path.stem}_cam.mp4 · {cam_rec.close()}장")
                            cam_rec = None
                        if demo:
                            demo.close(now)
                            print(f"시범 기록 끝: {Path(demo.stem).name}.mp4/.csv/.json · {demo.frames}장 · {demo.summary()}"
                                  + (f" · 건너뛴 순간 {demo.dropped}" if demo.dropped else ""))
                            demo = None
                        log, log_path = None, None
                        note = "REC stopped"
                    else:
                        (HERE / "logs").mkdir(exist_ok=True)
                        path = HERE / "logs" / f"teleop_{datetime.now():%m%d_%H%M%S}.csv"
                        log_file = open(path, "w", newline="", encoding="utf-8")
                        log, log_path = csv.writer(log_file), path
                        log.writerow(log_header())
                        rec_t0, rec_rows, last_print = now, 0, now
                        save_calibration(path, rt, fingers, guard)
                        print(f"기록 시작: {path}")
                        note = f"REC -> {path.name}"
                        if args.save_cam:
                            cam_rec = CamSaver(path.with_suffix(""))
                            print(f"웹캠 원본도 저장: {path.stem}_cam.mp4")
                        if cam2:
                            stem = HERE / "logs" / f"demo_{datetime.now():%m%d_%H%M%S}"
                            demo, next_demo = D.DemoRecorder(str(stem), 1.0 / demo_every), now
                            demo.meta["finger_guard"] = guard.settings() if guard else False   # 엄지 보호 켰는지 (학습 때 확인용)
                            demo.meta["guard_fingers"] = list(guards)                         # 11/27~ 보호한 손가락 (엄지만이면 그 전 기록)
                            demo.meta["thumb_load"] = load_log.path.name if load_log else None   # 같은 시간의 엄지 부하 파일 (demo_t 열로 맞춤)
                            print(f"시범 기록 시작: {stem.name}.mp4/.csv/.json — 물체 번호(1~6) → 스페이스 = 잡기 시작 → Y 성공 / N 실패 = 끝")
    finally:
        if giver:
            giver.close()
        if demo:
            demo.close(time.monotonic())
            print(f"시범 기록 저장: {Path(demo.stem).name} · {demo.summary()}")
        if cam2:
            cam2.close()
        if log_file:
            log_file.close()
        if cam_rec:
            print(f"웹캠 원본 저장: {cam_rec.close()}장")
        if fsr:
            fsr.close()
        if guards:
            print("손가락 보호: " + " · ".join(f"{TG.FINGER_KO[f]} 막힘 {g.blocks}번" for f, g in guards.items())
                  + (f" · 각도 읽기 실패 {max(g.fails for g in guards.values())}번" if any(g.fails for g in guards.values()) else ""))
        if load_log:
            load_log.close()
            print(f"엄지 부하 기록: {load_log.path.name} · {load_log.summary()}")
        if robot:
            robot.close()
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
