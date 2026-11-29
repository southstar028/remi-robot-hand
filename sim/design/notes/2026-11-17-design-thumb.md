# 2026-11-17 설계팀 — 엄지 받침 회전 시뮬 (이서연)

> 과제 안내: `sim/design/README.md` · 브랜치 `design-thumb-seoyeon` (커밋 전)
> 실물은 만들지 않고 MuJoCo 시뮬로만 비교. 원본 `sim/AH_Right/mjcf/` 는 수정하지 않음

## 한 일 (순서대로)

| 단계 | 내용 | 결과 |
|---|---|---|
| 준비 | main 최신으로 받고 `design-thumb-seoyeon` 브랜치 생성 · mujoco 3.15.0 import 확인 | 정상 |
| A. 구조 파악 | body 트리 출력 → 엄지 받침이 무엇인지 확인 | 받침만 따로 된 body는 없음. 엄지 서보 body 2개(`custom_servo_horn_4` = ID 7, `rotule_ball_8` = ID 8)가 손바닥(`r_wrist_interface`)에 바로 붙어 있음 |
| B. 기준 거리 재현 | `thumb_gap.py` — 굽힘 −30~90°(1°) × 벌림 −20~20°(2°) 전부 훑어 엄지 끝 ↔ 각 손가락 끝 최소 거리 | 검지 6.1 · 중지 38.7 · 약지 72.0 mm (기준값 6 · 39 · 72 mm와 일치) |
| C. 받침 고정 회전 | `thumb_rotate.py` — 받침을 손가락 방향 축(z)으로 손바닥 쪽 0~60°, 5°씩 돌려 고정 | 45°에서 검지 6.5 · 중지 7.2 · 약지 32.2 mm (기존 계산 7 · 8 · 32 mm와 일치) |
| D. 회전 관절 + 모터 | `thumb_hinge.py` — 받침에 hinge 1개 + 위치 제어 모터 1개(범위 −90~0°), 축은 손가락 방향에서 손등 쪽으로 30° 기울임 | −10° 검지 · −40° 중지 · −60° 약지와 최소 거리 0.1 mm 이하. 모터에 −40° 명령 → 2초 뒤 −40.0° |

## 결과 숫자

**받침 고정 회전 (손바닥 쪽, mm)**

| 각도 | 검지 | 중지 | 약지 |
|---|---|---|---|
| 0° (기존) | 6.1 | 38.7 | 72.0 |
| 30° | 0.1 | 19.0 | 48.5 |
| 45° | 6.5 | 7.2 | 32.2 |
| 60° | 14.6 | 0.5 | 14.6 |

- 각도를 키우면 중지·약지는 가까워지고 검지는 멀어짐 → 고정 각도 하나로는 세 손가락을 다 맞출 수 없음

**받침 회전 관절 (mm)**

| 관절 각도 | 검지 | 중지 | 약지 |
|---|---|---|---|
| 0° | 6.1 | 38.7 | 72.0 |
| −10° | 0.1 | 27.3 | 60.6 |
| −40° | 24.5 | 0.1 | 22.0 |
| −60° | 45.6 | 14.0 | 0.0 |

전체 표: `sim/design/results/thumb_rotate_gaps.csv`, `thumb_hinge_gaps.csv`

## 그림 (`sim/design/results/`)

- `thumb_rotate_gaps.png` — 엄지 받침 고정 각도에 따른 손끝 최소 거리 (보고서 그림 1)
- `thumb_hinge_poses.png` — 엄지 받침 관절 각도별 엄지-손가락 최근접 자세 (보고서 그림 2)
- `thumb_rotate_best.png` — 받침 0° vs 45° 최근접 자세
- `thumb_hinge_gaps.png` — 엄지 받침 관절 각도에 따른 손끝 최소 거리

## 알게 된 것

- README 회전축 고정점 (28.1, 24.5, 26.2) mm = 엄지 뿌리 점(site `closing_1 (4)_2`). 남별 계산 좌표 = 모델 원래 좌표
- 받침 회전 방향: 모델 z축 기준 **−** 방향이 손바닥 쪽 (+로 돌리면 거리가 늘어남)
- 손끝 점(site `tip1~4`)은 껍데기 표면이 아니라 **약 3.3 mm 안쪽**에 있음 → 거리는 "손끝 안쪽 점" 사이 거리
- 모델에 손가락끼리 충돌 계산이 없어서 0 mm 근처 값은 손끝이 서로 파고든 자세일 수 있음
- 접촉을 "손끝 점 사이 6 mm 이하"로 판정하는 방법을 검토했으나 이번 결과에는 쓰지 않기로 함
- matplotlib에서 맑은 고딕을 쓰면 '받'의 ㅏ가 깨져 보임 → 그래프 글꼴을 Hancom Gothic으로 바꿈

## 확인 필요

- README "손끝 점 사이 약 6 mm에서 닿음"의 정확한 뜻 (남별)
- 손끝 점이 맨 끝에서 약 7 mm 안쪽이라는 값 (`tracking/tip_table.py` 설명) — 직접 재 보지 않음
- 손끝 이외 부위의 간섭 → 충돌 모양을 넣는 "선택" 과제에서 확인

## 다음 할 일

- 손가락 마디·손바닥에 충돌 모양 추가 → 실제로 부딪히는지 확인
- 검지 링크 길이 0.8 · 0.9 · 1.1 · 1.2배 비교 (README 과제 "비교")
- git 사용자 이름·이메일 등록 후 커밋·PR (그림 png는 `.gitignore`에 걸려서 `git add -f` 필요)
- 정리 글을 노션 설계팀 가이드 페이지 맨 아래에 올리기 (직접)

## 다시 돌려 보기

```
.\venv\Scripts\python.exe sim\design\thumb_gap.py
.\venv\Scripts\python.exe sim\design\thumb_rotate.py
.\venv\Scripts\python.exe sim\design\thumb_hinge.py
.\venv\Scripts\python.exe -m mujoco.viewer --mjcf=sim/design/models/thumb_hinge.xml
```

## AI 활용

과제 설계·검증 기준 설정과 결과 해석은 직접 수행하고, 시뮬레이션 스크립트 작성과 그래프 생성에 Claude Code를 활용함. 계산 결과는 기존 기준값(6 · 39 · 72 mm) 재현 여부로 검증함. (`docs/ai-disclosure.md`에도 기록)
