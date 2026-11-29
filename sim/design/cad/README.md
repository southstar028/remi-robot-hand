# sim/design/cad — 엄지 받침 회전 구조 CAD (코드로 만든 STEP·STL)

> **11/27부터 STEP 파일은 레포에 올리지 않음** — 노션·Fusion 허브에 따로 올림. 레포에는 시뮬용 STL(`sim_mesh/`)만 있음.
> 아래 표의 `.step` 파일은 각 코드를 돌리면 이 폴더에 다시 만들어짐. 시뮬 모델(`models/thumb_cad.xml`)은 STL만 있으면 열림.

길이 mm, 좌표는 손 기준(시뮬 `sim/AH_Right/mjcf`와 같음: x = 손바닥 앞 · y = 검지 쪽 · z = 손가락 끝 쪽).
방식 A(엄지를 3 mm 띄움) · 회전축 중심 (28.1, 24.5, 26.2) mm, 방향 (−0.5, 0, 0.866) · 웜기어 1:40 (11/20 결정).

| 파일 | 내용 | 만든 코드 |
|---|---|---|
| `thumb_base_v1*.step·stl` | 받침 1차 (판 두 조각 + 축 귀). 엄지 원래 좌표 | `thumb_base_cad.py` |
| `R-Hand_Plate_cut_v1.step` · `R-Wrist_Interface_cut_v1.step` | 엄지가 0~−75° 돌 때 걸리는 부분을 깎은 손바닥 판·손목 받침 (틈 0, 5° 계단 자국 — 다듬기 전) | `thumb_modify_parts.py` |
| `thumb_worm_v1.step` | 웜기어 배치 1차 (외형) | `thumb_worm_cad.py` |
| `thumb_mech_v2_moving.step` | 돌아가는 쪽(최종 v2k): 받침 (판 + 나팔 기둥 + 허브 + 웜휠). 엄지 원래 좌표 | `thumb_mech_v2.py` |
| `thumb_mech_v2_fixed.step` | 고정 쪽(최종 v2k): 브래킷 · 축 핀 · 멈춤 핀 · 웜 · 웜 서보(SCS0009 외형). 손 좌표(3 mm 띄운 뒤) | `thumb_mech_v2.py` |
| `thumb_mech_v2_worm.step` · `thumb_mech_v2_fixed_noworm.step` | SolidWorks 애니메이션용: 웜만 · 웜 뺀 고정 부품 | `thumb_mech_v2.py` |
| `sim_mesh/base_*.stl` · `sim_mesh/mech_*.stl` | 시뮬용 메시: 받침 2조각 · 고정 부품 5개 (STL은 레포에 있음) | `thumb_sim_cad.py` |

- 웜·웜휠 톱니는 근사(헬리컬) 모양, 나사 구멍은 아직 없음 (배치·간섭 확인용)
- 손바닥 판·손목 받침 깎기(`*_cut_v1.step`)는 11/25 결정으로 최종 설계에서 안 씀 (프레임 간섭은 그대로 둠)
- 깎은 손바닥 판·손목 받침은 제작사(Pollen Robotics) AmazingHand 기계 설계(CC BY 4.0, https://github.com/pollen-robotics/AmazingHand)를 바탕으로 수정한 것
- 제작사 손 조립 STEP은 레포에 넣지 않음 — Onshape에서 받아 `REMI_HAND_STEP` 환경변수 또는 `~/Downloads/R_AHand_URDF.step`
- 중간 계산 파일 `cut_*_lift*.step`(깎을 모양)은 크기가 커서 올리지 않음 — `thumb_clearance_cut.py`로 다시 만듦
