# 5번 · 엄지 받침 축 토크 비교

저장소 루트에서 Python 3.10 이상으로 실행합니다. 추가 패키지는 필요 없습니다.

```sh
python sim/design/thumb_torque_compare.py sim/design/thumb_config.json --out sim/design/results/torque
```

`sim/design/results/torque/torque.html`을 브라우저에서 열면 각도별 그래프, 비교표, 최대 요구 토크 한 줄 요약이 나옵니다. `sim/design/results/torque/torque.csv`도 생성됩니다. 기본 설정은 예시용 가상 입력입니다.

## SolidWorks STL로 계산하기

1. 받침과 함께 회전하는 부품을 조립품의 **같은 좌표계, 같은 단위, 0° 자세**로 각각 STL 내보내기 합니다. 고정 부품은 제외합니다.
2. 설정의 `length_unit`(mm 또는 m), `pivot`(축 위 점 XYZ), `axis`(축 방향 XYZ), `gravity_m_s2`(조립품 좌표계의 중력 벡터)를 채웁니다. 회전 부호는 축 방향에 대한 오른손 규칙입니다.
3. `parts`의 각 항목을 `{"stl":"bracket.stl","mass_kg":0.045}` 형태로 작성합니다. 경로는 설정 파일 기준입니다. 닫힌 STL에서 균일 밀도 부피 중심을 계산합니다. 인필, 혼합 재질, 실물 밸런스 등을 반영하려면 SolidWorks 질량 특성이나 측정값으로 `{"mass_kg":0.045,"com":[28,0,0]}`을 대신 쓰세요. 질량은 kg입니다.
4. `forces`에 하중이 작용하는 0° 위치 `point`와 조립품 기준으로 방향이 고정된 힘 벡터 `force_N`을 넣습니다. 적용점은 받침과 함께 회전합니다. 중력만 볼 때는 `"forces":[]`로 설정하세요.
5. 실물 서보와 전원에 맞게 `motor`를 입력하고 `example`을 false로 바꿉니다. 직결이면 외부 감속비와 효율은 1입니다. 웜기어가 있으면 서보 출력축에서 받침축까지의 **추가** 감속비(입력 회전수 / 출력 회전수)와 전달 효율을 입력하세요. 서보의 내부 감속은 사양에 반영되어 있습니다.

이 경로는 축 방향으로 투영한 모멘트의 합으로 준정적 토크를 구합니다. 충돌 반력, 가속·감속 관성, 베어링 마찰, 웜기어의 역구동과 정지 유지 특성은 별도 모델이나 측정값이 필요합니다. 웜기어 환산은 구동 방향의 단순 모델입니다.

## 기존 시뮬레이션 토크로 비교하기

시뮬레이션에서 **받침 회전축 기준 요구 토크**를 각도별로 내보내세요. 아래 값은 형식 예시입니다.

```csv
angle_deg,axis_torque_Nm
0,0.05
-45,0.08
-90,0.02
```

```sh
python sim/design/thumb_torque_compare.py sim/design/thumb_config.json --simulation-csv sim_torque.csv --out sim/design/results/torque_sim
```

이 경로는 CSV 토크를 그대로 요구값으로 사용합니다. 같은 각도에 샘플이 여러 개라면 CSV에 남겨 비교할 수 있습니다. 거리·충돌 표만 있는 경우에는 하중 조건과 축 반력 토크가 추가로 필요합니다.

## 모터 비교 기준

Amazing Hand 원본의 Feetech SCS0009 프리셋은 4.8 V(정격 0.65, 스톨 1.89 kgf·cm)와 6 V(정격 0.75, 스톨 2.30 kgf·cm)를 지원합니다. 다른 모터나 전압에는 N·m 단위의 `rated_Nm`, `stall_Nm`을 둘 다 입력하세요.

받침축 환산 토크 = 서보 출력 토크 × 외부 감속비 × 효율. 정격 여유 = 받침축 환산 정격 − (요구 토크 절댓값 × 안전계수). 스톨선은 정지 상태의 상한 참고값입니다. 예시 안전계수 1.5는 설계 입력으로 바꿀 수 있습니다.

- [Pollen Robotics Amazing Hand 원본 릴리스](https://github.com/pollen-robotics/AmazingHand/releases/tag/v1.0)
- [Feetech SCS0009 제품 사양서, 5절](https://www.feetechrc.com/Data/feetechrc/upload/file/20220915/6379883463905538176347522.pdf)
