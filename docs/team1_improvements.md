# 우리 SLAM 드론 개선 검토 (v11 기준)

작성일: 2026-11-27. 기준 코드: `agents/team1_slam.py` (v11, 시드 20개 20/20 성공).

## 1. 현재 상태와 시간이 새는 곳

| 항목 | 값 |
|---|---|
| 기본 조건 랩 타임 중앙값 | 667.8 s (vDEMO 시드 32개 중앙값 395 s) |
| 좌표 오차 20 m 랩 타임 중앙값 | 686.3 s (vDEMO 445 s) |
| 구조까지 (20개 중앙값) | 370.6 s |
| 귀환 (20개 중앙값) | 297.3 s |
| 최고 속도 | 수평 1.5 m/s (시뮬레이터 한계는 3 m/s, 추락 기준 2 m/s 충돌) |

가는 길과 오는 길이 모두 vDEMO보다 약 2배 느리다. 원인은 크게 세 가지다.

1. **속도 상한이 낮다.** 넓은 통로에서도 1.5 m/s로만 난다.
2. **경로가 지그재그다.** 0.5 m 격자 위 26방향 다익스트라 경로를 그대로 따라가서, 실제보다 길게 돌아간다.
3. **귀환이 갈 때 경로(브레드크럼)를 되짚는다.** 갈 때 들른 갈림길, 수색 경로가 귀환에도 남는다.

## 2. 제안 (효과 큰 순)

### 2-1. 여유 공간에 따라 속도 올리기 (랩 타임, 효과 큼)
- 경로 주변 벽까지의 거리(이미 계산하는 거리 변환 값)가 2 m 이상이면 최고 속도를 2.5~3 m/s로, 좁으면 지금처럼 1.5 m/s 이하로 둔다.
- 감속 거리: 4 m/s² 감속이면 3 m/s에서 약 1.1 m. 앞 장애물 거리로 속도를 정하는 지금 규칙(`fly_to`)을 그대로 쓰면 된다.
- 벽 1.2 m 안의 난류(README 6장)와 2 m/s 충돌 추락 기준 때문에, 벽 가까이에서는 반드시 감속해야 한다.
- 근거: FUEL은 "보수적인 움직임"을 탐사가 느린 주된 이유로 꼽고, 최소 시간 궤적으로 3~8배 빠른 탐사를 보고했다 [FUEL].

### 2-2. 경로 다듬기 (랩 타임, 효과 중간)
- 다익스트라 경로를 그대로 따르지 말고, 눈에 보이는(장애물 없는) 가장 먼 경로점으로 바로 가게 줄인다(string pulling).
- 그리드 위에서 이렇게 "아무 각도" 경로를 만드는 대표 방법이 Theta*다 [Theta*].
- 더 나아가면 최소 snap 궤적으로 부드럽게 이어 속도를 유지할 수 있다 [Min-snap].

### 2-3. 귀환을 지도 위 최단 경로로 (랩 타임, 효과 중간)
- 지금은 브레드크럼 사슬을 되짚는다(되돌아온 곳은 잘라 내지만, 갈 때 헤맨 경로가 남는다).
- 귀환할 때는 이미 만든 지도 위에서 입구까지 최단 경로를 찾는다. 지도가 크니 거친 격자(예: 2 m)로 전체 경로, 고운 격자(0.5 m)로 주변 경로를 나눠 계산한다. TARE와 GBPlanner가 쓰는 "전역-지역 2단 계획"과 같은 생각이다 [TARE] [GBPlanner].
- 위험: 지도 오차가 있는 곳을 지름길로 잡으면 막힐 수 있다. 막히면 브레드크럼으로 되돌아가는 대비책을 둔다.

### 2-4. 탐사 목표 고르기 개선 (랩 타임 + 견고성)
- 지금은 "경계까지 경로 길이 + 1.5 × 생존자까지 직선거리"가 가장 작은 경계를 고른다. 갈림길(약 (75, -2))에서 몇 시드가 1분 가까이 헤맸다.
- 경계마다 "새로 볼 수 있는 미탐색 칸 수(정보 이득)"를 점수에 넣는다. 이것이 프런티어 탐사의 원래 생각을 3D로 확장한 방식이다 [Yamauchi] [FUEL].

### 2-5. 위치 보정 개선 (견고성)
- 지금: 이동(translation)만 보정, 점-점 ICP(복셀 중심), 오래된 칸에만 맞춤.
- 위치 오차의 대부분은 **방향(yaw) 오차**가 쌓여서 생긴다(시뮬레이터 오도메트리가 회전한 각도에 비례해 방향 오차를 키운다). 방향도 함께 보정하면 생존자 근처 오차(지금 최대 약 6 m)를 줄일 수 있다.
- 점-면(point-to-plane) ICP로 바꾸면 복셀 양자화 영향을 줄일 수 있다 [FAST-LIO2].
- 맞춤 거리 기준을 고정값이 아니라 최근 움직임에 맞춰 바꾸는 방법이 KISS-ICP에 있다(간단하고 튼튼한 점-점 ICP) [KISS-ICP].
- 매끈한 터널처럼 한 방향이 잘 안 잡히는 경우(퇴화)는 그 방향의 보정을 빼야 한다 [Degeneracy]. 갈림길에서 보정이 잘못 맞던 문제(v1 시절 관찰)와 관련 있다.
- 주의: `lio.py`가 같은 문헌을 쓰고 있으니, 코드는 따로 짜고 보고서에 출처를 밝힌다.

### 2-6. 생존자 수색 개선 (도전 과제 시간)
- 지금은 받은 좌표 주위 원(4~24 m) 위의 지점을 차례로 돈다. 좌표 오차 20 m 시드 0·3·6에서 수색에 2~4분이 걸렸다.
- 탐지기 시야(6 m, ±60°)로 이미 본 칸을 지도에 표시하고, **아직 안 본 칸이 많은 곳**부터 가는 "커버리지 수색"으로 바꾼다.

### 2-7. 시간·배터리 안전장치 (견고성)
- 남은 시간(또는 배터리)이 귀환 예상 시간보다 적어지면 수색을 멈추고 귀환한다. 과거 실패 중 두 건(시드 0, 9)이 구조 뒤 귀환 중 배터리 소진이었다.

### 2-8. LiDAR 왜곡 보정 (선택)
- 빠르게 돌 때 스캔이 일그러진다(README 4장). `obs.lidar_t`와 `obs.imu`로 빔마다 자세를 보정한다(deskew). FAST-LIO2도 이 보정을 한다 [FAST-LIO2].

## 3. 진행 순서 제안

1. 2-1(속도) → 시드 20개로 확인. 가장 적은 코드로 가장 큰 효과.
2. 2-2(경로 다듬기) → 시드 20개.
3. 2-7(시간 안전장치) → 실패를 막는 보험.
4. 그다음 2-3, 2-4, 2-6, 2-5 순.

원칙: 한 번에 하나씩 바꾸고, 시드 20개에서 지금(v11, 20/20)보다 나쁘면 되돌린다.

## 4. 참고 자료 (모두 무료로 읽을 수 있음)

- [Yamauchi] B. Yamauchi, "A Frontier-Based Approach for Autonomous Exploration," CIRA 1997. https://typeset.io/pdf/a-frontier-based-approach-for-autonomous-exploration-7rz3ldf0tq.pdf (IEEE 목록: https://ieeexplore.ieee.org/document/613851)
- [OctoMap] A. Hornung et al., "OctoMap: An Efficient Probabilistic 3D Mapping Framework Based on Octrees," Autonomous Robots 2013. https://www.hrl.uni-bonn.de/papers/hornung13auro-preprint.pdf
- [KISS-ICP] I. Vizzo et al., "KISS-ICP: In Defense of Point-to-Point ICP," RA-L 2023. https://arxiv.org/abs/2209.15397
- [FAST-LIO2] W. Xu et al., "FAST-LIO2: Fast Direct LiDAR-inertial Odometry," T-RO 2022. https://arxiv.org/abs/2107.06829
- [Degeneracy] J. Zhang, M. Kaess, S. Singh, "On Degeneracy of Optimization-based State Estimation Problems," ICRA 2016. https://frc.ri.cmu.edu/~zhangji/publications/ICRA_2016.pdf
- [FUEL] B. Zhou et al., "FUEL: Fast UAV Exploration using Incremental Frontier Structure and Hierarchical Planning," RA-L 2021. https://arxiv.org/abs/2010.11561
- [TARE] C. Cao et al., "TARE: A Hierarchical Framework for Efficiently Exploring Complex 3D Environments," RSS 2021. https://www.roboticsproceedings.org/rss17/p018.html
- [GBPlanner] Dang et al., GBPlanner (JFR 2020) / GBPlanner2: "Autonomous Teamed Exploration of Subterranean Environments using Legged and Aerial Robots," ICRA 2022. https://arxiv.org/abs/2111.06482
- [CERBERUS] M. Tranzatto et al., "Team CERBERUS Wins the DARPA Subterranean Challenge: Technical Overview and Lessons Learned." https://arxiv.org/abs/2207.04914
- [NeBula] A. Agha et al., "NeBula: TEAM CoSTAR at the DARPA Subterranean Challenge," JFR 2021. https://arxiv.org/abs/2103.11470
- [Theta*] K. Daniel, A. Nash, S. Koenig, A. Felner, "Theta*: Any-Angle Path Planning on Grids," JAIR 2010. https://arxiv.org/abs/1401.3843
- [Min-snap] D. Mellinger, V. Kumar, "Minimum Snap Trajectory Generation and Control for Quadrotors," ICRA 2011. (무료 사본 예: https://arxiv.org/abs/2105.01788 — 최소 snap 후속 연구, 원 논문 요약 포함)
