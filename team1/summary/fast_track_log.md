# Fast track (20 runs: seeds 0-9 x te0/te20), lap time only
Started 2026-12-15 13:05. Base = v79 (agents/team1_fast.py), 20-run mean 311.5 s.
Gate: 20/20 success, mean lap lower than current best. Hits/landing reported.
Existing data on these 20: v87 309.7 (-1.79/run), v91 310.5 (-0.95/run).

| round | candidate | change | result | verdict |
|---|---|---|---|---|
| 1 | d01 | v87 (land approach 2.5 / near 2.0 / floor lift) + survivor approach 2.0 | 20/20, 308.9 (-2.58/run vs v79), hit 0.69, land 1.54 | ok |
| 1 | d02 | v91 (survivor approach 2.0) + faster descent over base (-0.15/-0.3/-0.7) | 20/20, 308.4 (-3.06/run), hit 0.94, land 1.21 | **best** |
| R2 | d03 = d01 + 빠른 하강 | 20/20 | 306.9 | -4.64 | hit 1.04 land 0.93 | **best** |
| R2 | d04 = d02 + RESCUE_R 2.8 + HOLD_S 0 | 20/20 | 308.1 | -3.43 | hit 0.93 land 1.26 | d02 대비 -0.37 |
| R3 | d05 = d03 + RESCUE_R 2.8 + HOLD_S 0 | 20/20 | 306.9 | -4.57 | hit 0.97 land 0.77 | 동급 |
| R3 | d06 = d03 + TUBE_GAIN 1.0 + VZ_MAX 1.5 | 20/20 | 306.9 | -4.57 | hit 0.88 land 1.78 | 동급 |
| R3 | d07 = d03 + SEARCH_V 2.5 + CLIMB_AIR 2.5 | 20/20 | 306.6 | -4.93 | hit 0.84 land 1.89 | **best(근소)** |
| 분석 | d03: 출발~구조 평균 ~169s, 복귀 ~137s | | | | | 복귀 구간이 큼 |
| R4 | d08 = d07 + V_MAX 2.0 + FAST_CLEAR 1.0 | 20/20 | 304.0 | -7.49 | hit 1.08 land 1.25 | **best** |
| R4 | d09 = d07 + LOOK 2.0 + TUBE_R 0.7 | 20/20 | 304.7 | -6.79 | hit 0.94 land 0.89 | 좋음 |
| R4 | d10 = d07 + RESCUE_R/HOLD_S + TUBE_GAIN/VZ_MAX | 20/20 | 307.5 | -4.00 | hit 0.89 land 2.72 | 기각 |
| R5 | d11 = d08 + LOOK 2.0 + TUBE_R 0.7 | 20/20 | 305.5 | -5.97 | hit 0.71 land 0.92 | d08보다 느림 |
| R5 | d12 = d11 + SLOW_CLEAR 0.5 + FAST_CLEAR 0.9 | 20/20 | 301.2 | -10.29 | hit 0.76 land 0.93 | **best, 20/20 단축** |
| R5 | d13 = d11 + LOOK 2.5 | 20/20 | 308.6 | -2.85 | hit 1.48 land 1.30 | 기각 |
| auto | d14 = d12 + SLOW/FAST_CLEAR -0.1 | 20/20 | 303.0 | -8.51 | hit 1.33 land 1.38 |
| auto | d15 = d12 + V_MAX 2.2 | 20/20 | 302.7 | -8.79 | hit 1.24 land 2.14 |
| auto | d16 = d12 + LOOK 1.5 | 20/20 | 303.3 | -8.22 | hit 1.07 land 2.64 |
| auto | -> no gain, best stays d12 301.2 | | | | | |
| auto | d17 = d12 + TUBE_GAIN 0.9->1.0 | 20/20 | 304.7 | -6.80 | hit 0.89 land 2.64 |
| auto | d18 = d12 + TUBE_R 0.7->0.6 | 20/20 | 303.8 | -7.74 | hit 1.53 land 1.40 |
| auto | d19 = d12 + VZ_MAX 1.4->1.5 | 20/20 | 305.8 | -5.69 | hit 0.89 land 0.87 |
| auto | -> no gain, best stays d12 301.2 | | | | | |
| auto | d20 = d12 + SEARCH_V 2.5->2.75 | 20/20 | 301.8 | -9.71 | hit 0.73 land 1.22 |
| auto | d21 = d12 + LAND_APPROACH_GAIN 1.0->1.3 | 20/20 | 301.2 | -10.30 | hit 0.76 land 0.93 |
| auto | d22 = d12 + LAND_NEAR_VMAX 2.0->2.3 | 20/20 | 303.2 | -8.25 | hit 0.81 land 1.49 |
| auto | -> no gain, best stays d12 301.2 | | | | | |
| auto | d23 = d12 + CLIMB_AIR 2.5->2.0 | 20/20 | 301.0 | -10.54 | hit 1.46 land 1.47 |
| auto | d24 = d12 + LOOK 2.0->1.75 | 20/20 | 306.5 | -5.00 | hit 0.88 land 1.67 |
| auto | d25 = d12 + YAW_RATE_MAX 0.6->0.8 | 20/20 | 304.6 | -6.94 | hit 0.73 land 1.00 |
| auto | -> no gain, best stays d12 301.2 | | | | | |
| R10 | d26 = d12 + HOLD_S 0 | 19/20 | 302.5 | | te20 seed3 실패 | 기각 (HOLD_S 0 위험) |
| R10 | d27 = d12 + RESCUE_R 2.8 | 20/20 | 302.0 | -9.50 | hit 0.93 land 1.16 | 이득 없음 |
| R10 | d28 = d12 + LOOK 2.25 | 20/20 | 303.4 | -8.09 | | 이득 없음 |
| 분석 | d12 seed0 trace: 복귀 351 m / 124 s = 2.83 m/s (최고 3.0) | | | | | 속도 아닌 경로 길이가 문제 |
| R11 | d29 HOME_BOX 1.6 / d30 복귀 경로 직선화 / d31 전체 직선화 | | | | | 진행 중 |
| R11 | d29 = d12 + HOME_BOX 1.6 | 20/20 | 301.5 | -9.99 | hit 0.98 land 2.03 | 이득 없음 |
| R11 | d30 = d12 + 복귀 경로 직선화(SC_CLEAR 1.0) | 20/20 | 299.6 | -11.94 | hit 0.89 land 2.64 | **best, 20/20 단축** |
| R11 | d31 = d12 + 전 구간 직선화 | 20/20 | 302.3 | -9.21 | hit 0.88 land 1.68 | 출발 직선화는 손해 |
| R12 | d32 = d30 + SC_CLEAR 0.8 / d33 = d30 + HOME_BOX 1.6 | | | | | 진행 중 |
| R12 | d32 = d30 + SC_CLEAR 0.8 | 20/20 | 300.3 | -11.22 | hit 0.99 land 2.28 | 이득 없음 |
| R12 | d33 = d30 + HOME_BOX 1.6 | 20/20 | 298.5 | -13.01 | hit 1.13 land 1.50 | **best, 20/20 단축** |
| R13 | d34 = d33 + HOME_BOX 2.0 / d35 = d33 + SC_MAX 40 | | | | | 진행 중 |
| R13 | d34 = d33 + HOME_BOX 2.0 | 19/20 | 299.6 | | te20 seed0 착륙 3.82 m 실패 | 기각 |
| R13 | d35 = d33 + SC_MAX 40 | 20/20 | 300.8 | -10.74 | hit 1.01 land 2.00 | 이득 없음 |
| R14 | d36 = d33 + TARGET_W 3.0 / d37 = d33 + INFO_W 4.0 | | | | | 진행 중 |
| R14 | d36 = d33 + TARGET_W 3.0 | 20/20 | 302.6 | -8.90 | hit 1.30 land 2.95 | te20 손해, 기각 |
| R14 | d37 = d33 + INFO_W 4.0 | 20/20 | 307.1 | -4.42 | land 2.71 | 기각 |
| R14 | d38 = d33 + TARGET_W 4.0 | 20/20 | 297.6 | -13.85 | hit 0.81 land 1.10 | d33 대비 -0.9 (노이즈 범위, 보류) |
| R15 | d39 SWITCH_GAIN 1.5 / d40 GIVEUP_S 30 / d41 VISIT_W 2.5 (모두 d33 기준) | | | | | 진행 중 |
| R15 | d39 SWITCH_GAIN 1.5 / d40 GIVEUP_S 30 | 4/20 | | | 4판 모두 d33과 완전 동일 → 미작동, 중단 | |
| R15 | d41 = d33 + VISIT_W 2.5 | 20/20 | 302.8 | -8.68 | te20 308.0 | 기각 |
| R16 | d42 = d33 + REPLAN_S 0.5 | 20/20 | 298.7 | -12.75 | hit 1.10 land 1.75 | 동급 |
| R16 | d43 = d33 + CLEAR 0.6 | 20/20 | 298.5 | | d33과 완전 동일 (0.5 m 격자: 0.6과 0.7 같은 기준) | 미작동 |
| R16 | d44 = d33 + WALL_W 1.5 | 20/20 | 302.2 | -9.31 | hit 1.73 | 기각 |
| R17 | d47 CLEAR 0.5 / d48 HOME_BOX 1.3 / d49 TARGET_W 4 + REPLAN 0.5 (d33 기준) | | | | | 진행 중 |
| R17 | d47 = d33 + CLEAR 0.5 | 19/20 | 306.1 | | te0 seed0 실패 | 기각 |
| R17 | d48 = d33 + HOME_BOX 1.3 | 20/20 | 299.0 | -12.46 | | 이득 없음 |
| R17 | d49 = d33 + TARGET_W 4.0 + REPLAN_S 0.5 | 20/20 | 294.6 | -16.87 | hit 0.92 land 1.64 | **best** |
| R18 | d50 REPLAN 0.3 / d51 TARGET_W 5 / d52 SEARCH_V 2.75 (d49 기준) | | | | | 진행 중 |
| R18 | d50 = d49 + REPLAN_S 0.3 | 20/20 | 297.9 | -13.62 | hit 1.35 | 기각 |
| R18 | d51 = d49 + TARGET_W 5.0 | 19/20 | 299.4 | | te20 seed6 실패 | 기각 |
| R18 | d52 = d49 + SEARCH_V 2.75 | 20/20 | 295.5 | -16.00 | | 이득 없음 |
| R19 | d55 TARGET_W 3.5 / d56 REPLAN_S 0.7 / d57 FAST_CLEAR 0.8 (d49 기준) | | | | | 진행 중 |
| R19 | d55 TARGET_W 3.5 | 20/20 | 295.4 | -16.08 | land 2.77 | 이득 없음 |
| R19 | d56 REPLAN_S 0.7 | 20/20 | 296.0 | -15.54 | | 이득 없음 |
| R19 | d57 FAST_CLEAR 0.8 | 20/20 | 298.2 | -13.30 | | 기각 |
| R20 | d58 생존자 접근 2.5 m/s·2.0 m 앞 정지 / d59 LAND_APPROACH_R 5 / d60 CRUMB_STEP 3 (d49 기준) | | | | | 진행 중 |
| R20 | d58 = d49 + SURV_VMAX 2.5 + 생존자 2.0 m 앞 정지 | 20/20 | 292.5 | -19.00 | hit 0.90 land 1.12 | **best** |
| R20 | d59 = d49 + LAND_APPROACH_R 5.0 | 20/20 | 293.5 | -17.99 | | 개선 (d58과 결합 시험) |
| R20 | d60 = d49 + CRUMB_STEP 3.0 | 20/20 | 295.2 | -16.29 | | 이득 없음 |
| R21 | d64 = d58 + LAND_APPROACH_R 5 / d65 = d58 + TURN_DEADBAND 60 / d66 = d58 + PLAN_XY 30 | | | | | 진행 중 |
| R21 | d64 = d58 + LAND_APPROACH_R 5 | 20/20 | 292.0 | -19.50 | hit 1.00 land 0.88 | d58 대비 -0.5 (잡음 범위), 보류 |
| R21 | d65 = d58 + TURN_DEADBAND 60 | 20/20 | 296.2 | -15.34 | te0 298.4 | 기각 |
| R21 | d66 = d58 + PLAN_XY 30 | 20/20 | 293.6 | -17.88 | | 이득 없음 |
| R22 | d67 SURV_VMAX 3.0 / d68 생존자 2.5 m 앞 정지 / d69 SEARCH_START_R 18 (d58 기준) | | | | | 진행 중 |
| R22 | d67 = d58 + SURV_VMAX 3.0 | 20/20 | 292.3 | -19.16 | hit 0.91 land 0.98 | d58과 동급 |
| R22 | d68 = d58 + 생존자 2.5 m 앞 정지 | 17/20 | | | 중단 (d58 대비 +0.8/판) | 기각 |
| R22 | d69 = d58 + SEARCH_START_R 18 | 17/20 | | | 중단 (te20 +2.5/판) | 기각 |
| 종료 | R23·R24 중단. 최종 선택: **d64** (292.0, 20/20, hit 1.00, land 0.88) | | | | | **final** |
