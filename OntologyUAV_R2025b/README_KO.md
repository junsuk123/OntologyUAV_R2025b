# 온톨로지 기반 모듈형 정책 신경망을 이용한 이동 플랫폼 자율 착륙 (MATLAB R2025b)

이 프로젝트의 주 파이프라인은 **이동 플랫폼 착륙을 위한 온톨로지 기반 모듈형 정책 신경망**입니다. 사람이 온톨로지 지식그래프로 정책의 연산 구조(어떤 개념이 어떤 개념에 영향을 주는가)를 정하고, 그래프의 노드와 관계마다 놓인 작은 MLP가 그 구조 안의 비선형 연산을 PPO로 학습합니다.

| 구분 | 내용 |
|---|---|
| 사람이 정하는 것 | 개념 노드 19개, 의미 관계 42개(DAG), 관측을 어느 노드에 넣는가, 어느 노드가 행동을 내는가(제어 노드 3개), 카메라 투영 같은 입력 쪽 고정 연산 |
| PPO가 학습하는 것 | 노드 MLP 19개와 관계(엣지) MLP 42개의 가중치. 정책에는 이 MLP들 말고 다른 연산이 없습니다(게이트·행동 결합 규칙·출력 헤드 없음) |
| 정책 입력 | 26차원 관측 = 물리 추정 상태 14 + 관측 상태 12 |
| 정책 출력 | ENU 3축 순가속도 명령 `a = a_max ⊙ tanh(z)` |
| 크리틱 | 26차원 관측을 받는 일반 MLP (액터와 파라미터를 공유하지 않음) |

코드는 패키지 `+uavrl/+landing`에 있고, 6-DOF 기체·센서·EKF는 기존 `+uavrl` 시뮬레이터를 그대로 씁니다. 이전의 주 파이프라인이던 "R-GAT 라우터가 여섯 정책 중 하나를 고르는" 다중 정책 구성은 삭제하지 않고 12절의 보조 파이프라인(`run_all_router`)으로 남겼습니다.

## 1. 실행 순서

MATLAB R2025b에서 프로젝트 루트 폴더를 Current Folder로 설정합니다.

```matlab
run_all
```

`run_all`은 **제안 모델을 다시 학습하지 않고**, 일반 PPO 기준 모델 학습과 비교 검증만 합니다.

1. `run_landing_smoke_test`: 구조 검사 (몇 초).
2. `train_landing_baseline`: 그래프 없이 26차원 관측을 받는 일반 MLP 정책을 PPO로 학습 (약 8분).
3. `run_landing_comparison`: 제안 모델과 기준 모델을 같은 시험 에피소드로 비교 (학습 분포 안 + 분포 밖 5개 조건, 1~3분).

제안 모델은 `models/landingPolicy_ontology.mat`을 그대로 불러 씁니다. 이 파일이 없을 때만 `train_landing_policy`를 먼저 실행합니다. 2단계는 기존 기준 모델 파일을 학습이 끝난 뒤 교체하며, 비교만 다시 하려면 `run_landing_comparison`만 실행하면 됩니다. 출력은 `results/run_all_log.txt`에도 기록됩니다. 각 스크립트는 따로 실행할 수 있습니다.

| 스크립트 | 하는 일 | 결과물 |
|---|---|---|
| `run_landing_smoke_test` | 좌표·카메라 기하·관측 의미·온톨로지 구조·정책망·접지 판정·비교 조건·폐루프 검사 (학습 불필요, 1분 이내) | 화면 출력 |
| `train_landing_policy` | 제안 모델(`cfg.landing.policy.actor`, 기본 `ontology`)을 PPO로 학습 | `models/landingPolicy_<actor>.mat`, `results/landing_training_<actor>.csv` |
| `train_landing_baseline` | 기준 모델(`cfg.landing.comparison.baseline`, 기본 `mlp`)을 같은 설정으로 학습. 제안 모델은 건드리지 않음 | 위와 같은 형식 |
| `run_landing_comparison` | 제안 모델과 기준 모델을 조건 6개에서 같은 에피소드 100개씩으로 비교 (학습 없음) | `results/landing_comparison.csv`, `landing_comparison_models.csv`, `landing_comparison_episodes.csv`, PNG 2개 |
| `train_landing_comparison` | 세 액터(`ontology`, `semantic_mlp`, `mlp`)를 모두 처음부터 차례로 학습 (제안 모델도 다시 학습함) | 모델·학습 기록 세 벌 |
| `run_landing_monte_carlo` | `models/`에 있는 모든 액터와 기준 제어기를 같은 시험 에피소드 100개로 평가 | `results/landing_monte_carlo.csv`, `results/landing_episodes_<이름>.csv` |
| `run_landing_demo` | 에피소드 하나를 비행하고 그림 4개 표시 (학습된 정책이 없으면 기준 제어기) | `results/latestLanding.mat` |
| `show_landing_ontology` | 관측 표, 노드·관계 표, 그래프와 MLP 배치 그림 | 그림 1개 |

Deep Learning Toolbox가 필요합니다(`dlarray`, `dlgradient`, `adamupdate` 기반 사용자 지정 학습 루프). Parallel Computing Toolbox가 있으면 에피소드 수집에 스레드 풀을 씁니다(없으면 직렬). 학습은 8워커 기준 액터 하나에 약 6~8분입니다(`run_all` 전체는 약 7~10분). 학습은 seed가 같으면 풀이 있든 없든 같은 결과를 냅니다(풀 없이 직렬로 수집하면 몇 배 느릴 뿐입니다).

### 학습 중 MATLAB이 종료되는 경우

2026-12-01 11:30에 `run_all`의 학습 단계가 병렬 풀을 시작한 직후 MATLAB이 오류 메시지 없이 닫힌 일이 있었습니다.

- Windows 기록상 원인은 MATLAB 런타임 내부의 힙 손상(예외 코드 0xc0000374)이고, 크래시 덤프의 해당 스레드는 스레드 풀이 워커 세션을 만드는 MATLAB 자체 모듈(`mvm.dll`, `iqm.dll`, `libmwms.dll`) 안에 있었습니다. 프로젝트 코드의 MATLAB 오류가 아닙니다.
- 그 세션은 전날부터 21시간 켜져 있었고, 다른 프로그램들이 메모리를 차지해 여유 물리 메모리가 1 GB 미만이었습니다.
- 메모리를 확보한 뒤 새 데스크톱 세션에서는 같은 코드가 정상 동작했습니다(이전 파이프라인 단계를 먼저 실행한 뒤에도). 배치 모드에서도 다섯 번 정상이었습니다. 즉 재현되지 않았고, 묵은 세션과 메모리 부족 중 어느 쪽이 방아쇠였는지는 가리지 못했습니다.

대비책:

- 긴 학습 전에는 MATLAB을 새로 시작하고 메모리를 많이 쓰는 프로그램을 닫습니다.
- 여유 물리 메모리가 `cfg.landing.ppo.minFreeMemoryGB`(기본 1.5 GB)보다 적으면 병렬 풀을 새로 만들지 않고 경고와 함께 직렬로 수집합니다(몇 배 느리지만 학습 결과는 병렬 실행과 같습니다). 이미 열려 있는 풀은 그대로 씁니다.
- 학습 중 검증할 때마다 그때까지의 최고 정책과 학습 기록을 `models/landingPolicy_<actor>.partial.mat`에 저장하고, 정상 종료하면 지웁니다. 세션이 중간에 끝나도 이 파일은 남습니다. 기존 `models/landingPolicy_<actor>.mat`은 학습이 끝나야 교체됩니다.
- 풀을 아예 쓰지 않으려면 `cfg.landing.ppo.parallel = "off"`, 워커를 별도 프로세스로 띄우려면 `"processes"`(워커마다 메모리가 더 듭니다)로 바꿉니다.

## 2. 전체 파이프라인

```text
6-DOF 기체 + 이동 착륙 플랫폼 (시뮬레이터)
   │
   ├─ 하향 카메라 영상 ─ ArUco 검출 ─ PnP ─┐            (20 Hz, 처리 지연 0.05 s)
   │                                        ├─ 촬영 시각의 항법 표본으로 ENU 변환
   ├─ IMU·GNSS·기압계·자력계 ─ 항법 EKF ────┤            (자기 위치·속도·자세)
   │                                        └─ 패드 추적 필터 (이상치 검사 포함)
   ▼
LandingObservation 메시지 (ROS 2 형식의 필드, 원천 타임스탬프 포함)
   ▼
26차원 정책 관측  =  물리 추정 상태 14  +  관측 상태 12
   ▼
그래프 입력 44  =  관측을 개념 노드에 한 번씩 배치 + 그래프 내부 고정 연산(카메라 투영 7×2, 접촉 기준 2×2)
   ▼
온톨로지 모듈형 액터: 노드 MLP 19개, 엣지 MLP 42개, DAG 순서로 한 번 계산
   ▼
제어 노드의 출력이 곧 행동 평균:  μ_x = h_Lx,  μ_y = h_Ly,  μ_z = h_D
   ▼
z ~ N(μ, σ²),  a = a_max ⊙ tanh(z)   →  기체 내부 자세 제어기 (yaw는 고정 루프로 초기 방위 유지)
```

시뮬레이터의 참값은 보상과 종료 판정에만 쓰고 정책에는 주지 않습니다.

## 3. 관측: 센서에서 정책 입력까지

### 3.1 추정의 의존 관계

기체의 센서로 기체 운동을 추정하고, 기체의 카메라로 플랫폼을 관측합니다. 플랫폼은 자기 상태를 보내지 않습니다.

- 기체 운동: IMU·GNSS 등 → 항법 EKF → 기체 위치·속도 `v_u`, 자세.
- 플랫폼 관측: 카메라 영상 → 마커 검출 → PnP → 카메라 기준 마커 위치.
- 상대 운동: PnP 결과를 **촬영 시각의** 기체 항법해로 ENU에 옮기고, 추적 필터가 시간에 따라 이어 붙여 상대 위치 `e`와 상대 속도 `v_r`를 냅니다.
- 플랫폼 속도는 관측하지 않습니다. `v_p = v_u − v_r`로 계산되는 양이며, 그 오차는 `δv_p = δv_u − δv_r`로 두 추정 오차에 묶여 있습니다.

부호 규약은 `e = p_uav − p_pad`, `v_r = v_uav − v_pad`입니다(ENU, 위쪽이 양수). 좌표계는 ROS REP-103을 따릅니다: 세계 `map`은 ENU, 기체 `base_link`는 FLU, 카메라는 optical frame(x 오른쪽, y 아래, z 전방).

### 3.2 물리 추정 상태 (14차원)

| # | 기호 | 의미 | 단위 | 출처 | 정규화 척도 s |
|---|---|---|---|---|---|
| 1–3 | `e_x, e_y, e_z` | 상대 위치 | m | 마커 PnP + 추적 필터 + 항법 | 3, 3, 3 |
| 4–5 | `v_rx, v_ry` | 상대 수평 속도 | m/s | 추적 필터 + 항법 | 1 |
| 6–8 | `v_ux, v_uy, v_uz` | 기체 속도 | m/s | 항법 EKF | 2, 2, 1 |
| 9–10 | `β_x, β_y` | 세계 X–Z, Y–Z 평면에서의 기체 z축 기울기 | rad | 항법 자세 | 0.2 |
| 11–12 | `β̇_x, β̇_y` | 기울기 변화율 | rad/s | 자세 + 기체 각속도 | 1 |
| 13 | `ψ` | 방위각 | rad | 항법 자세 | 0.5 |
| 14 | `ψ̇` | 방위각 변화율 | rad/s | 자세 + 기체 각속도 | 1 |

- 부호 있는 값은 모두 `B(x;s) = x/(|x|+s)`로 정규화합니다.
- `β_x = atan2(b_zx, b_zz)`, `β_y = atan2(b_zy, b_zz)`이고 `b_z`는 ENU로 나타낸 기체 z축입니다. roll/pitch와 달리 yaw와 무관하게 세계 평면에 속합니다. 변화율은 기체 각속도에서 계산하며, 기체 각속도와 Euler 각 변화율을 같은 것으로 취급하지 않습니다.
- 정책 입력에서 뺀 것과 그 이유:

| 뺀 데이터 | 처리 |
|---|---|
| 기체·플랫폼 절대 위치 | 상대 위치만 사용 |
| 플랫폼 속도 | `v_p = v_u − v_r` (필요하면 노드가 계산) |
| 상대 고도, 상대 수직 속도 | `e_z`와 같음, 평면 이동 플랫폼에서는 `v_uz`와 같음 |
| Quaternion, Euler 각, 전체 기울기 | `β_x, β_y, ψ` 하나로 대표 |
| 영상 투영 위치·속도, 시야 여유 | ViewGeometry 노드 안의 고정 연산 |
| 접촉 기준 대비 위치·속도 | ContactCondition 노드 안의 고정 연산 |

### 3.3 관측 상태 (12차원)

"관측 품질"은 정확도나 신뢰 확률이 아니라 **어떤 데이터가 언제 들어왔고 어디까지 처리됐는가**입니다. 그래서 노드 이름을 ObservationStatus로 했습니다.

| # | 기호 | 정의 |
|---|---|---|
| 15 | `τ_img` | 마지막으로 **수신한** 영상의 촬영 시각으로부터의 경과 |
| 16 | `τ_proc` | 마지막으로 **처리를 마친** 영상의 촬영 시각으로부터의 경과 |
| 17 | `τ_accept` | 추적 필터가 마지막으로 **수용한** 측정의 촬영 시각으로부터의 경과 |
| 18 | `τ_nav` | 사용한 항법 표본의 시각으로부터의 경과 |
| 19–24 | `measurement_status` | 마지막으로 처리한 영상의 결과, one-hot 6개 |
| 25 | `b_track` | 상대 상태 추적이 유효한가 |
| 26 | `b_nav` | 기체 항법이 유효한가 |

- 경과시간은 `τ = header.stamp − 원천 stamp`이고 `τ/(τ+0.5 s)`로 넣습니다. 해당 stamp가 아직 없으면 1입니다. 절대 타임스탬프는 정책에 넣지 않습니다.
- 추적 필터가 예측만 하는 동안 필터 상태의 시각은 갱신되지만 `τ_accept`의 기준 시각은 갱신되지 않습니다.

`measurement_status` 코드:

| 값 | 이름 | 영상 | 마커 | PnP | 필터 갱신 |
|---|---|---|---|---|---|
| 0 | `NONE` | 처리한 영상 없음 | – | – | – |
| 1 | `NO_MARKER` | 수신 | 미검출(시야 밖, 가림, 너무 작음) | – | 불가 |
| 2 | `PNP_INVALID` | 수신 | 검출 | 실패 | 불가 |
| 3 | `SYNC_INVALID` | 수신 | 검출 | 성공 | 촬영 시각의 항법 표본·변환이 없어 불가 |
| 4 | `FILTER_REJECTED` | 수신 | 검출 | 성공 | 추적 필터의 이상치 검사에서 거부 |
| 5 | `ACCEPTED` | 수신 | 검출 | 성공 | 수용 |

영상 수신이 끊기면 마지막 결과는 그대로 남고 `τ_img`가 커집니다. 과거의 `ACCEPTED`가 지금의 정상 관측을 뜻하지 않으므로 상태 코드와 경과시간을 함께 줍니다.

- `b_track`: 필터가 시작됐고, 상태가 유한하고, `τ_accept ≤ 2 s`이고, 위치 표준편차가 1.5 m 이하.
- `b_nav`: 위치·속도 추정의 xy/z 유효 조건(공분산 한계)과 자세의 유한성을 만족하고, 표본이 0.1 s보다 오래되지 않음.

### 3.4 메시지 정의

관측은 아래 ROS 2 메시지의 필드 그대로 만들어집니다(`uavrl.landing.observationMsg`). 실제 ROS 연결은 없고, MATLAB 구조체가 같은 필드 이름을 가집니다.

```text
# LandingObservation.msg
std_msgs/Header header                    # stamp: 이 스냅샷의 기준 시각, frame_id: ENU 프레임("map")

geometry_msgs/Vector3 relative_position   # e   = p_uav - p_pad      [m]
float32[2] relative_velocity_xy           # v_r = v_uav - v_pad      [m/s]
geometry_msgs/Vector3 uav_velocity        # v_u                      [m/s]
float32[3] attitude_plane                 # beta_x, beta_y, yaw      [rad]
float32[3] attitude_plane_rate            # 위 세 값의 변화율        [rad/s]

builtin_interfaces/Time last_image_stamp             # 마지막 수신 영상의 촬영 시각
builtin_interfaces/Time last_processed_image_stamp   # 마지막 처리 완료 영상의 촬영 시각
builtin_interfaces/Time last_accepted_image_stamp    # 필터가 마지막으로 수용한 측정의 촬영 시각
builtin_interfaces/Time navigation_sample_stamp      # 사용한 항법 표본의 시각
bool[4] stamp_valid                                  # 위 네 stamp가 존재하는가

uint8 NONE=0
uint8 NO_MARKER=1
uint8 PNP_INVALID=2
uint8 SYNC_INVALID=3
uint8 FILTER_REJECTED=4
uint8 ACCEPTED=5
uint8 measurement_status

bool track_valid
bool navigation_valid
```

실제 시스템에서 각 값이 나오는 메시지는 다음과 같습니다.

| 데이터 | ROS/PX4 메시지 | 이 시뮬레이터에서 대응하는 것 |
|---|---|---|
| 영상, 촬영 시각 | `sensor_msgs/msg/Image` (`header.stamp`) | `uavrl.landing.markerCamera`의 frame.stamp |
| 카메라 내부 파라미터 | `sensor_msgs/msg/CameraInfo` | `cfg.landing.camera` (640×480, HFOV 90°) |
| 마커 상대 위치 | `geometry_msgs/msg/PoseStamped` | frame.padCamera (optical frame) |
| 기체 위치·속도, 유효 플래그 | `px4_msgs/msg/VehicleLocalPosition` | 항법 EKF `est.x`, 공분산 한계 |
| 기체 자세 | `px4_msgs/msg/VehicleAttitude` | `est.euler` |
| 기체 각속도 | `px4_msgs/msg/VehicleAngularVelocity` | 자이로 측정 |
| 좌표 변환 | `tf2_msgs/msg/TFMessage` | `cfg.landing.camera.R_CB`, `t_BC`, 촬영 시각의 항법 표본 |

### 3.5 이 시뮬레이터가 관측을 만드는 방식

- **카메라**: 하향(nadir) 장착, 20 Hz, 처리 지연 0.05 s. 영상을 렌더링하지 않고, 참값 기하로 "ArUco 검출과 PnP가 냈을 결과"를 만듭니다. 마커(0.4 m)의 네 모서리가 모두 영상 안에 있어야 검출되고, 마커가 작게 보일수록(8 px 이하는 검출 불가, 24 px 이상은 확실) 검출 확률이 낮아집니다. PnP 오차는 횡방향이 거리에, 깊이 방향이 거리의 제곱에 비례합니다. 프레임 손실 1 %, PnP 실패 2 %, 변환 실패 0.5 %, 이상치 1 %를 넣습니다.
- **영상 단절**: 에피소드의 25 %에 0.2–0.8 s 동안 영상이 수신되지 않는 구간을 넣습니다.
- **추적 필터**: 패드의 ENU 위치·속도(등속 모델)를 추정합니다. 측정은 촬영 시각의 항법 표본으로 ENU에 옮기고, NIS가 χ²(3) 0.999 한계를 넘으면 거부합니다. 상대 상태는 항법해와의 차로 냅니다.
- **접지 직전**: 고도가 낮아지면 마커가 영상에 다 들어오지 않아 `NO_MARKER`가 되고 `τ_accept`가 커집니다. 기하상 피할 수 없는 소실이며 따로 보정하지 않습니다.
- **시각**: 모든 stamp는 시뮬레이션 시간입니다. 실제 시스템에서는 PX4의 마이크로초 stamp와 ROS 시간을 같은 기준으로 변환한 뒤 차를 구해야 합니다.

## 4. 온톨로지 지식그래프

`uavrl.landing.ontology`가 정의하며 `show_landing_ontology`로 그림과 표를 볼 수 있습니다.

### 4.1 노드 (19개)

| 구분 | 노드 | 기호 | 직접 받는 입력 | 개수 |
|---|---|---|---|---|
| 공통 상태 | ObservationStatus | Q | 관측 상태 12개 | 1 |
| | VerticalState | Z | `e_z, v_uz` | 1 |
| | HeadingState | H | `ψ, ψ̇` | 1 |
| 평면별 관측 (X, Y) | RelativePosition | G | `e_p` | 2 |
| | MotionState | M | `v_rp, v_up` | 2 |
| | AttitudeState | A | `β_p, β̇_p` | 2 |
| 평면별 상황 (X, Y) | ApproachSituation | S | 없음 | 2 |
| | ViewGeometry | V | 카메라 투영 특징 7개 (고정 연산) | 2 |
| | ContactCondition | C | 접촉 기준 대비 위치·속도 2개 (고정 연산) | 2 |
| 공통 상황 | DescentSuitability | E | 없음 | 1 |
| 평면별 제어 (X, Y) | HorizontalControl | L | 없음 (출력이 `μ_p`) | 2 |
| 공통 제어 | VerticalControl | D | 없음 (출력이 `μ_z`) | 1 |

`p ∈ {x, y}`입니다. 관측값 26개는 각각 한 노드에만 들어갑니다. 제어 노드 `L_x`, `L_y`, `D`는 그래프의 끝이며 나가는 관계가 없습니다.

### 4.2 관계 (42개)

| 관계 | 출발 → 도착 | 개수 |
|---|---|---|
| `qualifiesEstimate` | Q → S, V, C (평면별) | 6 |
| `informsApproach` | G, M → S | 4 |
| `affectsVisibility` | G, M, A, Z, H → V | 10 |
| `conditionsContact` | G, M, A, Z → C | 8 |
| `informsLanding` | S, V, C → L | 6 |
| `informsDescent` | C_x, C_y, V_x, V_y, Q → E | 5 |
| `informsVertical` | Z, Q, E → D | 3 |

모든 관계는 앞쪽 층에서 뒤쪽 층으로만 향합니다(DAG). 그래서 반복 메시지 전달이나 자기 연결, attention 없이 층 순서대로 한 번만 계산합니다.

`informsDescent`는 2026-12-01까지 `gatesDescent`라는 이름이었습니다. 연결은 그대로이고, E(DescentSuitability)는 이제 하강 성분에 곱해지는 게이트가 아니라 다른 노드와 똑같은 개념 노드입니다. E의 특징은 `informsVertical` 관계 MLP를 거쳐 D로 들어갑니다.

### 4.3 그래프 안의 고정 연산

이미 알려진 관계는 MLP가 다시 배우게 하지 않고 고정 연산으로 넣습니다(`uavrl.landing.graphInputs`, `viewGeometry`).

- **ViewGeometry**: 관측의 `e`, `v_r`, `v_uz`, `β`, `ψ`와 그 변화율로 자세 회전행렬을 복원하고, 핀홀 모델로 마커 중심의 정규화 영상 좌표(±1이 영상 경계), 그 변화율, 두 축의 경계 여유 `1−|c|`, 투영 유효 플래그를 계산합니다. 패드가 카메라 앞에 있지 않으면 플래그는 0이고 나머지는 0입니다.
- **ContactCondition**: `B(e_p; 0.5 m)`, `B(v_rp; 0.45 m/s)`. 접지 허용치를 척도로 쓴 값이며 접촉을 승인하거나 차단하는 규칙은 아닙니다.
- 투영은 두 축이 함께 있어야 계산되므로 V_x와 V_y는 같은 투영 결과를 받되, 각자 "자기 축 먼저" 순서로 받습니다. X·Y 평면 모듈이 파라미터를 공유할 수 있게 하기 위한 배치입니다.

## 5. MLP 배치

정책은 온톨로지 그래프와 그 위에 놓인 국소 MLP만으로 이루어집니다. 노드 j의 연산은 `h_j = f_j([x_j ; m_ij …])`, 관계 i→j의 연산은 `m_ij = g_ij(h_i)`입니다. `x_j`는 노드가 직접 받는 입력, `[ ; ]`는 이어 붙이기입니다. 모든 MLP는 은닉층 하나(tanh)에 선형 출력입니다. 출력 폭은 4이고, 제어 노드 `L_x`, `L_y`, `D`만 1입니다(그 값이 곧 해당 축의 행동 평균).

| 모듈 | 개수 | 구조 (입력–은닉–출력) |
|---|---|---|
| Q | 1 | 12–8–4 |
| Z, H | 2 | 2–8–4 |
| G | 2 | 1–8–4 |
| M, A | 4 | 2–8–4 |
| S | 2 | 12–16–4 (관계 3개 × 4) |
| V | 2 | 31–16–4 (관계 6개 × 4 + 투영 7) |
| C | 2 | 22–16–4 (관계 5개 × 4 + 접촉 2) |
| E | 1 | 20–16–4 (관계 5개 × 4) |
| L (제어) | 2 | 12–16–1 (관계 3개 × 4) |
| D (제어) | 1 | 12–16–1 (관계 3개 × 4) |
| 관계(엣지) MLP | 42 | 4–8–4 |

- X·Y 평면의 대응하는 모듈은 파라미터를 공유합니다(`cfg.landing.policy.sharePlanes = true`). 서로 다른 파라미터 묶음은 노드 12개, 관계 23개이며 액터 전체가 4,329개입니다(노드 2,578 + 관계 1,748 + logσ 3). 공유하지 않으면 7,462개입니다.
- 공유 덕분에 X·Y 평면 입력을 서로 바꾸면 `μ_x`와 `μ_y`가 정확히 바뀝니다(스모크 테스트 항목). `μ_z`는 E가 두 평면의 메시지를 이어 붙여 받으므로 이 대칭을 구조적으로 보장하지 않습니다.

## 6. PPO와 정책 출력

```text
μ_x = h_Lx     HorizontalControl_X 노드 MLP의 출력
μ_y = h_Ly     HorizontalControl_Y 노드 MLP의 출력
μ_z = h_D      VerticalControl 노드 MLP의 출력
z ~ N(μ, diag(σ²)),  a = a_max ⊙ tanh(z),  a_max = [3, 3, 2.2] m/s²
```

- 행동 평균은 제어 노드의 출력 그대로입니다. 게이트, 부호를 고정한 행동 결합 규칙(softplus 성분의 차), 별도의 출력 헤드는 없습니다. 행동의 부호와 크기를 모두 제어 노드 MLP가 정합니다.
- 초기 정책 평균은 0에 가깝습니다(호버). 제어 노드 MLP의 출력층만 작은 값(0.1배)으로 초기화하며, 일반 MLP 액터의 마지막 층과 같은 방식입니다.
- `σ`는 상태와 무관한 학습 파라미터이고, PPO의 확률비는 저장해 둔 tanh 이전 표본 `z`의 확률로 계산합니다.
- 액터 손실(clipped surrogate + 엔트로피)은 액터의 모든 MLP를 함께 갱신합니다. 모듈별 정답이나 보조 손실은 없습니다. 크리틱 손실은 크리틱만 갱신합니다.
- 크리틱: 26 → 64 → 64 → 1 MLP(5,953개), 리턴/10을 학습합니다.
- 기본 설정(`cfg.landing.ppo`): 반복 60회, 반복당 8,192 스텝 이상(에피소드 16개 묶음 단위로 병렬 수집), γ 0.99, λ 0.95, clip 0.2, 5 epoch, 미니배치 1,024, 학습률 3e-4(액터)/1e-3(크리틱), 기울기 노름 1.0, 평균 KL이 0.045를 넘으면 그 반복의 액터 갱신 중단. 시간 제한으로 끝난 에피소드는 종료 상태로 취급하지 않고 크리틱 값으로 부트스트랩합니다.
- 5회 반복마다 고정된 검증 시드 48개를 정책 평균(잡음 없음)으로 비행하고, 검증 성공률이 가장 높은 정책을 저장합니다.

## 7. 착륙 과제

**시나리오** (`uavrl.landing.createScenario`, 에피소드마다 seed로 결정)

- 장애물 없는 평지. 플랫폼은 임의의 고정 방위로 0–1 m/s로 이동하고, 축마다 진폭 0–0.4 m, 0.3–0.8 rad/s의 흔들림이 더해집니다.
- 기체는 패드 위 4–7 m, 수평으로는 그 고도에서의 영상 반폭의 60 % 이내에서 시작하고, 패드 대비 수평 속도는 0.6 m/s 이하입니다.
- 정책이 시작되기 전 0.6 s 동안 호버하며 추정기가 자리를 잡습니다. 정책 구간의 시간 제한은 25 s입니다.
- 바람·센서 잡음은 기존 시뮬레이터 설정을 그대로 씁니다.

**종료** (`uavrl.landing.contactCheck`, 참값 기준)

| 결과 | 조건 |
|---|---|
| `landing_success` | 패드에 처음 닿는 순간 중심 오프셋 ≤ 0.50 m, 패드 대비 수평 속도 ≤ 0.45 m/s, 침하 속도 ≤ 0.60 m/s, 기울기 ≤ 10° |
| `unsafe_contact` | 패드에 닿았지만 위 조건 중 하나를 벗어남(옆면으로 들어온 경우 포함) |
| `ground_contact` | 패드 밖 지면에 닿음 |
| `lost` | 패드에서 수평 12 m 또는 높이 14 m를 벗어남 |
| `time_limit` | 25 s 안에 끝나지 않음 |

**보상** (`uavrl.landing.reward`, 모든 액터에 같은 함수)

| 항 | 식 |
|---|---|
| 진행 | `(d_prev − d) + (h_e,prev − h_e)`, `d`: 패드 중심까지 수평 거리, `h_e = max(h, 1.5·max(0, d − 0.3))` |
| 시간 | 스텝당 −0.02 |
| 제어 크기 | −0.02 × 정규화 명령 제곱의 평균 |
| 명령 변화 | −0.2 × 직전 스텝 대비 정규화 명령 변화 제곱의 평균 |
| 근접 속도 차 | −0.05 × min(1, 수평 상대 속력) × exp(−h) |
| 과도한 침하 | −0.3 × max(0, 침하 속도 − (0.35 + 0.5·h)) |
| 시야 이탈 | 마커 중심이 영상 밖이면 −0.03 (높이 0.6 m 이상에서만) |
| 종료 | 성공 +10 + 3·(1 − 오프셋/0.5), 불안전 접촉 +2 − 6·min(1, 초과 비율 − 1), 지면 −8, 이탈 −8 |

`h_e`는 패드 축 주위의 깔때기입니다. 수평으로 정렬되지 않은 채 깔때기 아래로 내려가도 진행 보상이 없습니다.

## 8. 비교군과 결과

| 이름 | 액터 | 입력 | 파라미터 수 |
|---|---|---|---|
| `ontology` | 노드 MLP 19개 + 관계 MLP 42개 (제어 노드의 출력이 행동 평균) | 그래프 입력 44 | 4,329 |
| `semantic_mlp` | MLP 44–48–48–3 | 그래프 입력 44 (같은 파생 특징) | 4,662 |
| `mlp` | MLP 26–55–55–3 | 관측 26 | 4,736 |
| `reference` | 사람이 쓴 PD 제어기 (학습 없음) | 같은 관측 메시지 | – |

세 액터는 과제·보상·관측·크리틱·PPO 설정이 같습니다. 두 MLP 액터의 파라미터 수는 온톨로지 액터보다 조금 많습니다. `semantic_mlp`는 "파생 특징을 줬기 때문"과 "그래프 구조 때문"을 구분하기 위한 대조군입니다. 기준 제어기는 같은 관측으로 무엇이 가능한지 보여 주는 참고값이며 학습에 쓰지 않습니다(교사 정책·행동 복제 없음).

**결과** (2026-12-01, 학습 시드 1개)

`ontology`는 게이트와 고정 행동 결합을 없앤 현재 구조로 2026-12-01 14:00에 다시 학습한 모델입니다. `semantic_mlp`와 `mlp`는 구조가 바뀌지 않아 같은 날 앞서 학습한 모델 그대로입니다.

학습·검증에 쓰지 않은 시험 에피소드 100개, 정책 평균(행동 잡음 없음) 기준입니다(`run_landing_monte_carlo`). 저장된 정책은 `models/landingPolicy_<actor>.mat`에 있습니다.

| 제어기 | 착륙 성공 | 실패 내역 | 평균 착륙 시간 | 평균 접지 오프셋 | 평균 접지 침하 속도 |
|---|---|---|---|---|---|
| `ontology` | 100/100 | – | 5.5 s | 0.11 m | 0.34 m/s |
| `semantic_mlp` | 99/100 | 불안전 접촉 1 | 5.4 s | 0.10 m | 0.34 m/s |
| `mlp` | 100/100 | – | 5.6 s | 0.14 m | 0.31 m/s |
| `reference` | 96/100 | 이탈 4 | 6.7 s | 0.15 m | 0.28 m/s |

학습 경과(반복 60회, 약 52–53만 스텝):

| 액터 | 검증 성공률이 95 % 이상에 처음 도달 | 저장된 정책 | 학습 시간 (8워커) |
|---|---|---|---|
| `ontology` | 20회 반복 (약 18만 스텝) | 반복 40 | 7분 0초 |
| `semantic_mlp` | 45회 반복 (약 40만 스텝) | 반복 50 | 7분 40초 |
| `mlp` | 30회 반복 (약 27만 스텝) | 반복 40 | 5분 40초 |

학습 시간은 실행 시점의 부하에 따라 달라집니다.

### 8.1 제안 모델 대 일반 PPO (`run_landing_comparison`)

제안 모델(`ontology`)과 일반 PPO 기준 모델(`mlp`: 그래프 없이 26차원 관측 → MLP → 행동)을 같은 시험 에피소드 100개씩, 정책 평균으로 비교한 결과입니다. 두 모델은 과제·보상·관측·크리틱·PPO 설정·시드가 같고 액터만 다릅니다. 학습 분포 밖 조건은 재학습 없이 평가만 합니다(`uavrl.landing.comparisonConditions`).

| 조건 | 학습 분포와 다른 점 | 제안 (95 % 구간) | 기준 (95 % 구간) | 한쪽만 착륙: 제안 / 기준 | McNemar p |
|---|---|---|---|---|---|
| `nominal` | 없음 (학습 분포) | 100 % (96–100) | 100 % (96–100) | 0 / 0 | 1 |
| `fast_platform` | 플랫폼 1.0–1.8 m/s (학습 0–1.0), 흔들림 0.4–0.8 m (학습 0–0.4) | 81 % (72–87) | 67 % (57–75) | 20 / 6 | 0.009 |
| `long_outage` | 모든 에피소드에서 접근 중 1–2 s 영상 단절 (학습: 25 %, 0.2–0.8 s) | 92 % (85–96) | 38 % (29–48) | 55 / 1 | 2×10⁻¹⁵ |
| `noisy_vision` | PnP 잡음 3배, 이상치 5 %, PnP 실패 10 %, 프레임 손실 10 % | 97 % (92–99) | 99 % (95–100) | 0 / 2 | 0.5 |
| `strong_wind` | 평균풍 2.7 m/s, 난류 0.7 (학습 0.9 m/s, 0.28) | 94 % (88–97) | 95 % (89–98) | 5 / 6 | 1 |
| `combined` | 위 네 가지 동시 | 19 % (13–28) | 2 % (1–7) | 18 / 1 | 8×10⁻⁵ |

| 항목 | 제안 (`ontology`) | 기준 (`mlp`) |
|---|---|---|
| 액터 파라미터 수 | 4,329 | 4,736 |
| 검증 성공률 95 % 첫 도달 | 약 18만 스텝 | 약 27만 스텝 |
| 결정 1회 계산 시간 | 약 0.19 ms | 약 0.01–0.02 ms |
| 분포 밖 5개 조건 합계 (500 에피소드) | 76.6 % | 60.2 % |

- 학습 분포 안에서는 차이가 없습니다(둘 다 100/100). 둘 다 착륙한 에피소드에서 평균 착륙 시간은 5.5 s 대 5.6 s, 접지 오프셋은 0.11 m 대 0.14 m입니다.
- 분포 밖에서는 긴 영상 단절에서 제안 모델이 크게 높고 빠른 플랫폼에서도 높습니다(같은 에피소드 짝 비교). 영상 잡음과 강풍에서는 차이가 없습니다. 네 가지를 한꺼번에 주면 둘 다 대부분 실패합니다.
- 기준 모델의 실패는 주로 불안전 접촉과 패드 밖 접지입니다(빠른 플랫폼: 26건, 7건 / 긴 단절: 45건, 17건). 제안 모델은 같은 조건에서 각각 11건·8건, 1건·7건입니다.
- 영상이 끊긴 동안(긴 단절 100 에피소드) 수직 가속 명령의 평균은 제안 모델이 +0.04 m/s²(영상이 있을 때 −0.34), 기준 모델이 −0.67 m/s²(영상이 있을 때 −0.28)입니다. 제안 모델은 영상이 없으면 하강 명령을 거두고, 기준 모델은 더 강하게 하강합니다. 게이트가 없는 지금 구조에서도 이 행동이 학습됐습니다.
- **각 액터는 한 번(시드 1개)만 학습했습니다.** 위 차이는 학습된 이 두 모델 사이의 차이이고, p 값은 시험 에피소드 표본에 대한 것이어서 학습 시드에 따른 변동을 담지 않습니다. "구조가 일반화를 높인다"는 주장에는 여러 시드의 학습이 필요합니다.
- 참고로 같은 조건에서 같은 파생 특징을 받는 `semantic_mlp`는 99 / 75 / 62 / 99 / 96 / 6 %, 사람이 쓴 기준 제어기는 96 / 46 / 95 / 97 / 79 / 25 %였습니다. 긴 단절에서는 학습하지 않은 기준 제어기(95 %)가 제안 모델보다 높습니다.
- 기준 모델을 바꾸려면 `cfg.landing.comparison.baseline`을 `"semantic_mlp"`로 두고 `train_landing_baseline`, `run_landing_comparison`을 실행합니다.

**저장된 정책과 마지막 반복의 정책.** 위 표는 저장된 정책(검증 점수가 가장 높은 반복)끼리의 비교이고, 두 모델 모두 반복 40이 저장됐습니다. 검증 성공률은 반복 20–30부터 계속 100 %여서 어느 반복이 저장되는지는 검증 보상의 0.1 안팎 차이로 정해지는데, 분포 밖 성능은 반복에 따라 크게 달라집니다. 같은 시험 에피소드에서 마지막 반복(60)의 정책을 따로 평가하면 다음과 같습니다(`finalPolicy`, 모델 파일에 함께 저장됨).

| 조건 | 제안: 반복 40 (저장) | 제안: 반복 60 | 기준: 반복 40 (저장) | 기준: 반복 60 |
|---|---|---|---|---|
| `nominal` | 100 % | 100 % | 100 % | 100 % |
| `fast_platform` | 81 % | 91 % | 67 % | 67 % |
| `long_outage` | 92 % | 92 % | 38 % | 63 % |
| `noisy_vision` | 97 % | 99 % | 99 % | 99 % |
| `strong_wind` | 94 % | 98 % | 95 % | 98 % |
| `combined` | 19 % | 20 % | 2 % | 4 % |
| 분포 밖 합계 | 76.6 % | 80.0 % | 60.2 % | 66.2 % |

같은 학습량(반복 60)끼리 보면 빠른 플랫폼 91 대 67, 긴 단절 92 대 63입니다. 저장본끼리의 긴 단절 차이(92 대 38) 가운데 상당 부분은 기준 모델의 체크포인트 선택에서 온 것입니다.

### 8.2 이전 구조(게이트와 고정 행동 결합)와의 차이

2026-12-01 오전까지의 온톨로지 액터는 행동을 `μ_x = q_x+ − q_x−`, `μ_z = hold − E·q_descend`(`E`는 DescentSuitability에서 나오는 sigmoid 게이트)로 결합했습니다. 그 구조로 학습한 정책에서 게이트 `E`는 0.47–0.60으로 거의 상수였고 하강 조절은 다른 성분이 했습니다. 지금 구조는 게이트, 부호를 고정한 결합, 출력 헤드를 모두 없앴습니다.

| 항목 | 이전 구조 (반복 60) | 현재 구조 (반복 60) |
|---|---|---|
| 액터 파라미터 수 | 4,676 | 4,329 |
| 검증 성공률 95 % 첫 도달 | 15회 반복 (약 14만 스텝) | 20회 반복 (약 18만 스텝) |
| 학습 분포 안 | 100 % | 100 % |
| `fast_platform` / `long_outage` | 93 % / 90 % | 91 % / 92 % |
| `noisy_vision` / `strong_wind` / `combined` | 98 % / 99 % / 23 % | 99 % / 98 % / 20 % |
| 분포 밖 합계 | 80.6 % | 80.0 % |

구조를 줄여도 성능이 떨어지지 않았고, 검증 기준 도달은 검증 한 번(5회 반복)만큼 늦었습니다. 두 구조 모두 시드 1개의 결과입니다. 이전 구조의 모델·결과·코드는 `archive/2026-12-01_gated_policy/`에 보관했습니다.

해석할 때 주의할 점:

- 세 액터 모두 과제를 학습했습니다. 온톨로지 액터가 검증 기준에 가장 먼저 도달했지만 시드가 하나뿐이라, 구조 덕분인지 초기값의 우연인지 구분할 수 없습니다.
- 온톨로지 액터는 작은 MLP 61개를 차례로 계산하므로 결정 1회가 일반 MLP보다 열 배 이상 무겁고, 같은 스텝 수에서 학습 시간이 약 1.2–1.6배입니다.
- 저장된 온톨로지 정책(반복 40, σ ≈ 0.37)을 행동 잡음을 넣은 채 비행시키면 시험 에피소드 성공률은 74 %입니다. 학습 중 표본 행동의 성공률은 반복 40에서 80 %, 반복 60에서 88 %였습니다.
- 기준 제어기의 실패 4건은 모두 추적을 놓친 뒤 다시 찾지 못해 과제 영역을 벗어난 경우입니다.

## 9. 검증 범위와 설계 선택

**스모크 테스트가 확인하는 것** (`run_landing_smoke_test`)

- `β_x, β_y, ψ` ↔ 회전행렬 왕복, 변화율이 Euler 운동학의 유한차분과 일치.
- 그래프 안의 투영 연산이 핀홀 투영과 일치하고, 영상 변화율이 운동의 유한차분과 일치.
- 관측 26개가 유한하고 [−1, 1] 안에 있음. `v_u − v_r`가 추적 필터의 패드 속도와 같음.
- 영상 단절 중 `τ_img`, `τ_accept`가 커지고, 예측이 수용 시각을 갱신하지 않으며, 단절 후 회복됨.
- 마커가 시야 밖이면 `NO_MARKER`가 되고 2 s 뒤 `b_track`이 꺼짐.
- 노드 19개, 관계 42개(유형별 6/4/10/8/6/5/3), DAG, MLP 입력 폭.
- 액터가 노드 MLP와 관계 MLP(와 logσ)만으로 이루어지고, 행동 평균이 제어 노드 `L_x`, `L_y`, `D`의 출력과 같음. 제어 노드에서 나가는 관계가 없고, 나머지 노드는 모두 관계로 이어짐.
- Y평면 위치 입력을 바꿔도 `μ_x`가 변하지 않고 `μ_y`, `μ_z`는 변함(허용된 경로로만 정보 전달). X·Y 입력을 바꾸면 `μ_x`와 `μ_y`가 서로 바뀜.
- PPO 정책 손실의 기울기가 모든 노드·관계 MLP에 도달.
- 접지 판정(성공, 허용치 네 가지 각각의 초과, 옆면 진입, 지면, 이탈)과 진행 보상의 깔때기.
- 기준 제어기가 착륙하고, 학습 전 정책으로도 에피소드가 정상 종료.

**설계 문서에 없어서 이 구현에서 정한 것** (바꾸려면 `cfg.landing` 또는 해당 함수)

- 노드·관계 MLP의 활성 함수(은닉 tanh, 출력 선형)와 초기화(초기 정책 평균이 호버).
- X·Y 공유를 위한 투영 특징의 축 순서, 접촉 고정 특징 2개의 정의.
- 추적 필터가 패드의 ENU 상태를 추정하고 상대 상태를 항법해와의 차로 내는 구성.
- 정규화 척도, 카메라 검출·PnP 오차 모델의 수치, 접지 허용치, 시나리오 분포, 보상 함수 전체.

**하지 않은 것**

- Isaac Sim, PX4, ROS 2와 연결하지 않았습니다. 메시지 필드와 좌표 규약만 맞췄습니다.
- 영상 렌더링과 실제 ArUco 검출이 없습니다. 검출·PnP는 기하·통계 모델입니다.
- 이 시뮬레이터의 항법은 거의 항상 유효합니다. `b_nav`와 `SYNC_INVALID`가 정책에 주는 영향은 사실상 시험되지 않았습니다.
- 학습 시드는 하나입니다. 액터 간 차이의 통계적 유의성은 평가하지 않았습니다.
- 학습 분포 밖 평가는 8.1절의 다섯 조건뿐이며 학습 시드가 하나입니다. 여러 시드 학습, 관계 섞기 대조군, 규칙 위반율·모듈 특화·민감도 분석은 구현하지 않았습니다.
- 노드에 붙인 이름대로 각 MLP가 그 의미를 학습했다는 보장은 없습니다. 구조가 보장하는 것은 정보 경로뿐입니다.

## 10. 착륙 파이프라인 설정

`+uavrl/+landing/defaultConfig.m` (`cfg.landing`으로 들어갑니다)

- `cfg.landing.policy.actor`: `"ontology"`(기본), `"semantic_mlp"`, `"mlp"`.
- `cfg.landing.policy.sharePlanes`: X·Y 평면 모듈의 파라미터 공유.
- `cfg.landing.policy.featureDim`, `primitiveHidden`, `situationHidden`, `edgeHidden`: MLP 폭.
- `cfg.landing.scenario.*`: 초기 고도·오프셋, 플랫폼 속도·흔들림, 영상 단절, 시간 제한.
- `cfg.landing.camera.*`, `cfg.landing.tracker.*`, `cfg.landing.nav.*`: 카메라·검출 모델, 추적 필터, 항법 유효 조건.
- `cfg.landing.contact.*`, `cfg.landing.pad.*`: 접지 허용치와 패드 치수.
- `cfg.landing.obs.*`: 정규화 척도.
- `cfg.landing.reward.*`, `cfg.landing.ppo.*`: 보상 가중치와 PPO 설정.
- `cfg.landing.ppo.parallel` (`"auto"`, `"threads"`, `"processes"`, `"off"`), `workers`(풀 크기 상한), `minFreeMemoryGB`(이보다 여유 메모리가 적으면 풀 없이 직렬 수집).
- `cfg.landing.comparison.baseline` (기본 `"mlp"`), `episodes` (조건당 100): 비교 대상 액터와 시험 에피소드 수. 조건 정의는 `+uavrl/+landing/comparisonConditions.m`.
- `cfg.landing.scenario.outageStart`: 영상 단절이 시작될 수 있는 시간 범위(정책 시작 후 초).

저장된 정책은 학습 때의 관측·카메라·접지·정책망 설정과 함께 저장되며, 불러올 때 현재 설정과 다르면 경고합니다.

## 11. 시뮬레이터 공통 사항

착륙 파이프라인과 라우터 파이프라인이 함께 쓰는 부분입니다.

### 11.1 좌표계 및 동역학

기본 시뮬레이터는 ENU 좌표계를 사용합니다.

- x: East
- y: North
- z: Up
- 중력: `[0; 0; -9.80665] m/s^2`
- 기체 상태: 위치, 속도, ZYX Euler 자세, body angular rate, rotor thrust
- 내부 제어기: 가속도 명령 → desired attitude/thrust → attitude PD → rotor thrust allocation
- 로터 추력 배분은 총추력과 roll/pitch 토크를 우선하고, yaw 토크는 남은 로터 여유분 안에서만 사용합니다.

이 모델은 연구용 6-DOF rigid-body 근사 모델입니다. 특정 기체의 실기체 수준 재현을 위해서는 실제 질량, 관성모멘트, 모터 추력계수, 토크계수, 모터 응답, 공력계수, 배터리 전압별 추력 맵을 식별해 설정값을 교체해야 합니다.

### 11.2 센서 모델 범위

| 센서 | 구현 |
|---|---|
| IMU | 100 Hz, 가속도/자이로 백색잡음, bias random walk, 포화 |
| GNSS/GPS | 저속 업데이트, 건물 밀집도 기반 품질 저하, multipath bias, dropout |
| Barometer | 고도 잡음 및 drift |
| Magnetometer | yaw 측정, bias 및 도심 간섭 |
| Camera | FOV, 거리, 조도·안개·강우 기반 품질, 표적/도로 특징 및 VIO 대리 관측 모델 |
| LiDAR | 3D 장애물 AABB ray casting, range noise, dropout, point cloud 및 LIO 대리 관측 모델 |
| UWB | 근거리 상대 거리 측정 대리 모델 |
| Wind | 평균풍 + 저주파 gust + Ornstein-Uhlenbeck 형태 난류 근사 |

중요: 기본 Camera 모델은 실제 RGB 영상이나 딥러닝 검출기를 렌더링하지 않고, 시야·가시성·특징 품질 및 drift/noise가 포함된 VIO 대리 관측을 생성하는 기하학적·통계적 모델입니다. 기본 LiDAR도 직접 ray casting하는 연구용 모델입니다. Unreal Engine의 실제 렌더링 기반 카메라/라이다 데이터를 대체하지 않습니다. 착륙 파이프라인의 하향 마커 카메라(3.5절)는 이 표의 Camera와 별개의 모델입니다.

### 11.3 Unreal Engine / 실제 센서 유사성

MATLAB만으로 실행하는 기본 경로는 결정론적 3D 동역학 및 통계적 센서 모델입니다. photorealistic camera, semantic segmentation, Unreal LiDAR를 사용하려면 Simulink 3D Animation과 UAV Toolbox의 Unreal Engine co-simulation을 별도로 연결해야 합니다.

`unreal/README_UNREAL.md`에 R2025b 기준 연결 절차를 정리했습니다. MathWorks의 UAV Package Delivery 및 Safe Landing 예제를 출발점으로 사용하고, 본 프로젝트의 controller/router를 Simulink의 제어 서브시스템에 연결하는 구성을 권장합니다.

### 11.4 기체·센서·추정기 설정

`+uavrl/defaultConfig.m`

특히 다음 파라미터는 실기체 사양에 맞춰 교체해야 합니다.

- `cfg.vehicle.mass`
- `cfg.vehicle.J`
- `cfg.vehicle.arm`
- `cfg.vehicle.kYaw`
- `cfg.vehicle.maxRotorThrust`
- `cfg.vehicle.motorTau`
- `cfg.sensor.*`
- `cfg.env.weather.*`

추정기 설정:

- `cfg.estimator.attitudeAlpha` (기본 0.998): 상보 필터의 샘플당 자이로 가중치. 100 Hz 기준 수평 보정 시정수 약 5 s.
- `cfg.estimator.levelGate` (기본 0.25 m/s²): `| |비력| − g |`가 이 값을 넘는 기동 구간에서는 가속도계 수평 보정을 건너뜁니다. 멀티로터는 기울어져도 비력이 거의 기체 z축을 향하므로, 가속 중에는 가속도계로 roll/pitch를 관측할 수 없기 때문입니다.

현재 기본값은 일반적인 소형 쿼드로터를 가정한 초기값이지, 특정 기체의 데이터시트 기반 파라미터가 아닙니다.

## 12. 보조 파이프라인: R-GAT 다중 정책 라우터

리팩토링 이전의 주 파이프라인입니다. 코드와 스크립트는 그대로 동작하며, 전체 실행 명령만 `run_all_router`로 바뀌었습니다. 구성 요소는 다음과 같습니다.

1. 도시·도로·장애물·점검 지점·이동 착륙 플랫폼이 포함된 3D 운용 환경과 "점검 후 착륙" 임무
2. 운용 환경·센서·기체·임무·정책 노드로 구성된 온톨로지
3. 관계 유형별 메시지 전달을 수행하는 R-GAT
4. 착륙·순항·도로 추종·장애물 회피·탐사·호버링 정책 라이브러리
5. 개별 정책 PPO 학습 및 R-GAT 기반 상위 정책 선택 PPO 학습
6. 정책 점수의 Jacobian 및 공분산 전파 기반 선택 불확실성 분석
7. UAV Toolbox 3D 시나리오 시각화 및 Unreal Engine 연동 가이드

착륙 파이프라인과의 차이: 라우터는 그래프 위에서 특징을 갱신(R-GAT 메시지 전달, attention)해 여섯 정책 중 하나를 고르고, 착륙 파이프라인은 그래프 자체가 연속 제어 정책의 함수 구조입니다.

현재 상태: 기본 설정으로 학습한 라우터는 학습되지 않습니다. 2026-11-30 실행(이전 임무, 기준 제어기, 120 에피소드)에서 학습 중 성공이 0회였고, 학습된 라우터는 모든 상태에서 같은 확률을 내 항상 `cruise`를 골랐습니다. 가치 손실이 공유 R-GAT 층을 포화시키는 것이 원인으로 보이며, 학습 루프는 아직 고치지 않았습니다.

### 12.1 실행 순서

```matlab
run_all_router
```

툴박스 확인 → 스모크 테스트 → (개별 정책 학습) → R-GAT 라우터 학습 → 단일 정책 기준선 → Monte Carlo 평가 → 데모 → UAV Toolbox 장면 재생을 순서대로 실행합니다. 기본 설정(`cfg.learning.skillSource = "baseline"`)에서는 PPO 정책을 쓰지 않으므로 개별 정책 학습을 건너뛰며, 최대 약 1시간 30분이 걸립니다. `"ppo"`로 바꾸면 개별 정책 학습까지 포함합니다. 기존 `models/routerRgat.mat`(과 `"ppo"`일 때 `skillAgents.mat`)은 덮어씁니다. 각 스크립트가 Command Window를 지우므로 전체 출력은 `results/run_all_router_log.txt`에도 기록됩니다. 아래 A~H는 같은 단계를 하나씩 실행하는 방법입니다.

#### A. 기본 시뮬레이션 (학습 모델 없이 실행)

```matlab
run_demo
```

기본 실행은 rule-based router와 안전한 기준 제어기를 사용합니다. 따라서 별도 학습 모델이 없어도 환경, 센서, EKF, 정책 전환, 3D 시각화를 확인할 수 있습니다.

#### B. 설치 툴박스 확인

```matlab
check_toolboxes
```

#### C. 개별 PPO 정책 학습

```matlab
train_skill_agents
```

Reinforcement Learning Toolbox가 필요합니다. 기본 설정은 개발 확인용으로 제한된 episode 수를 사용합니다. 논문 실험에서는 `+uavrl/defaultConfig.m`의 `cfg.training.skillEpisodes`, `cfg.training.stepsPerEpisode`를 충분히 늘리고 여러 seed로 학습해야 합니다.

학습된 PPO 정책은 `cfg.learning.skillSource = "ppo"`일 때만 라우터 학습과 임무 실행에 쓰입니다. 기본값은 `"baseline"`(기준 제어기)입니다. 기본 학습량(정책당 80 episode)으로는 PPO 정책이 비행을 학습하지 못해, 자체 학습 환경 평가에서 대부분 충돌·추락으로 끝났습니다.

#### D. R-GAT 상위 정책 학습

하위 정책은 고정한 채 라우터만 학습합니다. `cfg.learning.skillSource`가 `"baseline"`(기본)이면 기준 제어기 위에서 학습하므로 C 단계가 필요 없고, `"ppo"`이면 `models/skillAgents.mat`이 있어야 합니다.

```matlab
train_router_rgat
```

Deep Learning Toolbox가 필요합니다. R-GAT는 모델 함수와 `dlgradient`/`adamupdate` 기반 사용자 지정 PPO 학습 루프로 구현했습니다. 상위 정책의 PPO 목적함수는 정책 선택 로그확률과 상위 Advantage를 사용합니다. 선택된 하위 정책의 제어 행동 로그확률은 별도로 결합 가능하도록 설계되어 있지만, 현재 기본 구현은 상위 Router PPO를 먼저 학습하는 단계적 구성입니다.

#### E. 학습 모델을 이용한 통합 시뮬레이션

```matlab
run_demo
```

`models/routerRgat.mat`이 있으면 자동으로 로드합니다. `models/skillAgents.mat`은 `cfg.learning.skillSource = "ppo"`일 때만 로드하고, 기본값 `"baseline"`에서는 파일이 있어도 기준 제어기를 씁니다. 라우터는 학습 때와 같은 하위 정책, 같은 임무에서 평가해야 하므로, 라우터가 학습된 하위 정책 설정이나 임무(`cfg.mission.name`)가 현재와 다르면 경고를 출력합니다. 임무를 바꾸기 전에 학습한 라우터는 다시 학습해야 합니다.

#### F. Monte Carlo 평가

```matlab
run_monte_carlo
```

#### G. UAV Toolbox 3D 시나리오 표시

기본 시뮬레이션을 먼저 실행한 뒤:

```matlab
run_uav_toolbox_scene
```

UAV Toolbox가 필요합니다. 이 기능은 `uavScenario`의 cuboid/mesh 기반 3D 환경에 궤적을 재생하고 GPS/LiDAR 센서 모델을 연결하는 보조 검증 경로입니다.

#### H. 단일 정책 기준선

```matlab
run_single_skill_baselines
```

rule-based router와 "정책 하나만 계속 선택"하는 경우 6가지를 seed 10개씩 비행해 성공·충돌·시간 초과 횟수를 표로 출력하고 `results/single_skill_baselines.csv`에 저장합니다. 임무가 정책 전환 없이는 풀리지 않는지 확인하는 용도입니다. 정책 하나만 쓰는 실행은 `cfg.router.fixedPolicy`(1~6)로도 직접 지정할 수 있습니다.

### 12.2 임무

임무는 **점검 지점 3곳을 모두 방문한 뒤 이동 착륙 패드에 착륙**하는 것입니다.

- 점검 지점은 `+uavrl/createWorld.m`의 `world.frontiers`에 있습니다(도로 협곡 남쪽, 남쪽 건물 틈 입구, 북쪽 건물 틈 입구). 기체의 실제 위치가 지점에서 `cfg.mission.inspectRadius`(기본 1.5 m) 안에 들어오면 점검한 것으로 처리하며, 방문 순서는 자유입니다.
- 착륙 성공은 모든 지점을 점검한 뒤에만 인정합니다. 그 전에 패드에 내려앉아도 임무는 끝나지 않으며, 다시 이륙해 점검을 마칠 수 있습니다.
- `explore` 정책은 아직 점검하지 않은 첫 지점으로 비행하고, `landing` 정책은 패드로 비행해 착륙합니다. 점검 지점을 목표로 삼는 정책은 `explore`뿐이고 착륙하는 정책은 `landing`뿐이므로, 어떤 정책도 혼자서는 임무를 끝낼 수 없습니다.
- 라우터 보상의 진행 항은 남은 임무 경로 길이(기체 → 남은 점검 지점 → 패드)의 감소량이고, 지점 하나를 점검할 때마다 `cfg.mission.inspectBonus`(기본 15)를 더합니다.
- 라우터 입력에서는 Mission 노드가 점검 진행률과 현재 목표(다음 점검 지점, 점검이 끝나면 패드)까지의 거리를 담고, `explore`·`landing` 정책 노드의 임무 적합도가 점검 진행 상황을 반영합니다.
- rule-based router는 "점검 지점이 남았으면 `explore`, 다 끝났으면 패드 근처에서 `landing`, 멀면 `cruise`, 장애물이 `cfg.router.ruleAvoidDistance`(기본 1.2 m)보다 가까우면 `obstacleAvoid`"로 동작합니다.
- 하위 정책 관측은 24차원(상태/상대 위치/센서 품질/공분산/센서 age 특징), 상위 정책 행동은 정책 인덱스 1~6입니다.

기준 제어기, seed 10개 기준 결과입니다(`run_single_skill_baselines`).

| 라우터 | 성공 | 평균 점검 수 | 결과 |
|---|---|---|---|
| rule-based router | 10/10 | 3.0 | 평균 13.8 s에 착륙 |
| always cruise | 0/10 | 0 | 시간 초과 |
| always roadFollow | 0/10 | 0 | 시간 초과 |
| always obstacleAvoid | 0/10 | 0.9 | 시간 초과 |
| always explore | 0/10 | 3.0 | 점검만 끝내고 시간 초과 |
| always landing | 0/10 | 0 | 패드에 내려앉은 채 시간 초과 |
| always hover | 0/10 | 0 | 시간 초과 |

이전 임무는 "패드까지 비행해 착륙"뿐이어서 `landing` 정책 하나만 계속 선택해도 10회 모두 성공했고, 라우터의 선택이 결과에 영향을 주지 않았습니다. 현재 임무에서 반드시 필요한 정책은 `explore`와 `landing` 두 가지이며, `cruise`와 `obstacleAvoid`는 rule-based router가 보조로 쓰고, `roadFollow`와 `hover`는 쓰지 않습니다.

### 12.3 라우터 파이프라인 설정

`+uavrl/defaultConfig.m`

- `cfg.learning.skillSource` (기본 `"baseline"`): 라우터 아래에서 쓰는 하위 정책. `"baseline"`은 기준 제어기, `"ppo"`는 `models/skillAgents.mat`의 PPO 정책. 라우터 학습과 평가에 같은 값을 써야 합니다.
- `cfg.sim.maxTouchdownSpeed` (기본 1.0 m/s): 지면 접촉 시 침하 속도가 이 값을 넘으면 `ground_impact`로 종료합니다.
- `cfg.mission.inspectRadius` (기본 1.5 m), `cfg.mission.inspectBonus` (기본 15): 점검 판정 반경과 점검 1회당 라우터 보상. 점검 지점 좌표는 `+uavrl/createWorld.m`의 `world.frontiers`입니다.
- `cfg.mission.name`: 임무 이름. 학습한 라우터와 함께 저장되어, 다른 임무에서 학습한 라우터를 로드하면 경고합니다.
- `cfg.router.fixedPolicy` (기본 0): 1~6이면 라우팅 없이 해당 정책만 선택합니다(단일 정책 기준선).
- `cfg.router.ruleAvoidDistance` (기본 1.2 m): rule-based router가 `obstacleAvoid`로 전환하는 장애물 거리.

### 12.4 연구적으로 중요한 구현 구분

- 온톨로지 adjacency `A_r`는 사전에 정의한 관계 구조입니다. 트리플은 7개 관계 40개이며, `cfg.router.inverseRelations = true`(기본)이면 각 관계의 역관계 `<관계>_inv`(전치 adjacency, 별도 가중치)를 추가해 메시지가 반대 방향으로도 흐릅니다. 트리플 자체는 바뀌지 않습니다. 역관계가 없으면 가치 함수가 읽는 UAV 노드와 `Policy_Hover` 노드로 들어오는 간선이 없습니다.
- R-GAT의 관계별 변환 가중치와 attention 계수는 학습 대상입니다.
- attention 정규화 범위는 `cfg.router.attentionScope`로 정합니다. `"across"`(기본)는 노드로 들어오는 모든 관계의 간선을 한 번의 softmax로 정규화합니다(ARGAT). `"within"`은 관계별로 따로 softmax를 합니다(WIRGAT). 이 온톨로지는 관계당 이웃이 대부분 하나라서 `"within"`에서는 계수가 거의 전부 1로 고정되어 학습되지 않습니다.
- 가치 함수 readout은 `cfg.router.valueReadout`로 정합니다. `"global"`(기본)은 UAV 노드 임베딩에 전체 노드 평균 임베딩 항을 더해 19개 노드를 모두 반영합니다. `"uav"`는 UAV 노드만 읽으며, 2층 구조에서는 UAV의 2홉 이웃까지만 보입니다(Mission, `Policy_Hover` 제외).
- 원래 구현은 `attentionScope="within"`, `inverseRelations=false`, `valueReadout="uav"`에 해당하며, 이 설정에서 순전파 계산은 원래 코드와 동일합니다. 그래프는 이후 추가한 `UAV hasSensor UWB` 트리플 하나만 다릅니다. 설정을 바꾸면 파라미터 구성이 달라지므로 라우터를 다시 학습해야 합니다.
- 일반 R-GAT만으로 온톨로지 간선 자체가 자동 생성·삭제되는 것은 아닙니다.
- 정책 점수 공분산 `P_q ≈ J P_x J'`는 1차 선형화 근사입니다.
- 정책 순위 신뢰도는 정책 점수의 순위 불확실성이며, 실제 임무 성공확률 또는 안전 보장과 동일하지 않습니다.
- 하위 정책은 `cfg.learning.skillSource`로 정합니다. 기본값 `"baseline"`은 rule-based 기준 제어기이고, `"ppo"`일 때만 학습된 PPO 정책을 사용합니다(모델 파일이 없으면 기준 제어기로 대체). 라우터 구조 비교는 동일한 하위 정책 위에서 해야 하므로 기준 제어기를 기본으로 둡니다.
- 임무 종료 사유는 `landing_success`, `collision`, `ground_impact`, `low_battery`, `time_limit` 중 하나입니다. 실패 조건을 먼저 판정하므로, 지면에 `cfg.sim.maxTouchdownSpeed`보다 빠르게 닿은 경우는 착륙 성공으로 집계되지 않습니다. 착륙 성공은 점검 지점을 모두 점검한 상태에서 패드 수평 0.55 m, 수직 0.30 m 이내, 패드 대비 상대속도 0.45 m/s 미만일 때입니다.

### 12.5 권장 논문 실험

1. MLP Router
2. Sparse MLP Router
3. GAT Router
4. 관계 교란 R-GAT
5. Ontology–R-GAT
6. Ontology–R-GAT + covariance-based confidence gate

동일한 저수준 정책, 동일한 시나리오 seed, 동일한 관측 잡음 조건에서 비교해야 온톨로지 관계 구조의 독립적인 효과를 평가할 수 있습니다.
