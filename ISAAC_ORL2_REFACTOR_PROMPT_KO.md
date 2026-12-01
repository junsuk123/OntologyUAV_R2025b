# 작업 지시: ORL 액터를 "온톨로지 그래프 + 국소 MLP"(orl/2)로 추가하고 Isaac Sim–PX4에서 비행해 볼 수 있게 하기

대상 저장소: `https://github.com/junsuk123/ONTOLOGY-STRUCTURED-REINFORCEMENT-LEARNING-ISAAC-REVISION` (작업은 이 저장소의 로컬 체크아웃에서 한다).

## 0. 먼저 할 일

1. 체크아웃에만 있는 지침을 먼저 읽는다: 저장소 루트의 `AGENTS.md`/`CLAUDE.md`(git에 없고 로컬에만 있다), `provenance/SOURCE_MANIFEST.md`, `Ontology_RGAT_UAV_RL_ISAAC_PX4/README.md`. 그 지침이 이 문서보다 엄격하면 그쪽을 따르고, 서로 충돌하면 작업을 멈추고 사용자에게 묻는다.
2. 아래 "3. 저장소에서 확인한 사실"은 공개 저장소의 커밋 `e490d26`에서 읽은 것이다. 로컬 코드가 다르면 코드가 맞다. 다른 점은 최종 보고에 적는다.
3. 코드를 고치기 전에 `cd Ontology_RGAT_UAV_RL_ISAAC_PX4 && python3 -m pytest -q tests`를 돌려 지금 상태의 통과·건너뜀 수를 기록해 둔다(분석 계획 파일이 없으면 일부 테스트는 건너뛴다).

## 1. 배경과 목표

이 저장소의 ORL(`orl/1`)은 착륙 온톨로지(노드 19개, 관계 42개)를 PPO 액터의 계산 구조로 쓴다. 다만 `orl/1`에는 온톨로지 그래프 말고도 여러 장치가 함께 들어 있다: 관계 그래프 어텐션(공유 층 하나를 3번 적용), 결정 노드의 학습되는 초기 상태, 거울 평균, 별도의 판독 헤드, 하강 게이트 `hold(Z) + sigmoid(gate(E))·descend(Z)`.

저자가 원하는 것은 이 장치들을 걷어낸 순수한 형태다. 저자의 표현으로는 "정책을 구성하는 온톨로지 지식그래프의 노드 사이에 온톨로지 기반 국소 MLP 신경망을 배치하는 것"이 알고리즘의 핵심이고, 게이트 같은 것은 없는 편이 좋다. 사람이 정하는 것은 그래프(어떤 개념이 어떤 개념에 영향을 주는가)뿐이고, 그 안의 비선형 계산은 전부 작은 MLP가 맡는다.

이 구조는 MATLAB 시제품(다른 시뮬레이터, 다른 관측)에서 먼저 시험했다. 게이트·행동 결합 규칙·헤드를 뺀 구조도 학습이 됐고(검증 성공률 100 %), 학습 시드가 하나뿐이라 그 이상은 말할 수 없다. 이 문서의 목적은 같은 구조를 이 저장소에서 학습하고 Isaac Sim–PX4 폐루프로 비행해 볼 수 있게 만드는 것이다.

**목표 산출물**

1. 새 ORL 버전 `orl/2`: 아래 2절의 액터. `orl/1`과 나란히 존재하고, 계획 파일의 `proposed: orl/2`로 선택된다.
2. `orl/2`의 구조적 성질을 확인하는 테스트.
3. `orl/2`와 비교 정책(MLP PPO = `raw_ppo`)을 같은 조건으로 학습하고 Isaac Sim–PX4에서 비행하는 **탐색용** 실행 경로. 제출된 연구(v1)의 등록·결과·체크포인트와 섞이지 않아야 한다.

이번 작업은 탐색이다. 논문 본문·그림·결과 표는 고치지 않는다.

## 2. 새 액터 정의 (`orl/2`)

입력은 지금과 같은 의미 특징 `phi44`이고(`actor_input = "flat44"`), 원 관측을 액터로 바로 넣는 경로는 없다. 노드와 관계 간선은 `orl/1`과 같다(노드 19개, 관계 간선 42개). 자기 루프는 쓰지 않는다.

```text
위상 순서(입력 개념 → 상황 개념 → DescentEligibility → 결정 노드)로 한 번만 계산한다.

관계 i→j 의 메시지   m_ij = g_ij(h_i)                  관계 MLP
노드 j 의 값         h_j  = f_j([x_j ; m_ij ...])      노드 MLP

x_j      : 노드 j 에 배정된 phi44 슬롯(없으면 생략). 평면 노드는 PLANE_ROLES 의 부호 정렬을 그대로 적용.
[ ; ]    : 이어 붙이기. 순서는 선언된 간선 순서로 고정하고 두 평면에서 같아야 한다.
모든 MLP : Linear – tanh – Linear (은닉층 하나).

행동 평균(잠재, tanh 이전):
  mu_x = h[LateralDecision_x]      (출력 폭 1)
  mu_y = h[LateralDecision_y]      (출력 폭 1)
  mu_z = h[VerticalDecision]       (출력 폭 1)
그 밖의 노드는 출력 폭 d 의 특징 벡터를 낸다.
```

노드별 입력(슬롯 수는 `orl.input_dimensions()`, 들어오는 관계는 `orl._edges()`에서 읽은 값이다. 구현 전에 코드로 다시 확인한다):

| 개념 | 자기 슬롯 | 들어오는 관계 | 입력 폭 (d = 4) | 출력 폭 |
|---|---:|---|---:|---:|
| ObservationQuality | 5 | – | 5 | d |
| VerticalState | 8 | – | 8 | d |
| HeadingState | 3 | – | 3 | d |
| RelativeGeometry (평면별) | 1 | – | 1 | d |
| MotionState (평면별) | 3 | – | 3 | d |
| AttitudeState (평면별) | 2 | – | 2 | d |
| ApproachSituation (평면별) | 2 | Quality, Geometry, Motion | 2 + 3d = 14 | d |
| ViewGeometry (평면별) | 4 | Quality, Geometry, Motion, Attitude, Vertical, Heading | 4 + 6d = 28 | d |
| ContactCondition (평면별) | 2 | Quality, Geometry, Motion, Attitude, Vertical | 2 + 5d = 22 | d |
| DescentEligibility | 0 | Contact_x, View_x, Contact_y, View_y, Quality | 5d = 20 | d |
| LateralDecision (평면별) | 0 | Approach, View, Contact | 3d = 12 | 1 |
| VerticalDecision | 0 | Vertical, Quality, Eligibility | 3d = 12 | 1 |

**파라미터 공유.** 두 수평 평면은 같은 개념의 두 인스턴스이므로 가중치를 공유한다. 노드 MLP는 개념 유형마다 하나(12묶음), 관계 MLP는 (관계 유형, 출발 개념, 도착 개념)마다 하나(23묶음)다.

**정책에 없어야 하는 것.** 아래는 `orl/2`에 넣지 않는다. 필요해 보여도 추가하지 말고 보고에 적는다.

- 하강 게이트와 `hold + sigmoid(gate)·descend` 분해. DescentEligibility는 다른 노드와 같은 개념 노드이고, 그 특징은 `informsVertical` 관계 MLP를 거쳐 VerticalDecision으로 들어갈 뿐이다.
- 관계 그래프 어텐션(점수, softmax 가중 합), 반복 적용(hops), 자기 루프.
- 결정 노드의 학습되는 초기 상태(`ORLEncoder.decision`). 결정 노드의 입력은 들어오는 메시지뿐이다.
- 결정 노드 뒤의 별도 판독 헤드. 결정 노드 MLP의 출력이 곧 행동 평균이다.
- 거울 평균(식 (9)의 Z2×Z2 평균). 그래프 밖에서 정책을 감싸는 연산이기 때문이다.
- 부호를 고정한 행동 결합, 클램프, 잔차 보정 같은 그 밖의 수작업 연산.

**그대로 두는 것.** 공통 raw21 critic(`critic_hidden` 55), 전역 `log_std`, `a = a_max ⊙ tanh(z)`와 잠재 공간 로그확률, `component_generator(seed, 이름)`으로 뽑는 초기값(전역 RNG를 읽지 않음), 결정 노드 MLP의 출력층만 `MODEL_ARCHITECTURE["actor_output_init_scale"]`배로 줄이고 편향을 0으로 두는 초기화(초기 평균이 0 근처).

**이름.** `orl/2`의 그래프에서는 관계 `gatesDescent`를 `informsDescent`로 부른다(간선 5개는 같다). 게이트가 없는 구조에서 이름이 오해를 부르기 때문이다. `orl/1`의 이름과 해시는 건드리지 않는다.

**대칭.** 평면을 서로 바꾸면 `mu_x`와 `mu_y`가 정확히 바뀌어야 한다. `mu_z`는 DescentEligibility가 두 평면의 메시지를 x, y 순서로 이어 붙여 받으므로 평면 교환에 대해 구조적으로 불변이 아니다(MATLAB 시제품과 같다). 거울 등변성도 구조로 보장하지 않는다. 둘 다 이번 기본값이며, 바꾸고 싶으면 사용자에게 묻는다.

**파라미터 예산.** 비교가 "크기가 비슷한 정책" 사이의 비교로 남도록, critic과 `log_std`를 포함한 전체 수를 `orl/1`(4,016)과 MLP PPO(4,022) 사이에 맞춘다. 출발점으로 d = 4, 관계 MLP 은닉 5, 입력 개념 노드 은닉 5, 상황·결정 노드 은닉 10을 제안한다. 내 계산으로는 액터 2,749개(관계 1,127 + 입력 개념 노드 284 + 나머지 노드 1,338), 전체 4,018개다. 이 수치는 검증되지 않았으니 테스트로 실제 수를 세고, 다르면 폭을 조정해 4,016–4,022 안에 넣은 뒤 최종 폭과 수를 보고한다. 죽은 파라미터(기울기가 닿지 않는 것)가 없어야 한다.

## 3. 저장소에서 확인한 사실

경로는 `Ontology_RGAT_UAV_RL_ISAAC_PX4/` 기준이다.

- `python/ontology_rgat/current_semantics/orl.py`: `orl/1` 전체. 역할표 `PLANE_ROLES`, `MARGINS`, `SHARED_ROLES`, 노드 `NODES`, 간선 `_edges()`, `ORLEncoder`(선형 인코더 + 어텐션 3회), `ORLReadout`(게이트 포함), `ORLActorCritic`(거울 평균), 버전 표 `ORL_VERSIONS`, `GRAPHS`, `HASHES`, `ARMS`, `version_of`, `spec_dict`. 버전이 여럿일 수 있게 표는 이미 사전 형태지만, 지금 모델 클래스는 버전과 무관하게 한 구조만 만든다.
- `orl/1`의 arm 이름은 `orl_ppo:eb68eb947a6a49a2`이고, 제출된 연구의 체크포인트와 분석 계획이 모두 이 해시에 묶여 있다. `tests/current_semantics/test_cs3d_orl.py`가 이 값과 v1 계약 해시(`graph_hash` `66e4881a316372ad…`, `algorithm_hash` `70ebb7e0833ef441…`)를 고정한다.
- `models.py`: 비교 arm의 `CurrentActorCritic`(`forward(raw21, flat44, nodes)`, `act`, `log_prob`, `value`, `optimizer_groups`, `parameter_report`), `build_model`(이름이 `orl_ppo`로 시작하면 `orl.orl_model`로 보냄), 체크포인트 저장·불러오기(arm 이름과 계약 해시에 묶임), `_linear`, `_mlp`, `component_generator`.
- `contracts.py`: `ARMS`, `ARM_ACTOR_INPUT`, `MODEL_ARCHITECTURE`, `design_parameter_counts`, `contract_manifest`. 이 값들은 `algorithm_hash`에 들어간다.
- `ppo.py`: `PPOTrainer`가 `optimizer_groups()`의 이름(`encoder`, `actor_head`, `log_std`, `critic`)으로 액터·critic 옵티마이저를 나눈다.
- `pilot.py`(`train_seed`: 로컬 플랜트 학습), `speed.py`, `budget.py`(계획 파일의 `proposed`가 ORL 버전 이름이고 `orl.ARMS[proposed]`로 arm을 얻는다. `plan_hash`에 `orl.HASHES[proposed]`가 들어간다), `backend.py`(`make_local_backend`, `make_isaac_backend`).
- `python/run_current_semantics_3d.py`: 단계 `register-speed | speed | speed-report | register-budget | budget | budget-report | register-isaac-budget | isaac-budget`. `--plan`, `--run-root`, `--dry-run` 옵션이 있다. `_isaac_budget`은 예산 계획을 `budget.DEFAULT_PATH`(v1 파일)로 고정해 읽고 `--plan`은 Isaac 계획에만 쓴다.
- 분석 계획 파일 세 개(`config/current_semantics/*_v1.yaml`)는 git에 없고 저자의 로컬에만 있다. `historical/`(제출된 연구의 계획·결과·체크포인트), `runs/`, `manuscript_revision/source/`도 git 밖의 로컬 폴더다.
- `run.sh`는 `OMP_NUM_THREADS=1`로 실행하며, 학습은 단일 스레드에서 비트 단위로 재현된다. Isaac 단계는 `--allow-isaac`가 있을 때만 자체 스택을 띄우고, 이미 떠 있는 Isaac에 붙지 않는다.
- `tools/git-hooks/pre-push`: 이 리비전 저장소로만 push를 허용한다. 제출된 원 저장소는 동결된 참조다.

## 4. 해야 할 일

### 4.1 구현

- `orl/2`를 새 ORL 버전으로 등록한다: 자체 `spec_dict`(구조를 정하는 모든 것: 역할표, 그래프, 폭, 공유 규칙, "게이트·어텐션·거울 평균 없음"), 자체 해시, arm 이름 `orl_ppo:<해시 앞 16자리>`. `orl.orl_model`/`build_model`이 arm 이름에서 버전을 알아내 맞는 구조를 만든다.
- 새 네트워크는 `orl/1`의 역할표와 노드 정의를 재사용한다(특징을 노드에 배정하는 표를 두 벌 만들지 않는다). 코드를 `orl.py`에 둘지 새 모듈로 뺄지는 읽기 쉬운 쪽으로 정한다.
- `CurrentActorCritic`의 인터페이스를 지킨다. 그래야 PPO, 학습 루프, 체크포인트, 백엔드가 그대로 동작한다. `orl/2`에는 판독 헤드가 없으므로 `optimizer_groups`/`parameter_report`/`PPOTrainer`가 빈 `actor_head` 묶음을 문제없이 다루는지 확인하고, 필요하면 `orl/1`과 비교 arm의 동작을 바꾸지 않는 범위에서 고친다.
- 분석용으로 노드별 출력을 꺼내는 메서드를 둔다(예: `node_states(flat44)`). `orl/1` 전용인 `vertical_terms`, `unaveraged`, `group_matrix`는 `orl/2`에 흉내 내지 않는다.
- 기본 버전을 조용히 바꾸지 않는다. 제출된 연구를 재현하는 코드(계획 로더, 그림 도구 등)가 `orl/2`를 집어 들지 않도록, `orl/2`는 명시적으로 선택했을 때만 쓰이게 한다.

### 4.2 테스트

`tests/current_semantics/`에 추가하고, 기존 테스트 중 `orl.ORL_VERSIONS` 전체에 매개변수화된 것은 버전별로 성질이 갈리므로 정리한다(거울 등변성·게이트·`vertical_terms`·4,016 예산은 `orl/1` 전용). `orl/1`에 대한 단언은 약하게 만들지 않는다.

`orl/2`에 대해 확인할 것:

- 학습 파라미터가 노드 MLP, 관계 MLP, `log_std`, critic뿐이다. 노드 묶음 12개, 관계 묶음 23개.
- 행동 평균이 세 결정 노드의 출력과 정확히 같다.
- 국소성: y 평면의 입력을 바꿔도 `mu_x`는 변하지 않고 `mu_y`, `mu_z`는 변한다. VerticalDecision은 ApproachSituation을 읽지 않는다. DescentEligibility를 읽는 출처는 Quality와 두 평면의 Contact·View뿐이다.
- 평면 공유: 두 평면의 입력을 (부호 정렬을 지켜) 바꾸면 `mu_x`와 `mu_y`가 바뀐다.
- 전체 파라미터 수가 4,016–4,022 안이고, critic 가중치가 같은 시드의 다른 arm과 비트 단위로 같으며, 죽은 파라미터가 없다.
- 같은 시드는 같은 가중치를 주고, 생성 과정이 전역 torch RNG를 읽거나 전진시키지 않는다.
- 배치 순전파가 표본별 순전파와 같다. 체크포인트 왕복이 출력을 정확히 복원하고, `orl/1`이나 다른 arm의 체크포인트는 거부된다.
- 초기 행동 평균이 0 근처다.
- `orl/1`의 arm 이름·해시·v1 계약 해시가 그대로다(기존 테스트가 통과).

### 4.3 탐색용 실행 경로

- 새 계획 파일을 만든다(`proposed: orl/2`, 비교는 우선 `raw_ppo`). 형식은 `speed.load_plan`, `budget.load_plan`, `budget.load_isaac_plan`이 정한 그대로 따르고, 로컬의 v1 계획 파일이 있으면 형식 참고로만 읽는다. 시드는 로더의 중복·예약 검사를 통과하는 새 값이어야 하고, v1 연구의 시드(학습 40–49, 50–59 등)를 다시 쓰지 않는다.
- 결과 폴더는 `--run-root`로 `runs/` 아래의 새 폴더를 준다. v1의 기본 폴더와 `historical/`에는 아무것도 쓰지 않는다. 계획 파일도 git에 올라가지 않는 위치(`runs/` 아래 등)에 둔다.
- `isaac-budget` 계열 단계가 v1 예산 계획 경로에 고정돼 있어 탐색용 계획으로는 돌지 않는다. v1 실행의 동작과 해시를 바꾸지 않으면서 예산 계획 경로를 지정할 수 있게 한다(예: 옵션 추가). 등록(`register-*`) → 실행 순서와 "등록과 다르면 거부" 규칙은 그대로 둔다.
- 실행 순서: `--dry-run`으로 해석된 계획 확인 → 등록 → 로컬 플랜트 학습 → Isaac 등록 → `isaac-budget --allow-isaac --headless`.

### 4.4 문서

`Ontology_RGAT_UAV_RL_ISAAC_PX4/README.md`의 "논문 ↔ 코드" 아래에 `orl/2`가 무엇이고 어떻게 선택·실행하는지 짧게 적는다. 저장소 루트 `README.md`(논문을 옮긴 문서)와 `docs/figures/`는 고치지 않는다.

## 5. 바꾸면 안 되는 것

- `orl/1`의 `spec_dict`, 해시, arm 이름, 동작. 저장된 체크포인트가 계속 불러와져야 한다.
- `contracts.py`에서 계약 해시에 들어가는 값(`ARMS`, `ARM_ACTOR_INPUT`, `MODEL_ARCHITECTURE`, `ENCODER_RELATIONS`, 설계 파라미터 수 등)과 `config/current_semantics/spatial_view_contact_v1.yaml`. `orl/2`의 구조 설명은 ORL 자신의 spec과 해시에만 들어간다.
- 관측(21채널), 의미 특징(`phi44`), 보상, 종료 판정, 커리큘럼, PPO 설정, critic 설계, 행동 계약, 로컬 플랜트 보정. 이번 작업은 액터 구조만 바꾼다.
- `historical/`, `provenance/`, `manuscript_revision/`, 제출된 원 저장소의 체크아웃. 읽기만 한다.
- 사용자가 요청하지 않는 한 commit과 push를 하지 않는다. push 가드를 우회하지 않는다.

## 6. 연구 제약

저자가 학습 정책 경로에 대해 정해 둔 조건이다. 성능이 안 나와도 이것으로 해결하려 하지 않는다.

- 교사 정책, 행동 복제, DAgger, 별도 사전 학습을 쓰지 않는다.
- 보조 헤드나 보조 손실을 두지 않는다. 액터의 모든 MLP는 PPO 정책 손실 하나로 함께 학습한다.
- 순환망, 관측·프레임 누적, 이전 행동 입력, 오차 적분, "해석적 제어기 + 학습 보정"을 쓰지 않는다.
- 시뮬레이터 참값은 보상과 판정에만 쓴다.
- 구조만으로 "의미를 이해한다", "관계 중요도를 학습했다", "안전을 보장한다"고 쓰지 않는다. 시드 하나의 차이를 우위로 읽지 않는다.

## 7. 진행 순서와 멈춤 지점

1. 0절의 확인을 마치고, 구현 계획(파일별 변경, `orl/2`의 폭과 예상 파라미터 수, 테스트 목록)을 짧게 보여 준다. 사용자의 답을 기다리지 않고 4.1–4.2를 진행해도 된다.
2. 4.1–4.2를 끝내고 전체 테스트를 돌린다.
3. 계획 파일을 만들고 `--dry-run` 결과와 예상 소요(학습 에피소드 수, Isaac 비행 수, 대략의 시간)를 사용자에게 보여 준다. **여기서 멈추고 승인을 받는다.** 긴 학습과 Isaac 비행은 몇 시간의 계산과 GPU를 쓰고, 등록은 되돌리지 않는 기록을 남기기 때문이다.
4. 승인 후 학습과 Isaac 비행을 돌린다.

`provenance/SOURCE_MANIFEST.md`에는 "새 실증 결과를 로컬 플랜트 학습에서 끌어내지 않는다"는 취지의 문장이 있다. 이 문서가 요청하는 "로컬 플랜트 학습 → Isaac 비행"이 그 규칙과 맞는지 로컬 지침으로 판단할 수 없으면, 3번의 승인 요청에 이 질문을 함께 넣는다.

## 8. 보고

마지막에 다음을 적는다.

- 바꾼 파일과 이유. `orl/2`의 최종 폭, 파라미터 수(액터/전체), arm 이름.
- 테스트: 작업 전과 후의 통과·실패·건너뜀 수. 건너뛴 이유.
- 실행한 것과 실행하지 않은 것. 학습 시드 수, 예산, Isaac 비행 수와 판정별 건수(성공, 시간 초과, 위험 접촉, 기울기 위반, 패드 이탈).
- 결과는 "탐색, 시드 N개"로 표시하고, 구간이 0을 포함하거나 시드가 적으면 차이를 우위로 쓰지 않는다.
- 이 문서의 내용 중 코드와 달랐던 것, 기본값을 바꾼 것, 사용자에게 남기는 결정.

## 9. 이번 작업의 기본값 (사용자가 바꾸라고 하면 바꾼다)

| 항목 | 기본값 | 이유 |
|---|---|---|
| 관측과 특징 | 지금의 21채널 관측과 `phi44`를 그대로 사용 | 액터 구조만 바꿔야 기존 비교 정책·보정·Isaac 관측기와 같은 조건이 된다. MATLAB 시제품의 26차원 메시지 기반 관측(플랫폼 속도 미관측, 측정 상태 코드와 경과시간)을 옮기는 일은 별도 작업이다 |
| MLP 위치 | 노드와 관계 모두 | 여러 관계가 만나는 노드에서 정보를 합치는 비선형 연산이 필요하다 |
| 평면 가중치 공유 | 유지 | 두 평면이 같은 개념의 인스턴스라는 온톨로지의 정의다 |
| 거울 평균 | 제거 | 그래프 밖의 연산이다 |
| `phi44`의 파생 특징(영상 투영, 접지 조건 등) | 유지 | 입력 쪽의 고정 계산이며 모든 비교 정책이 쓸 수 있는 같은 특징이다. 이것까지 빼려면 특징 계약이 바뀐다 |
| 관계 이름 | `orl/2`에서만 `informsDescent` | 게이트가 없다 |
| 비교 정책 | 우선 `raw_ppo` 하나 | 저자가 원한 비교는 "그래프 없이 관측 벡터를 받는 일반 MLP PPO"다 |
