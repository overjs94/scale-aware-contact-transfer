# 공개 구현 기반 솔버 비교와 최적화 계획

[후속 검증](validation/transition-65/README.md)에서 65 mm 실험의 실제 접촉 전환 구간에 FATROP, Aligator의 ProxDDP 선형해법, QDLDL과 SuperLU를 적용했다. 기존 기록과 실험 범위는 아래에 유지한다.

실험 단위는 같은 입력, 제약, 초기화, 허용오차, 실행 조건에서 얻은 해다. 아래 후보군은 공개 논문과 저장소에서 확인한 구현을 기준으로 골랐다. 외부 논문의 속도는 해당 논문의 문제와 장비에 종속된다. 여기에서 측정한 수치는 [원자료](validation/solver-open/)로 구분한다. 다른 구현의 소스는 복사하지 않았다.

## 이번 측정

패널 K0의 선택된 배치에서 CasADi 3.7.2, 단일 스레드, 순서 교대 두 쌍을 비교했다. CPU와 벽시계는 각각 두 측정치의 중앙값(초)이다. 공유 CPU에서 렌더링 작업도 진행돼 출판용 속도 추정에는 독립 호스트에서의 재측정이 필요하다.

| 단계 | 방법 | 수락 | CPU | 벽시계 | 검증된 결과 |
|---|---|---:|---:|---:|---|
| [III-B](validation/solver-open/panel-source.json) | IPOPT + SX | 2/2 | 0.853 | 1.054 | ρ = 0.53206745 |
| III-B | 위 설정 + 경계 추출 | 2/2 | 1.218 | 1.520 | ρ 동일 |
| [III-B](validation/solver-open/panel-source-sleqp.json) | SLEQP | 1/1 | 5.011 | 6.165 | ρ = 0.50306472, 검산 잔차 1.11e−11 |
| [III-C](validation/solver-open/panel-target.json) | IPOPT 기본 그래프 | 2/2 | 17.043 | 20.971 | ρ = 8.08194539, J = −8.08069136 |
| III-C | 위 설정 + 경계 추출 | 2/2 | 15.465 | 18.924 | ρ, J 일치 |
| [III-C](validation/solver-open/panel-target-sleqp.json) | SLEQP | 0/1 | 111.282 | 140.982 | 종료 상태를 반환하기 전에 예외 발생 |

III-B는 독립 힘 평형 검산과 마진을 비교했다. III-C의 자세·힘 동시 NLP는 목적함수도 추가로 확인한다. III-C 경계 추출은 두 번 모두 빨랐고 중앙 CPU가 약 9.3% 감소했다. 표본은 한 키프레임이다. [추가 재시도](validation/solver-open/panel-target-sleqp-repeat.json)에서도 110.66 CPU초 후 CasADi가 제공한 하위 오류는 `SLEQP error`뿐이었다. 이 결과만으로 물리적 불가능을 판정할 수 없다. SLEQP는 별도 프로세스에서 실행했고 IPOPT CPU 제한과 동일한 중지 정책을 보장하지 않으므로 실패 시간으로 순위를 매기지 않는다.

### 구간 문제와 물리 실행

[새 측정](validation/solver-open/mix/comparison.json)은 도킹한 RBY1과 RB5-850E의 8초 리프트에 대해 동일한 초기화, 문제 크기, 모드, 접촉 재질 μ = 0.8, 어드미턴스, 컴파일된 MuJoCo 모델을 사용했다. 첫 두 구간은 고정 모드 TO, 마지막 구간은 restricted CITO다. 각 방법을 한 번씩 실행했다. 초기 물리 상태의 성분별 최대 차이는 2.56e−18 미만이다. 관절·물체 추적, 접촉 유지와 측정된 하중 한계를 함께 재검사했다.

| 실제 구간 솔버 | 세 구간 CPU 합 | K2→K3 CPU | 벽시계 합 | ΣJ | MuJoCo |
|---|---:|---:|---:|---:|---:|
| ci-ddp | 47.70 s | 36.49 s | 58.48 s | 0.9195458210 | 1/1 |
| ci-ddp-cse | 106.97 s | 84.27 s | 131.08 s | 0.9195458210 | 1/1 |

CasADi 공통 부분식 제거(CSE)를 미분 전에 적용한 변형은 이 장면에서 더 느렸다. 두 방식 모두 최초 선형화 중복 계산을 제거했다. CSE는 비교용으로만 유지한다. 두 방식의 시간은 문제 구성과 구간 계산을 포함하며 시뮬레이션과 렌더링은 제외된다. CI-DDP는 이 저장소에서 구현한 제약 다중 사격 방식이다. [Kim 등, IROS 2022](https://doi.org/10.1109/IROS47612.2022.9981476)의 완전 재현을 주장하지 않는다.

[기존 IPOPT 대 CI-DDP 5개 과제](sequence-cito.md)는 별도 자료다. 기존 패널은 829.78/430.42 CPU초, 박스는 925.59/472.75초, 조립은 553.84/580.76초였고 모두 물리 기준을 통과했다. 박스의 모든 구간은 고정 모드였다. 혼합 로봇의 기존 명목 제어에서는 두 솔버 모두 실패했다. 위 재질·제어 민감도 시험을 명목 성공률에 합산하지 않는다.

## 연구 결과와 이식 후보

| 단계 | 관련 논문과 공개 코드에서 확인한 점 | 이 프레임워크에서의 판단 |
|---|---|---|
| III-B 접촉점 refinement | [SLEQP, Hansknecht & Kirches](https://doi.org/10.1002/pamm.202300241)는 LP 기반 active set 추정과 EQP를 결합한다. [코드](https://github.com/chrhansk/sleqp)와 [CasADi 인터페이스](https://github.com/casadi/casadi/blob/main/casadi/interfaces/sleqp/sleqp_interface.cpp)에서 허용오차 전달을 확인했다. | 플러그인 추가 및 실행. 낮은 마진 때문에 기본 SX + IPOPT 유지. 다음 비교는 동일한 vertex 수에서 패치·마찰 원뿔의 스케일링과 독립 Clarabel 검산. |
| III-C scale transfer | [IPOPT](https://github.com/coin-or/Ipopt)와 [CasADi nlpsol](https://github.com/casadi/casadi/blob/main/casadi/core/nlpsol.cpp)은 단일 변수의 affine 행을 변수 경계로 분리할 수 있다. [MadNLP 연구](https://arxiv.org/abs/2405.14236)는 GPU에서 희소 KKT 시스템의 재구성과 분해를 다룬다. [코드](https://github.com/MadSuite-org/MadNLP.jl) | 경계 추출과 고정 변수 승수 처리를 선택 옵션으로 구현. GPU 실험은 큰 다중 접촉·외란 vertex 배치에서 전송과 symbolic factorization 비용까지 측정할 때 진행. |
| III-B/C 대안 | [ProxSuite](https://github.com/Simple-Robotics/proxsuite), [OSQP](https://github.com/osqp/osqp), [DAQP](https://github.com/darnstrom/daqp)는 QP를 푼다. [NLopt](https://github.com/stevengj/nlopt)의 SLSQP는 작은 제약 NLP의 대조군이다. | 앞의 세 가지는 기존 CasADi SQP의 QP 하위 문제에만 적용한다. NLopt는 작은 III-B에서만 검토할 미구현 후보. 독립적인 원형 마찰 원뿔 검산은 유지. |
| 공구·팔 배정 | 이산 P/G, 팔 순열과 연속 자세·하중은 [네 단계 평가](four-stage-evaluation.md)에서 분리했다. | 동일 후보 집합과 사전 검사를 고정한다. 후보 정렬과 안전한 하한 pruning을 전수 탐색과 대조하고 선택된 계획까지 비교한다. |
| IV 고정 모드 TO | [Fatrop, Vanroye 등](https://arxiv.org/abs/2303.16746)은 [일반화 Riccati 재귀](https://github.com/meco-group/fatrop)로 OCP 구조를 이용한다. [ProxDDP, Jallet 등](https://inria.hal.science/hal-04332348/document)은 제약 DDP에 proximal 처리를 결합한다. [Aligator 단계별 분해](https://github.com/Simple-Robotics/aligator/blob/main/include/aligator/gar/riccati-kernel.hxx), [CSQP](https://laas.hal.science/hal-04330251)와 [mim_solvers 구현](https://github.com/machines-in-motion/mim_solvers/blob/devel/src/csqp.cpp)도 구조를 이용한다. | 우선 단계별 변수·등식·부등식 블록을 노출한다. 기존 범용 Fatrop 경로는 검증을 통과하지 못했다. Crocoddyl FDDP와 CSQP로 초기화한 결과를 최종 구간 최적화로 집계하지 않는다. |
| IV 접촉 전환 | [CALIPSO, Howell 등](https://arxiv.org/abs/2205.09255)은 상보성과 원뿔을 다루는 augmented Lagrangian 및 primal-dual interior point를 결합한다. [구현](https://github.com/thowell/CALIPSO.jl/blob/main/src/solver/solver.jl). [IDTO](https://arxiv.org/abs/2309.01813)는 역동역학과 평활 접촉을 이용하고 [구현](https://github.com/ToyotaResearchInstitute/idto/blob/main/optimizer/trajectory_optimizer.cc)에서 띠 구조를 활용한다. | CALIPSO가 동일한 원뿔과 후보 접촉을 보존하는 첫 외부 CITO 비교 대상이다. IDTO는 접촉 모델 차이가 있는 방법론 비교로 별도 보고한다. |
| 온라인 재계획 | [Le Cleac’h, Howell, Schwager, Manchester](https://arxiv.org/abs/2107.05616)의 Fast Contact-Implicit MPC와 [LDL 구현](https://github.com/dojo-sim/ContactImplicitMPC.jl/blob/main/src/solver/ldl.jl)은 반복 선형계의 구조와 작업 메모리를 재사용한다. | 다음 최적화는 희소 패턴과 수치 분해 작업 공간 재사용이다. 매 주기의 상태와 수치 인수는 새로 계산한다. CI-MPC는 외란 추종 시간과 제어 주기 초과율을 따로 보고한다. |

## 적용 순서와 판정 기준 제안

1. III-C 경계 추출을 세 Panda 과제의 모든 키프레임에서 교대 반복한다. 동일한 contraction, 접촉 후보, 잔차와 초기 자세를 보존한다. RBY1/RB5의 리프트는 별도 transfer 경로이므로 같은 키프레임 NLP를 적용하기 전에는 III-C 결과에서 제외한다.
2. IV의 고정 모드와 restricted CITO 비용을 분리한다. 단계별 KKT 구조를 검증한 뒤 고정 구간에 Fatrop/ProxDDP, 전환 구간에 CALIPSO를 검토한다. 접촉 ID가 같아도 전 구간 고정 모드를 보증할 수 없으면 restricted CITO를 유지한다.
3. CPU 전용 동일 호스트에서 각 쌍을 최소 10회 교대 실행한다. 구성·미분·수치분해·전체 벽시계 및 CPU 중앙값과 산포, 반복 수, 실패·시간 초과, 최종 J와 ρ, 원래 제약의 최대 위반을 공개한다. 반복 계산 시간과 독립 외란 시도 횟수를 구분한다.
4. 명목 조건과 동일한 외란 polytope 내부에서 동일한 시드·제어·재질·초기 분포로 비교한다. 물리 성공률과 이항 신뢰구간, 자세 오차, 하중 여유와 접촉 손실을 보고한다. 같은 품질에서 반복 가능한 시간 개선과 물리적 비열등성이 확인된 설정만 기본값으로 승격한다.

## 재현

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python tools/compare_solver_profiles.py --task panel --stage source --rounds 2 --profiles expand expand-bounds --output outputs/iii-b.json
python tools/compare_solver_profiles.py --task panel --stage target --rounds 2 --profiles base bounds --output outputs/iii-c.json
python tools/qualify_solver.py --task panel --stage source --backend sleqp --output outputs/sleqp-source.json
python tools/qualify_solver.py --task panel --stage target --backend sleqp --output outputs/sleqp-target.json
python tools/run_sequence.py --task mix --mode material --backend ci-ddp-cse --output outputs/mix-study/ci-ddp-cse
python tools/run_sequence.py --task mix --mode material --backend ci-ddp --output outputs/mix-study/ci-ddp
python tools/report_open_solvers.py outputs/mix-study outputs/mix-audit
```

앞단 측정은 Linux의 단일 논리 CPU에 고정했다. 재현 시 사용 가능한 코어에 taskset을 적용한다. 선택한 플러그인이 없거나 solver가 거절되면 그 행을 실패로 유지한다. 구간별 NPZ와 결과 JSON은 저장소에 포함했다. 원시 실행 NPZ는 위 명령으로 새로 생성한다. [로컬과 서버용 Blender 실행법](local-cycles.md)에서 이 출력을 직접 렌더링할 수 있다.
