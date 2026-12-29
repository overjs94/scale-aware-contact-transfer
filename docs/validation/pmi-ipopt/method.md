# 중심형 PMI의 두 단계 IPOPT 계산

[가구 조립 결과](README.md) · [구현](../../../src/contact_transfer/pmi_ipopt.py) · [실험 설정](protocol.json) · [기존 PMI 수식과 물리 검사](../pmi-strict/protocol.md)

## 적용 범위

`SolverSettings.ipopt_predictor_iterations`의 기본값은 0이다. 양수로 설정하면 중심형 PMI의 `implicit-sx` 미분을 사용하는 단일 이완 단계의 운동 최적화에서만 이 절차를 사용한다. 접촉 후보, 고정 여부, 접촉 공구와 접촉 반력 표현은 원래 문제에서 받는다. 수치 계산 모듈에 로봇 이름, 특정 관절 수와 키프레임 번호를 넣지 않았다.

이번 실험은 3-Panda 가구 조립의 삽입만 이 옵션을 켰다. 가구 조립 5→6은 16개 시간 셀과 셀당 미결정 접촉 후보 3개를 갖는 restricted CITO다. 시간 간격, 관절 상태, 토크, 물체 자세와 속도, 접촉 충격량을 최적화한다. 두 솔버의 최초 원변수는 [기존 65 mm 실행의 궤적](../short-tip/plans/assembly/full/planning/GPG_012/interval5.npz)에서 구성했다. 양쪽 모두 기존 그리퍼 반력 초기화에 [Clarabel](../../../src/contact_transfer/finger_grasp.py)을 사용할 수 있다. 여기서 독립 초기화는 상대 솔버의 CITO 해를 받지 않는다는 뜻이다.

## 1. 초기 탐색

공통 문제를 다음과 같이 둔다.

$$
\min_x f(x)\quad\text{subject to}\quad l\leq g(x)\leq u,\qquad J=\nabla_x g.
$$

두 단계에서 $f,g,J,l,u$와 변수의 순서는 같다. $J$의 구조적 비영 원소 수가 3 이하인 부등식 집합을 $S$라 한다. 이 기준은 세 성분의 접촉 충격량에 대한 마찰 원뿔 부등식의 곡률을 보존한다. 한두 변수의 경계식도 들어가며 선형식의 헤시안은 0이다. 이번 문제에서는 4,262개 제약 중 1,800개가 이 집합에 속한다. 수치 미분값이 우연히 0이 되는지와 무관한 기준이다.

IPOPT의 목적함수 계수를 $\sigma$, 제약 승수를 $\lambda$로 두면 첫 단계의 탐색 행렬은 다음과 같다.

$$
B_0=\sigma\,\mathrm{Diag}(|\mathrm{diag}(\nabla^2 f)|)
+\sum_{i\in S}\lambda_i\nabla^2 g_i+10^{-8}I.
$$

대각항은 목적함수에 더해지지 않는다. 이 행렬의 양의 정부호성은 보장하지 않는다. IPOPT가 수치적으로 필요한 관성 보정을 수행한다. 첫 단계는 최대 20회로 한정하고 마지막 원변수와 승수만 다음 단계에 넘긴다. `Maximum_Iterations_Exceeded`는 이 중간 단계가 지정된 20회를 채운 경우에만 초기값으로 허용한다. 중간 해를 실행하거나 최종 성공으로 집계하지 않는다.

## 2. 전체 라그랑지안으로 마무리

$$
B_1=\sigma\nabla^2 f+\sum_i\lambda_i\nabla^2 g_i.
$$

기존 [암시적 미분 그래프](../../../src/contact_transfer/stage_derivatives.py)를 사용한다. 초기 장벽 계수는 첫 단계 $10^{-9}$, 두 번째 단계 $5\times10^{-10}$이다. `alpha_for_y=min-dual-infeas`를 사용하고, 두 번째 단계에서 `recalc_y=yes`와 `recalc_y_feas_tol=1e-4`를 설정한다. 후자는 제약 위반이 충분히 작아졌을 때 승수를 다시 계산하는 기준이다. 최종 최적성 허용치는 계속 $10^{-6}$이다.

두 단계의 반복 한도 합은 240회이며 첫 단계에서 사용한 CPU 시간을 420초의 솔버 예산에서 차감한다. 초기 단계와 최종 단계 모두 `acceptable_iter=0`, `bound_relax_factor=0`, `nlp_scaling_method=none`을 사용한다. 기존 관절 적분 행의 100배 스케일과 유계 일 보정식, $10^{-10}$ J의 일 제한과 $10^{-9}$ m/s의 속도 평활화는 두 솔버 모두 유지한다. 해석적 중력 일 식은 자유 강체에만 적용한다.

## 3. 원래 식으로 다시 판정

최종 상태가 `Solve_Succeeded`인 경우에 한해, 제출한 헤시안과 야코비안 콜백을 거치지 않고 CasADi의 전역 역방향 미분으로 정지 조건을 다시 계산한다. $\lambda^+=\max(\lambda,0)$, $\lambda^-=\max(-\lambda,0)$이며 위쪽 경계의 승수를 양수로 둔다.

$$
r_p=\max(0,\max_i(g_i-u_i),\max_i(l_i-g_i)),\qquad
r_d=\lVert\nabla f+J^\top\lambda\rVert_\infty .
$$

$$
r_c=\max\big(\|\lambda^+\odot(u-g)\|_\infty,
                \|\lambda^-\odot(g-l)\|_\infty\big).
$$

$r_c$는 등식을 제외하고 유한한 경계만 사용한다. 경계가 없는 방향에 배정된 승수의 최대 절댓값은 $r_s$로 별도 검사한다. 네 잔차가 모두 $10^{-6}$ 이하여야 한다. 이는 원래 NLP의 수치적 1차 조건이다. 전역 최적성이나 2차 충분조건을 보장하지 않는다.

[Pinocchio 독립 검산](../../../src/contact_transfer/full_validation.py)에서는 PMI 운동량, 적분, 접촉 투영과 마찰 일 등을 별도 물리 단위로 확인한다. `independent`에 이 결과를 기록한다. `literal`은 같은 해에 후진 시점의 속도 적분식을 대입한 차이로, 중심형 PMI의 판정에 사용하지 않는다. 마지막으로 MuJoCo에서 물체를 직접 구동하지 않고 1 ms 폐루프로 조립 전체를 실행한다.

## 재현 절차

저장소 루트에서 프로젝트 의존성과 Eigen 헤더가 있는 환경을 사용한다. 아래 명령은 같은 65 mm 기록에서 매번 새로 시작한다. 캐시는 끈 상태다.

```bash
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
for run in 1 2 3
do
  for backend in ipopt ci-ddp-merit
  do
    args=()
    if [ "$backend" = ipopt ]
    then
      args+=(--ipopt-predictor-iterations 20)
    fi
    python tools/benchmark_sequence.py --task assembly --backend "$backend" \
      --matched-pmi --strict --policy compact --update contact_pmi_scc_centered \
      --derivatives implicit-sx --budget 420 --motion-iterations 240 --indices 5 \
      --tight-work --analytic-work --work-form bounded-projection --integration-scale 100 \
      --verbose "${args[@]}" --output "outputs/independent/$backend-$run"
  done
done
```

저장된 조립 계획을 직접 재실행하는 명령은 다음과 같다.

```bash
for backend in ipopt ci-ddp-merit
do
  python tools/replay_sequence.py --input "docs/validation/pmi-ipopt/records/$backend" \
    --output "outputs/independent/replay/$backend" \
    --torque-integration pmi_root_eigen --release-duration 0.12
done
```

기존 구간을 재사용하지 않고 9개 구간을 다시 계산하고 정지 축소 전후까지 비교하려면 다음 일괄 실행을 사용한다. 이 명령은 보고서보다 많은 계산을 수행한다.

```bash
python tools/benchmark_strict_pmi.py --task assembly \
  --protocol docs/validation/pmi-ipopt/protocol.json --output outputs/independent/full
python -m pytest -q tests/test_pmi_ipopt.py tests/test_strict_pmi.py
CT_TEST_FULL_PMI=1 python -m pytest -q tests/test_stage_derivatives.py -k tight_insertion_products
```
