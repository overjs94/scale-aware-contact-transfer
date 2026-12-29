# 엄격 수렴 및 정지 구간 비교 절차

[결과](README.md) · [프로파일](protocol.json) · [일괄 실행](../../../tools/benchmark_strict_pmi.py) · [검사](../../../tools/audit_pmi_dwell.py)

## 비교 범위

입력은 [65 mm 구형 팁의 3-Panda 기록](../short-tip/plans)이다. 패널은 P/P/P, 박스와 가구 조립은 G/P/G이며 G는 2F-85다. 앞단에서 결정한 접촉 위치, 공구 유형, 팔 배정, 키프레임과 시간 격자를 고정하고 Sec. IV의 24개 구간을 새로 최적화한다. 학습, 접촉 수축, refinement, scale transfer와 유형 선택의 계산 비용은 제외된다.

- 연속 키프레임 사이에서 접촉 여부를 결정할 셀이 있으면 restricted CITO를 푼다. 패널 4→5와 조립 5→6이 해당한다. 박스는 자유롭게 움직이는 몸통과 수동 힌지를 갖지만 접촉 모드는 모두 주어져 있다. 모드가 지정된 구간도 동역학과 힘 제약을 푼다.
- 이동은 중심형 일반화 좌표 PMI와 중점 Signorini–Coulomb 접촉, `implicit-sx` 미분을 쓴다. 정지·후퇴는 축소 문제에 맞는 전역 미분을 쓴다. 마지막 자세를 강제로 지정하는 동역학 재생이나 궤적 대체는 허용하지 않는다.
- [공통 솔버 설정](../../../tools/benchmark_sequence.py)에서 `--strict`는 IPOPT의 `acceptable_iter`를 0으로 하고 최적성·원변수·상보성 한계를 각각 $10^{-6}$으로 설정한다. IPOPT는 `Solve_Succeeded`, CI-DDP는 `strict` 종료만 허용한다. 별도로 마지막 쌍대 잔차와 원변수 잔차를 $10^{-6}$에서 확인한다. 공통 NLP 검증 상한 $2\times10^{-6}$과 독립 검산 상한 $2\times10^{-5}$도 유지한다. 각 독립 잔차는 해당 물리 단위로 검사한다. `literal`은 다른 적분법인 후진 시점 속도식과의 차이로, 채택한 PMI의 검산은 `independent`에 있다.
- CI-DDP는 이 저장소의 내부점·Riccati 구현 `ci-ddp-merit`이다. IPOPT는 CasADi와 MUMPS를 사용한다. 비용함수, 접촉 후보와 미결정 셀, 결정변수 및 제약 수, 초기 원변수 벡터의 SHA-256이 쌍별로 같아야 한다. 이동 240회, 정지·후퇴 1,000회, 구간당 솔버 CPU 예산 420초다. 공통 초기값 생성용 조립 CI-DDP 상한은 120회다. 재사용 미분 캐시를 끄고 CasADi의 최대 미분 방향 수는 16으로 두었다.

## 삽입 CITO

[이전 실험](../pmi-tasks/README.md)에서 CI-DDP는 KKT 종료 후 비평활 접촉 투영 오차가 $3.33\times10^{-5}$ N·s로 독립 검사에 실패했다. IPOPT는 100회 반복 한도에 도달했다. 기존에 허용했던 $10^{-3}$ 쌍대 종료는 이번 비교에서 사용하지 않는다.

접선 충격량을 $p_t$, 법선 충격량을 $p_n$, 접선 상대속도를 $v_t$, 마찰계수를 $\mu$라 하자. [마찰 일 제약](../../../src/contact_transfer/trajectory.py)은 다음 근사를 사용한다.

$$
s_\eta(v_t)=\sqrt{v_t^\top v_t+\eta^2}-\eta,\qquad
\left|p_t^\top v_t+\mu p_n s_\eta(v_t)\right|\leq\epsilon_w.
$$

$0\leq\lVert v_t\rVert-s_\eta(v_t)\leq\eta$이므로 마찰 원뿔 내에서 비평활 마찰 일은 수치 제약 위반분을 제외하면 $\epsilon_w+\mu p_n\eta$ 이하이다. `pmi_tight_work=True`는 마지막 단계에서 $\epsilon_w$를 $10^{-8}$에서 $10^{-10}$ J로, $\eta$를 $10^{-6}$에서 $10^{-9}$ m/s로 낮춘다. 법선 충격량과 갭 보정 속도의 곱에도 같은 일 예산이 적용된다. 위치 갭 곱의 상한 $10^{-8}$ N·s·m, 마찰 원뿔, 목적함수와 허용 하중은 그대로다. 두 솔버 모두 같은 제약을 사용한다. 이전 실험과 비교할 때는 이 변경으로 달라진 수치적 허용 영역을 고려해야 한다.

기존 `bounded-projection`의 보조 부등식과 관절 적분 잔차의 100배 스케일을 유지한다. 미결정 48개 셀에서 접촉 활성 여부를 미리 선택하지 않는다. 마찰 일 제한만으로 투영 오차를 보장할 수 없어 최적화 후 [비평활 투영](../../../src/contact_transfer/signorini.py)을 재계산한다. $u_n$은 갭 보정 속도이고 $\beta=1$ kg이다. $\Pi$는 법선 성분을 비음수로 자른 후 그 법선력에 대응하는 Coulomb 원판에 접선 성분을 투영한다.

$$
r_{\rm SCC}=\left\|p-\Pi\big(p-\beta[v_t^\top,u_n]^\top\big)\right\|_\infty
\leq 2\times10^{-5}\ {\rm N\,s}.
$$

## 공통 초기값과 비용

공통 초기값을 만드는 솔버는 수치 진단 후 선택해 [실험 설정](protocol.json)에 명시했다. 패널 안착은 IPOPT, 조립 삽입은 CI-DDP로 먼저 엄격 수렴과 독립 검사를 통과한 해를 얻는다. 이 해에서 **두 솔버 모두 전체 NLP를 다시 푼다**. 원래 기록에서 출발하는 독립 단일 솔버 비교에는 해당하지 않는다. 특정 과제에 보편적으로 가장 빠른 솔버를 찾았다는 결론도 낼 수 없다. 공통 해를 만드는 비용은 각 방식으로 한 번 전체 계획을 얻는 경우를 가정해 각 열에 한 번씩 포함한다. 두 솔버 결과를 한 실험에서 함께 만들면 이 비용을 공유할 수 있다.

- `--small-barrier`는 조립 5→6의 두 번째 최적화에서 IPOPT의 초기 장벽을 $10^{-9}$, 경계와 슬랙의 내부 이동량·비율을 $10^{-10}$으로 설정한다. 경계 완화와 IPOPT 자체의 추가 NLP 스케일링을 끈다. CI-DDP는 자체 장벽 갱신을 쓴다.
- 박스 3→4와 조립 3→4, 4→5에는 [기존 유계 일 보정](../pmi-tasks/README.md)을 적용한다. 조립 두 구간의 적분 스케일은 100이다. 다른 구간은 기본값이다. 공통 알고리즘에는 장면 이름에 따른 분기가 없다.
- `solver_cpu_s`는 미분 그래프 구성과 수치 최적화 시간이다. `total_cpu_s`는 문제 구성, 최적화, 해 추출과 구간 내부 검사를 포함한다. 표의 전체 계획은 공통 초기값 생성과 각 구간의 이 시간을 합산한다. 장면 로딩, 외부 추가 검산, 저장, 실행용 조밀 IK, MuJoCo는 분리한다. 탐색 중 기각한 설정은 별도로 제시한다. 전체 경과 시간은 각 구간의 경과 시간 합으로, 여러 작업이 동시에 실행된 호스트에서 측정했다.
- 각 방법의 목적함수는 시간 가중 구간 비용을 원 격자에서 합한 값이다. 초기값 생성 비용함수는 중복 합산하지 않는다. 구간별 수치 잔차에 따라 비용이 조금 달라질 수 있다.

## 정지 구간 축소와 MuJoCo

로봇과 물체의 자세가 고정된 정지 구간에서 셀 간 힘 변화 비용이 없고 시간 간격이 일정하다. [정지 최적화](../../../src/contact_transfer/resting_trajectory.py)는 접촉 활성 집합과 유지 법선력 하한이 같은 연속 셀만 묶는다. $B$가 그런 블록이면 동일한 셀 제약 아래 $\sum_{j\in B}\ell(x_j)$의 최솟값은 $|B|\min_x\ell(x)$와 같다. 해가 여러 개면 대표 해를 반복하는 선택이 가능하다. 토크와 충격량은 원래 각 셀에 반복 복사한다. 합친 길이만큼 충격량을 키우지 않는다.

축소 전후의 이동과 후퇴는 재계산한 동일한 NPZ와 시간 표본을 공유한다. 정지 구간만 두 번 최적화한다. 각 조건에서 전 구간을 연결해 1 ms MuJoCo 폐루프를 처음부터 다시 실행한다. `pmi_root_eigen`은 팔 토크 예측에 사용한다. 물리 적분과 마찰 접촉은 MuJoCo가 처리한다. 세 팔의 하이브리드 힘 피드백과 관절 임피던스, 2F-85가 있는 경우 0.12초 릴리스를 적용한다. 물체 구동기, 부착, 물체 등식 구속과 외란은 없다.

[판정](../../../src/contact_transfer/full_assessment.py)은 물체 추종 최대 8 mm·0.06 rad, 하중 접촉 유지율 99% 이상, 힘·토크 한계, 예기치 않은 하중 접촉, 표본 기하 검사와 과제별 조건을 사용한다. 패널은 지그 지지와 전 공구 분리, 박스는 힌지 오차 0.06 rad 이내, 가구 조립은 삽입 깊이 $25\pm3$ mm, 횡오차 2 mm 이내, 다리 분리와 상판의 중량 90% 이상 지지를 확인한다.

## 재현

Python 3.12.14, NumPy 2.3.5, SciPy 1.17.0, CasADi 3.7.2, IPOPT 3.14.11, Pinocchio 4.1.0, MuJoCo 4.0.0, Clarabel 0.11.1을 사용했다. Intel Xeon Platinum 8573C, CPU 할당량 4개, BLAS 스레드 1개다. 측정 시 각 장면의 실행용 C 모델은 `-O0`로 미리 컴파일해 메모리에서 공유했다. Eigen 토크 커널은 기존 컴파일 설정을 유지했다. 최적화 시간에 이 컴파일 비용은 포함되지 않는다. 아래 명령은 깨끗한 출력 디렉터리에서 같은 비교를 순차 실행한다. 컴파일 비용과 동시 실행 부하에 따라 경과 시간은 달라진다.

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
for task in panel box assembly
do
  python tools/benchmark_strict_pmi.py --task "$task" --output "outputs/pmi-strict/$task"
done
CT_TEST_FULL_PMI=1 python -m pytest -q tests/test_stage_derivatives.py -k 'tight_insertion_products or full_interval_products'
python -m pytest -q tests/test_strict_pmi.py tests/test_pmi_task_records.py
```

구간별 NPZ, 계획 기록, 실행 입력과 판정, 원시 궤적 SHA-256을 보관한다. 대용량 원시 궤적은 재현 명령의 출력에 남는다. 저장소의 회귀 검사는 기록을 대조하며, 원시 궤적이 있는 실행 환경에서 추가로 표본 간격, 초기 자세, 물체의 수동성, 모델과 계획 식별자를 확인한다.

## 추가 실험에서 사용한 자유 강체 중력 일

위 비교에는 두 시점의 에너지 차를 쓰는 기존 PMI를 사용했다. 거의 정지한 자유 강체의 운동에너지가 작으면 이 차에서 발생한 반올림 오차가 일 보정항의 2차 미분에서 증폭될 수 있다. 이를 검증하기 위해 중심형 PMI에서 관절이 없는 6자유도 자유 강체에만 적용되는 별도 옵션 `--analytic-work`를 추가했다. [구현](../../../src/contact_transfer/discretization.py)은 팔과 관절형 물체의 식을 유지한다.

중점 몸체 속도를 $\bar v=(\omega,u)$, $K=[h\omega]_\times$, $t^2=h^2\omega^\top\omega$로 둔다. $c=(1-\mathrm{sinc}(t/2))/t^2$, $\mathrm{sinc}(x)=\sin(x)/x$, $c(0)=1/24$이다. 일정한 몸체 속도로 한 스텝 적분하면 중점 기준 평균 회전은 $I+cK^2$이다. 자유 강체의 몸체 좌표 관성은 일정하고 자이로 힘의 일은 0이다. 단위 쿼터니언에서 중력 항 $G(q_m)$과 운동 방정식의 편향 항 $b(q_m,\bar v)$를 사용하면 다음 식으로 같은 일 오차를 계산할 수 있다.

$$
\Delta E-\bar v^\top\left[M(v_{n+1}-v_n)+h b(q_m,\bar v)\right]
=h c\,G(q_m)^\top
\begin{bmatrix}-t^2\omega\\ K^2u\end{bmatrix}.
$$

쿼터니언 $r$의 성분을 직접 미분하므로 코드에서는 $\delta=1-\lVert r\rVert^2$에 비례하는 항까지 보존한다. [에너지 차 및 Pinocchio 대조](../../../tests/test_discretization.py)와 [전체 NLP 방향 미분 비교](../../../tests/test_stage_derivatives.py)를 함께 수행했다. 후자는 같은 모델에서 전역 CasADi 미분과 구간별 암시적 미분을 대조한다. 물리 검사는 별도로 수행한다. 이 식은 에너지의 직접 뺄셈에서 오는 손실을 줄이지만 IPOPT의 수렴을 보장하지 않는다.

기존 65 mm 기록에서 보정식으로 바로 시작하는 삽입 계산은 다음과 같다. IPOPT도 같은 명령의 `--backend`와 출력 폴더만 바꾼다.

```bash
python tools/benchmark_sequence.py --task assembly --backend ci-ddp-merit \
  --matched-pmi --strict --policy compact --update contact_pmi_scc_centered \
  --derivatives implicit-sx --budget 420 --motion-iterations 240 --indices 5 \
  --tight-work --analytic-work --work-form bounded-projection --integration-scale 100 \
  --output outputs/analytic-insertion
```
