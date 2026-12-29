# PMI 대표 속도와 Signorini–Coulomb 접촉 조건

[관절 PMI 유도](../pmi-native/protocol.md) · [계획기](../../../src/contact_transfer/trajectory.py) · [원뿔 투영](../../../src/contact_transfer/signorini.py) · [독립 검산](../../../src/contact_transfer/full_validation.py) · [선택 설정](../../../configs/pmi-scc.json)

## 무엇을 바꿨나

기존 `contact_pmi_root_sylvester`는 접촉 충격량을 $J(q_k)^T p$로 운동량에 더하면서 마찰과 고착에는 $J(q_{k+1})v_{k+1}$를 썼다. 끝점에서 미끄럼이 없어도 스텝 안에서 접촉이 한 일이 남을 수 있다. 새 **`contact_pmi_scc`** 옵션은 한 스텝의 충격량, 비침투, 고착, 마찰에 같은 야코비안과 일에 대응하는 속도를 쓴다. 기존 설정과 기록은 유지했다.

### 원문과 적용 범위

| 원문 | 확인한 내용과 적용 범위 |
|---|---|
| J. Lee, M. Lee & D. Lee, [Large-Dimensional Multibody Dynamics Simulation Using Contact Nodalization and Diagonalization](https://doi.org/10.1109/TRO.2022.3226149), T-RO 39(2), 2023, [공개본](https://jmlee0106.github.io/assets/pdf/tro22_cond.pdf) | 식 (4), (9), (11)–(12)의 스텝 대표 속도, 충격량 및 분리·고착·미끄럼 조건을 대조했다. COND의 가상 노드와 대각화 알고리즘은 사용하지 않는다. |
| J. Lee, M. Lee, S. Park, J. Yun & D. Lee, [Variations of Augmented Lagrangian for Robotic Multi-Contact Simulation](https://doi.org/10.1109/TRO.2025.3577410), T-RO, 2025, [공개본](https://jmlee0106.github.io/assets/pdf/tro24s_val.pdf) | 공개본 식 (2), (5), (16)–(17)의 대표 속도, 법선 보정, 마찰 원판 투영을 확인했다. 식 (17)의 연산자로 국소 접촉 잔차를 독립 검사한다. |
| J. Lee 외, [ICRA 2021 케이블](https://jmlee0106.github.io/assets/pdf/icra21_cablesim.pdf), 식 (6)–(7) 및 M. Lee 외, [IROS 2021 스냅 체결](https://jmlee0106.github.io/assets/pdf/iros21_snapsim.pdf), 식 (28) | 케이블의 접촉 속도·침투 보정과 스냅 체결의 거리·반발계수 처리를 구분했다. 스냅 논문은 $v_{k+1}+\epsilon v_k$를 쓴다. 이번 옵션에는 별도의 반발계수를 넣지 않았다. |
| J. Lee, M. Lee & D. Lee, *Modular and Parallelizable Multibody Physics Simulation via Subsystem-Based ADMM*, 식 (5) | 서브시스템 분할과 국소 접촉법칙은 구분된다. 기존 구간 최적화 솔버를 유지한다. |
| Kim 외, [Haptic rendering and interactive simulation using passive midpoint integration](https://doi.org/10.1177/0278364917731821), IJRR, 2017 | 식 (36)–(40)의 관절 질량행렬 제곱근을 사용한다. 자유 물체는 기존 혼합 좌표 중점 적분과 일 보정을 유지한다. |

여기서는 Lee 등의 접촉 조건을 **키프레임 사이 직접 전사 문제에 적용**했다. 논문들의 시간 스텝 솔버인 COND, CANAL, SubADMM을 이식하거나 MuJoCo의 접촉 엔진을 교체하지 않았다. 이 옵션의 관절 변환은 현재 고정 베이스, 스칼라 관절 팔에 한정한다. 이동 베이스를 포함한 부유 로봇은 별도 구현이 필요하다.

### 이산식

$S_k=M(q_k)^{1/2}$는 대칭 양의 정부호 제곱근이다. 고정 베이스 팔과 물체의 대표 속도를 아래처럼 조합한다.

$$
w_a=S_k^{-1}\frac{S_k v_{a,k}+S_{k+1}v_{a,k+1}}{2},\qquad
w_o=\frac{v_{o,k}+v_{o,k+1}}{2},\qquad J_k=J(q_k).
$$

$w$는 각 블록을 연결한 속도다. 점 충격량은 접촉 좌표에서 $p=(p_{t1},p_{t2},p_n)$ 순서이고 단위는 N·s다. 양쪽 물체에 같은 작용·반작용 사상을 적용하므로 $w^T J_k^T p=p^T J_k w$이다. 양의 간격 $g_k$는 분리를 뜻한다. 이번 구현은 Lee 등의 일반 오차 항에 1차 예측 $g_k/h$를 선택했다. 이 항은 접촉 판정에만 쓰며 실제 일에는 더하지 않는다.

$$
u_t=J_{k,t}w,\qquad u_n=J_{k,n}w+g_k/h,
\qquad 0\le p_n\perp u_n\ge0.
$$

$$
\|p_t\|_2\le\mu p_n,\qquad
p_t^Tu_t+\mu p_n\|u_t\|_2=0.
$$

마지막 등식은 마찰 원판 안에서 최대 소산을 실현한다. 미끄러지면 $p_t=-\mu p_n u_t/\|u_t\|_2$이고 고착이면 접선 충격량은 원판 안에 머문다. 분리 시 $p=0$이다. 닫힌 접촉에서 $g_k=0$이면 $p^TJ_kw=-\mu p_n\|u_t\|_2$이다. 미리 정한 고착 차트는 속도 등식을 직접 건다. 강체 그리퍼는 양방향 파지와 기존 허용 렌치, 위치·자세 폐쇄를 유지하고 결합 속도에 $J_kw$를 쓴다. 마지막 노드가 정지해도 마지막 스텝에는 마찰 조건이 남는다.

- 기존 비선형 끝점 간격, 충격량과 끝점 간격의 곱, 유한 패치, 원뿔 및 토크 제한을 함께 검사한다. 곡면·큰 회전에서는 선형 예측과 끝점 제약이 충돌할 수 있다. 격자를 더 촘촘히 해야 하는 경우가 있다.
- 식 (17)의 엄밀 투영은 법선부터 $[x_n]_+$로 자르고 접선을 반지름 $\mu[x_n]_+$의 원판에 투영한다. $\|p-\Pi_{\rm strict}(p-\beta[u_t;u_n])\|_\infty$를 $\beta=1\,\mathrm{kg}$에서 평가한다. 유클리드 원뿔 투영은 접선 오차로 법선 하중을 키울 수 있다. 법선 닫힘 속도, 원뿔 위반, 법선 상보성 및 마찰 일도 각각 원래 단위로 검사한다. NLP의 평활화와 이완은 검산에 넣지 않는다.
- 물체의 일 보정은 반복 중 $q_{k+1}$가 적분식에서 벗어날 때 위치 오차를 거의 0인 운동에너지로 나누지 않도록 $\operatorname{integrate}(q_k,h w_o)$에서 계산한다. 제약을 만족하면 두 위치는 일치한다. Pinocchio 검산은 저장된 실제 양 끝점으로 에너지, 운동량과 접촉을 다시 계산한다.
- 이산 대표 속도 조건이 끝점 고착이나 임의 충돌의 반발계수까지 지정하지는 않는다. 예를 들어 상수 질량, 평면, $g_k=0$에서 평균 법선 속도 0은 진입 속도와 반대인 이탈 속도와도 양립한다. 충격이 큰 삽입에는 충돌 시점 분할과 충격 법칙을 더 검증해야 한다.

## 3-Panda 패널 비교

동일한 65 mm 도구와 G/P/P 접촉, 동일한 9개 키프레임 중 이동 구간 1·2를 사용했다. 각 16스텝, 구간당 구형 팁 고착 32건이다. 기본 경로는 [1구간](../pmi-native/data/sylvester/planning.json)의 CI-DDP와 [2구간](../pmi-native/data/syl-refresh/planning.json)의 CI-DDP-refresh 해다. 새 식에 맞춰 기존 $q,v,\tau,p,h$에서 시작해 IPOPT의 limited-memory, monotone barrier로 제약 충족 문제를 풀었다. **목적함수를 0으로 놓은 실현 가능성 비교**다. 동일한 비용식을 사후 평가했으며 비용 최소화나 솔버 속도 우위를 주장할 수 없다. 두 구간 모두 접촉이 지정된 fixed-mode TO다.

| 최대값 또는 구간별 지표 | 1 기존 | 1 새 식 | 2 기존 | 2 새 식 |
|---|---:|---:|---:|---:|
| 중점 접선 속력 (mm/s) | 0.23214 | 2.04e−8 | 0.15398 | 1.88e−8 |
| 중점 법선 속력, 간격 보정 전 (mm/s) | 0.03138 | 4.86e−9 | 0.13923 | 8.87e−9 |
| 각 스텝 끝 접선 속력 (mm/s) | 4.65e−9 | 0.26067 | 5.12e−9 | 0.15786 |
| 점 접촉 일의 절댓값 (J) | 2.69e−4 | 1.95e−11 | 5.49e−4 | 3.45e−11 |
| 엄밀 투영 잔차 (N·s) | 1.87e−4 | 2.04e−11 | 1.54e−4 | 1.89e−11 |
| 종속 관절 위치와 적분 예측 차이 (rad) | 7.75e−5 | 2.83e−4 | 2.29e−4 | 8.49e−4 |
| 구간 길이 (s) | 4.5000 | 4.5261 | 4.5000 | 4.5142 |
| 운동 비용 | 0.48004 | 0.55885 | 0.47979 | 0.49041 |

[구간 1 검산](data/comparison1.json) · [구간 2 검산](data/comparison2.json) · [정지·하중 이관 0/5/6](data/dwell/planning.json)

기존 두 해는 기존 기준을 통과했지만 새 SCC 기준에서는 탈락했다. 새 두 해는 각각 9회, 19회 반복 후 독립 검사를 통과했다. 중점 접촉 일은 줄었지만 끝점 미끄럼과 종속 관절 재구성 오차가 증가했다. 종속 관절은 매 노드에서 접촉 폐쇄로 재구성하므로 모든 관절이 IJRR의 위치 갱신을 정확히 따르지는 않는다. 위의 표에는 적분 오차와 접촉 속도 오차를 따로 기록했다.

**실패 기록**도 남겼다. 공통 smooth 초기화로 운동 비용을 최소화한 CI-DDP-refresh는 [구간 1](data/ci-ddp/first-trial1.json)과 [구간 2](data/ci-ddp/trial2.json) 모두 곡률 보정에서 정지했다. 첫 시도는 물체 일 보정 수정 전이며, primal 잔차가 6.03e−12여도 dual 잔차는 107이었다. 두 번째는 primal 잔차도 7.21로 컸다. 별도로 [adaptive barrier를 쓴 구간 2의 실현 가능 해](data/adaptive-diagnostic.json)는 종속 관절 차이가 0.120 rad이고 운동 비용이 74.86으로 커 실행에 쓰지 않았다. 새 방식은 선택 옵션으로 유지했다.

### 같은 운동 비용을 다시 최소화한 경우

위 실현 가능성 시험과 동일한 초기 벡터에서 독립적으로 시작해 IPOPT의 정확한 라그랑지안 헤시안과 단조 장벽 갱신을 사용했다. 시간 간격, 힘, 관절 위치와 속도, 토크를 함께 다시 구했다. 실현 가능 해의 변수를 이어받지 않았다. 두 구간의 초기값 해시는 위 실현 가능성 시험과 동일하다.

| 지표 | [구간 1](data/optimized/comparison1.json) | [구간 2](data/optimized/comparison2.json) |
|---|---:|---:|
| 기존 운동 비용 | 0.48004211 | 0.47979365 |
| 새 운동 비용 | 0.48002288 | 0.47976989 |
| IPOPT 반복 횟수 | 26 | 28 |
| solver wall time (s) | 275.9 | 350.9 |
| 구간 준비·검산을 포함한 wall time (s) | 330.3 | 397.3 |
| 최대 primal 잔차 | 2.79e−10 | 1.45e−9 |
| 중점 접선 속력 최대 (mm/s) | 2.04e−12 | 1.13e−9 |
| 스텝 끝 접선 속력 최대 (mm/s) | 0.23393 | 0.15481 |
| 점 접촉 일 절댓값 최대 (J) | 1.36e−15 | 4.69e−13 |
| 종속 관절 위치와 적분 예측 차이 최대 (rad) | 2.21e−4 | 8.80e−4 |

두 구간의 운동 비용 합은 0.95983576에서 0.95979278로 0.0045% 감소했다. 솔버와 초기화가 다르고 공유 서버에서 다른 작업과 함께 측정했으므로 비용 차이나 연산시간으로 솔버의 우열을 판단할 수 없다. 2구간의 관절 재구성 차이는 초기 기록보다 커졌다. 실현 가능성 검사만으로 동작 품질을 판단하기 어려운 이유다.

## MuJoCo 검증 범위

모든 조건에서 9개 키프레임 전체를 실행하고 [공통 패널 기록](../realization/rerank/panel/full/result.json)에서 구간 1·2만 교체했다. 나머지 6구간은 같은 기록을 공유한다. 기존 질량 제곱근 계획, IPOPT 실현 가능 해와 새 운동 비용 최소화 해를 각각 구분한다. 모두 C++/Eigen `pmi_root_eigen`과 `hybrid_feedback`을 사용한다.

**미끄럼 측정**은 [실제 실행 기록 분석기](../../../tools/audit_pmi_slip.py)에서 수행한다. 충돌 검출점의 위치 차분에는 구름과 접촉 패치 이동이 섞이므로 각 스텝 시작의 접촉점 $x_k$가 가리키는 두 물질점을 각각 다음 자세로 옮긴다. $T_{s,k}$와 $T_{o,k}$는 측정한 구형 공구와 패널의 자세다. 공구는 시뮬레이션 관절 위치에서 MuJoCo 순기구학으로 복원한다.

$$
d_t=(I-n_kn_k^T)\left(T_{s,k+1}T_{s,k}^{-1}x_k-T_{o,k+1}T_{o,k}^{-1}x_k\right).
$$

$T x$는 점에 대한 강체 변환이다. 시간 구간은 두 계획이 모두 이동 구간 1·2 안에 있는 공통 구간 4–13 s다. 준비 2 s와 첫 정지 2 s는 제외한다. 시뮬레이션에서 법선력이 0.1 N을 넘는 스텝만 사용해 $\sum_k\|d_t\|$와 $\|d_t\|/h$의 분포를 구한다. 접촉이 끊긴 시간은 0 속도로 채우지 않고 표본 비율을 함께 보고한다. 이 값은 이산 자세로부터 추정한 물질점의 상대 이동량이다. 계획 접촉점의 $J_kw$나 최종 안착 오차와는 측정 대상이 다르다.

| MuJoCo 4.0.0, 1 ms | 기존 | 새 식 · 실현 가능성 | 새 식 · 운동 비용 최소화 |
|---|---:|---:|---:|
| 전체 실행 시간 (시뮬레이션 s) | 30.581 | 30.621 | 30.581 |
| 지그 안착 및 세 공구 릴리스 | 통과 | 통과 | 통과 |
| 지그가 인수한 최종 수직 하중 | 19.62 N | 19.62 N | 19.62 N |
| 파지 및 양쪽 지지 유지율 | 각각 100% | 각각 100% | 각각 100% |
| arm1 / arm2 팁 누적 미끄럼 (mm) | 0.06275 / 0.10683 | 0.06233 / 0.10447 | 0.06287 / 0.10678 |
| arm1 / arm2 팁 미끄럼 속력 RMS (mm/s) | 0.00703 / 0.01191 | 0.00698 / 0.01166 | 0.00705 / 0.01190 |
| 최대 패널 위치 오차 (mm) | 3.199 | 3.171 | 3.167 |
| 최종 패널 위치 오차 (mm) | 0.677 | 0.690 | 0.663 |
| 최종 회전 오차 (rad) | 0.000748 | 0.000677 | 0.000661 |
| 그리퍼 각 드라이버가 한계 2.5 N·m에 도달한 시간 | 12 ms | 12 ms | 12 ms |

[기존 실행](data/before/result.json) · [기존 미끄럼](data/before/slip.json) · [실현 가능 해 실행](data/after/result.json) · [실현 가능 해 미끄럼](data/after/slip.json) · [비용 최소화 실행](data/optimized/result.json) · [비용 최소화 미끄럼](data/optimized/slip.json)

세 기록의 컴파일 모델, 초기 자세, 제어기 설정과 시간 간격은 동일하다. 패널은 자유 물체로 물체 액추에이터, 자세 지정, 부착 구속을 쓰지 않았다. 접촉 유지율은 계획상 하중이 필요한 시간의 지표다. 별도로 미끄럼을 계산한 공통 9초에서는 두 팁 모두 9,000스텝 내내 측정 하중 조건을 충족했다. 세 실행 모두 예상하지 않은 하중 접촉이 보고되지 않았고 50 ms 간격의 렌치 한계 검사를 통과했다. 그리퍼의 두 구동 관절은 릴리스 구간에서 각각 12 ms 동안 한계에 도달했다.

**해석**은 한 조건당 한 번의 무외란 실행으로 제한한다. 새 운동 비용 최소화 해에서 계획의 중점 접촉 일은 감소했다. 실제 누적 미끄럼은 arm1에서 0.00012 mm 증가하고 arm2에서 0.00005 mm 줄어 차이가 작았다. 최종 위치 오차는 0.014 mm 감소했다. 이 결과로 성공률의 통계적 개선, 연속 시간의 전 구간 보장, 하드웨어 성능을 주장할 수 없다. 다음 비교는 미지 접촉 전환과 격자 세분화, 초기 자세·외란 변화 반복 실행, 릴리스 때의 그리퍼 구동 한계 순으로 진행한다.

## 재현

저장소 루트에서 Python 프로젝트 의존성, MuJoCo, C 및 C++17 컴파일러와 Eigen을 준비한다. 아래 명령은 새로운 출력 경로를 사용한다. 주 해석은 저장된 구간을 다시 검산하면 확인할 수 있다. 재최적화는 CPU와 메모리가 충분한 환경에서 순차 실행하는 편이 안전하다.

```bash
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
data=docs/validation/pmi-scc/data
dest=$(mktemp -d)
python tools/compare_pmi_contacts.py --verify --output "$data"
python tools/compare_pmi_contacts.py --verify --mode motion_cost --output "$data/optimized"
python tools/compare_pmi_contacts.py --mode feasibility --output "$dest/feasible"
python tools/compare_pmi_contacts.py --mode motion_cost --output "$dest/optimized"
python tools/benchmark_sequence.py --root docs/validation/realization/rerank --task panel \
  --backend ci-ddp-refresh --policy auto --budget 420 --update contact_pmi_scc \
  --indices 0 5 6 --output "$dest/dwell"

python tools/replay_pmi_contacts.py --output "$dest/before"
python tools/replay_pmi_contacts.py --output "$dest/after" --scc "$data"
python tools/replay_pmi_contacts.py --output "$dest/optimized-run" --scc "$data/optimized"
for plan in before after optimized-run; do
  python tools/audit_pmi_slip.py --run "$dest/$plan" --start 4 --stop 13 \
    --output "$dest/$plan/slip.json"
done
CT_TEST_EIGEN=1 python -m pytest -q tests/test_signorini.py tests/test_native_servo.py
```

[비교 도구](../../../tools/compare_pmi_contacts.py)는 저장된 경계 해시와 그리드를 확인하고 명시적으로 준 궤적의 시간 간격까지 초기값으로 쓴다. [재실행 도구](../../../tools/replay_pmi_contacts.py)는 선택한 두 구간의 조건과 메타데이터를 검증하고, 공통 실행기의 형상·동역학 검사와 MuJoCo 평가를 호출한다. 두 명령 모두 이 패널 비교를 재현하기 위한 도구다. 계획기의 접촉식은 시나리오 이름과 무관하게 `transition.configuration_update`로 선택한다. 박스·가구 조립은 설정 로딩까지 검사했다. 새 옵션으로 두 작업의 물리 성공률을 확인한 기록은 없다.
