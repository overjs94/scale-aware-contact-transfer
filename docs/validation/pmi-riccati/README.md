# 관절 PMI 패널 과제의 CI-DDP 수렴 검증

[이전 비교](../pmi-stagewise/README.md) · [솔버](../../../src/contact_transfer/proximal_riccati.py) · [공통 내부점 반복](../../../src/contact_transfer/implicit_ddp.py) · [초기 선형계 검산](../../../tools/audit_riccati.py)

3-Panda 패널의 **이동 세 구간과 안착 한 구간 모두 엄격 수렴과 독립 검산을 통과했다.** 네 구간을 한 번씩 푸는 데 든 합산 CPU 시간은 두 번 측정한 평균으로 IPOPT보다 23.0% 짧았다. MuJoCo에서 패널이 안착하고 세 공구가 모두 분리됐다. 안착 CITO 단독의 시간 차이는 두 실행에서 방향이 달랐다.

실험 옵션은 `SolverSettings(interval_backend='ci-ddp-merit', interval_derivatives='stagewise')`이다. 기본 솔버는 IPOPT다. [CPU 시간 비교](#cpu-시간-반복-측정) · [물리 실행](#mujoco-물리-실행) · [재현](#재현)

## 수렴이 깨진 위치

기존 CI-DDP는 1번 이동에서 65회 후 최적성 잔차가 0.299였다. 4번 안착에서는 두 번째 방향을 계산할 때 곡률 보정에 실패했다. 두 구간 모두 초기 등식 야코비안 $E$의 행은 1,246개다. 최소 특이값은 각각 $5.19\times10^{-6}$, $1.32\times10^{-5}$였다. 초기 등식 전체는 행이 선형 독립이다. 각 단계에서 소거하는 작은 블록의 조건수는 별도로 확인해야 한다.

|구간|$\kappa_2(E)$|각 행의 최대 절댓값으로 나눈 후|기존 최초 방향의 $\lambda$|기존 최적성 잔차|새 최적성 잔차|새 등식 잔차, 이동항 제외|
|---|---:|---:|---:|---:|---:|---:|
|[1 이동](data/metric1.json)|1.80e9|1.87e6|1e4|4.27e7|2.00e−11|4.16e−6|
|[4 안착](data/metric4.json)|3.84e8|7.37e5|1e5|3.23e7|1.84e−11|3.07e−6|

진단은 기존 CI-DDP의 첫 반복에서 부등식 슬랙을 소거한 직후의 [1번](data/linearization1.npz)과 [4번](data/linearization4.npz) 입력을 사용한다. 같은 $W,g,E,e$와 같은 원변수 정칙화 $\lambda$를 썼다. 기존 방향의 등식 잔차는 각각 1.89e−12와 3.85e−12로 작았지만, 복원한 승수로 계산한 최적성 식의 오차가 컸다. 이 관측만으로 특정 행이나 물리식이 원인이라고 단정할 수 없다. 새 방식에는 승수 이동항이 있어 선형계가 약간 다르다. 표의 마지막 열은 이 이동항을 뺀 원래 등식의 오차다. 이 진단용 한 스텝은 최종 해로 사용할 수 없다.

## 수식과 구현

Riccati 계산과 장벽을 바꾼 비교 옵션은 `SolverSettings(interval_backend='ci-ddp-prox', interval_derivatives='stagewise')`이다. 이 저장소의 내부점 DDP와 SciPy 선형대수를 사용한다. 실패하면 해당 구간을 거절한다. IPOPT 기본 설정, 기존 CI-DDP, 접촉 모드 분류 및 동역학은 유지했다.

슬랙과 부등식 승수를 소거한 방향을 $d$, 등식 승수의 증분을 $p$라 하자. $W$는 라그랑지안 헤시안과 장벽 곡률의 합이고 $g$는 소거한 잔차가 포함된 기울기다.

$$
\begin{bmatrix}W+\lambda I&E^\top\\E&-\delta I\end{bmatrix}
\begin{bmatrix}d\\p\end{bmatrix}=-\begin{bmatrix}g\\e\end{bmatrix},
\qquad \delta=10^{-10}.
$$

각 단계의 미지수 $w_k$에는 입력, 접촉 변수와 다음 상태가 들어간다. 첫 단계는 시작 상태도 포함한다. 다음 단계의 가치함수 곡률을 더한 뒤 국소 블록을 $K_k$, 현재 상태와의 결합을 $B_k$라 두면 다음과 같다.

$$
K_k=\begin{bmatrix}H_{ww}+\lambda I&E_w^\top\\ E_w&-\delta I\end{bmatrix},
\quad B_k=\begin{bmatrix}H_{wx}\\ E_x\end{bmatrix},
\quad
\begin{bmatrix}w_k\\p_k\end{bmatrix}
=a_k+F_k d_{x,k},\qquad
K_k[a_k\ F_k]=-[b_k\ B_k].
$$

공유 상태의 대각 블록은 앞 단계에 한 번만 넣는다. 뒤에서 앞으로 $B_k^\top F_k$와 $B_k^\top a_k$를 전달하고 순방향에서 상태와 승수를 복원한다. 각 블록은 대칭 Ruiz 평형화를 세 번 적용한다. $D_{ii}=1/\sqrt{\max_j|K_{ij}|}$로 $K\leftarrow DKD$를 반복한다. 음의 고유값 개수는 해당 단계의 등식 수와 같아야 하고 나머지는 양수여야 한다. 조건을 만족하지 않으면 $\lambda$를 늘린다.

원 단위의 두 잔차를 다시 계산하고 같은 LU 인수를 재사용해 최대 세 번 보정한다. 승수 이동항은 방향 계산에만 사용한다. 초기 장벽 계수는 1e−7로 두어 초기 슬랙 하한 1e−7에서 일반 부등식의 초기 승수가 1을 넘지 않게 했다. 시간 하한은 기존 목적함수 기울기 초기화를 유지한다. 폭이 좁은 양측 부등식에서도 장벽 계수 하한은 1e−9로 둔다. 이 설정과 선형계 변경을 함께 평가했으므로 각각의 기여도를 따로 추정하지 않았다.

### 선 탐색에서 채택할 슬랙을 평가하기

2번 이동에서는 원변수와 승수를 함께 풀어도 65회 후 제약 잔차가 3.22e−6으로 남아 거절됐다. [실패 기록](data/prox/comparison2.json)에는 마지막 반복만 있고, 실행용 궤적은 저장하지 않았다. 선 탐색이 제약 $c(x)\le0$에 대해 선형화한 슬랙 $\hat s=s+\alpha d_s$로 점수를 매긴 뒤, 갱신 때는 충분히 내부에 있는 제약의 슬랙을 $-c(x+\alpha d)$로 다시 계산하고 있었다. 그 결과 실제로는 채택하지 않을 슬랙의 오차가 감점에 포함됐다.

최종 옵션은 **`ci-ddp-merit`**이다. $x_t=x+\alpha d$에서 시험 슬랙과 채택 슬랙을 일치시킨다. 다음 식의 $\varepsilon$은 기존 갱신의 내부 여유로, 양측 폭이 2e−7보다 작은 부등식이 있으면 1e−6, 그 외에는 1e−10이다. $\mu$는 장벽 계수, $\pi$는 등식 및 슬랙 잔차에 곱하는 페널티다.

$$
s_{t,i}=\begin{cases}
-c_i(x_t) & c_i(x_t)<-\varepsilon,\\
\hat s_i & \text{otherwise},
\end{cases}
\quad
\Phi(x_t,s_t)=f(x_t)-\mu\sum_i\log s_{t,i}
+\pi\left(\|e(x_t)\|_1+\|c(x_t)+s_t\|_1\right).
$$

이 변경은 선 탐색에서 시험점을 비교하는 방식에만 적용된다. 슬랙 양수 조건, 최적성 검사, 비완화 마찰·상보성 검산을 유지했다. 최종 네 구간은 모두 별도의 KKT 복구 단계 없이 엄격 수렴했다. 유한한 허용오차에서의 국소 정지점이며 전역 최적성은 보장하지 않는다.

## 비교 조건과 범위

- 3-Panda 패널 과제의 9개 키프레임 중 1~4번 전이를 직접 풀었다. 각 구간은 16개 셀이다. 1~3번은 접촉 모드가 정해진 TO이고 4번은 지그 후보 4개 × 16셀의 반력을 결정하는 restricted CITO다. 앞단의 접촉 수축, 접촉 유형 선택과 키프레임 최적화는 이 비교에서 고정했다.
- 기존 IPOPT와 같은 중심형 관절 PMI, 동일한 목적함수, 초기 벡터, 끝점, [스텝별 정확 미분](../pmi-stagewise/README.md), AD 방향 상한 16, 단일 BLAS 스레드를 사용했다. 반복 상한은 65회이고 솔버 내부 CPU 예산은 420초다. 장벽 및 선 탐색 전략은 솔버마다 다르다.
- 엄격 판정은 원 단위 제약 위반, 슬랙 등식 오차, 최적성 잔차와 상보성의 최댓값이 1e−6 이하일 때다. 비교 옵션에는 기존 허용 종료도 유지했다. CI-DDP에서 이는 8회 연속 제약·슬랙 1e−6 이하, 최적성·상보성 1e−4 이하, 비용 변화 1e−6 이하를 뜻한다. 두 기준 모두 저장 전 비완화 접촉 검사를 거치며, 저장 후 독립 동역학·접촉 검사를 다시 수행한다.
- 수치는 그래프와 스텝별 미분 준비를 포함한 프로세스 CPU 시간이다. 모델 로딩, 전사, 독립 검산, 제어기 준비 및 물리 실행은 별도다. 여러 프로세스가 CPU를 공유했으므로 각 JSON에 경과 시간도 남겼다. 합산 CPU 시간은 병렬 작업의 경과 시간과 다르다.

## 비교 옵션의 효과

선형계 및 장벽 변경에 선 탐색 수정을 더한 순서다. 기본 CI-DDP에는 같은 스텝별 미분으로 측정해 둔 두 구간만 표시한다. 각 칸은 솔버 CPU 초와 종료 상태다.

| 구간 | 기존 CI-DDP | `ci-ddp-prox` | `ci-ddp-merit` 1차 |
|---|---:|---:|---:|
| 1 | [200.35 · 반복 한도](../pmi-stagewise/data/ddp-stagewise/comparison1.json) | [137.39 · 허용 수렴](data/prox/comparison1.json) | [67.69 · 엄격 수렴](data/comparison1.json) |
| 2 | 미측정 | [217.76 · 반복 한도](data/prox/comparison2.json) | [88.92 · 엄격 수렴](data/comparison2.json) |
| 3 | 미측정 | [70.80 · 엄격 수렴](data/prox/comparison3.json) | [73.56 · 엄격 수렴](data/comparison3.json) |
| 4 | [46.5 · 곡률 보정 실패](../pmi-stagewise/data/ddp-stagewise/comparison4.json) | [127.98 · 엄격 수렴](data/prox/comparison4.json) | [101.34 · 엄격 수렴](data/comparison4.json) |

실패까지 걸린 시간은 속도비 계산에서 제외했다. 선 탐색을 바꾼 뒤 3번은 한 번 더 반복해 시간이 소폭 늘었다. 안착에서 초기 선형계 진단용 정칙화는 1e5였고, 새 알고리즘의 실제 23회 반복 중 가장 큰 원변수 정칙화는 1e−5였다.

### 동일한 문제에서 목적함수와 잔차

| 구간 | IPOPT 반복 | 새 CI-DDP 반복 | IPOPT 비용 | 새 CI-DDP 비용 | 상대 변화(ppm) | 원변수 위반 | 최적성 잔차 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 1 | 27 | 20 | 0.480021078 | 0.480020652 | −0.89 | 2.75e−9 | 7.36e−7 |
| 2 | 29 | 20 | 0.479835160 | 0.479836769 | +3.35 | 3.01e−11 | 4.95e−8 |
| 3 | 36 | 17 | 0.570068397 | 0.570069355 | +1.68 | 1.71e−10 | 1.05e−7 |
| 4 | 29 | 23 | 0.384134462 | 0.384118081 | −42.64 | 9.33e−13 | 1.68e−7 |

마지막 두 열은 새 CI-DDP의 종료 시점 값이다. 비용 합은 IPOPT 1.914059097, 새 CI-DDP 1.914044857이다. 2·3번에서는 비용이 늘었으며, 합산 차이를 과제 성공률 차이로 해석하지 않는다. 독립 검산에서 네 구간의 최대 운동량 잔차는 2.75e−9, 일 평형 오차는 4.43e−11 J 미만이었다. 안착의 비완화 Signorini–Coulomb 투영 잔차는 1.31e−6 N·s로 한계 2e−6 N·s의 약 66%다.

### CPU 시간 반복 측정

IPOPT의 1차는 기존 스텝별 미분 기록이고 2차는 이번 재실행이다. 새 CI-DDP는 이번에 두 번 실행했다. 모두 Python 3.12 환경에서 CasADi 3.7.2를 사용했다. 이번 작업 환경의 NumPy는 2.3.5, SciPy는 1.17.0이다. 동일한 솔버의 두 실행에서 각 구간의 반복 수와 결정변수 배열이 일치했다. 비교 전 [검사 코드](../../../tests/test_pmi_riccati_records.py)에서 초기 벡터·끝점·보관 초기값의 해시와 문제 크기 및 선택된 솔버를 대조한다.

| 구간 | IPOPT 1차 s | IPOPT 2차 s | 새 CI-DDP 1차 s | 새 CI-DDP 2차 s | 평균 시간비 IPOPT / CI-DDP |
|---|---:|---:|---:|---:|---:|
| 1 | [92.94](../pmi-stagewise/data/stagewise/comparison1.json) | [104.33](data/ipopt/comparison1.json) | [67.69](data/comparison1.json) | [90.63](data/repeat/comparison1.json) | 1.25 |
| 2 | [112.97](../pmi-stagewise/data/stagewise/comparison2.json) | [121.99](data/ipopt/comparison2.json) | [88.92](data/comparison2.json) | [84.79](data/repeat/comparison2.json) | 1.35 |
| 3 | [132.50](../pmi-stagewise/data/stagewise/comparison3.json) | [121.73](data/ipopt/comparison3.json) | [73.56](data/comparison3.json) | [85.99](data/repeat/comparison3.json) | 1.59 |
| 4 | [126.99](../pmi-stagewise/data/stagewise/comparison4.json) | [141.31](data/ipopt/comparison4.json) | [101.34](data/comparison4.json) | [142.48](data/repeat/comparison4.json) | 1.10 |
| 합계 | 465.40 | 489.35 | 331.52 | 403.88 | **1.30** |

네 구간 합계의 산술평균은 477.38초에서 367.70초로 23.0% 줄었다. 고정 모드 세 구간의 기여가 크다. 안착 CITO 단독 평균은 134.15초에서 121.91초로 줄었으나 2차에는 새 CI-DDP가 1.17초 더 걸렸다. 두 번의 측정과 병행 작업 부하로는 속도 차이의 통계적 유의성을 판단하기 어렵다. 3배 가속 목표는 달성하지 못했다.

## MuJoCo 물리 실행

[IPOPT 보관 실행](../pmi-stagewise/data/all-moving/result.json)과 [이번 CI-DDP 실행](data/replay/result.json)은 같은 3-Panda 장면, 초기 자세, 제어기 및 1 ms 스텝을 사용했다. 두 구형 팁은 길이 65 mm이고 그리퍼는 2F-85다. 제어기는 C++/Eigen의 `pmi_root_eigen` 토크 예측과 힘 피드백을 사용하고 0.12초에 걸쳐 그리퍼를 연다. MuJoCo 4.0.0의 물리 스텝은 그대로 사용한다. 물체에는 자유 루트가 하나 있고, 강제 자세 입력, 물체 구동기, 물체 등식 구속 또는 부착 장치가 없다.

두 계획 모두 8개 전이 중 1~4번만 해당 솔버로 풀고 0·5·6·7번은 [같은 보관 해](../pmi-centered/data)로 고정했다. 따라서 실행 기록의 솔버 표기는 `mixed`다. 총 30.581초를 실행했고 양쪽 모두 지그 수직 반력이 물체 무게 19.62 N을 지탱한 뒤 세 공구가 분리됐다.

| 지표 | IPOPT 계획 | 새 CI-DDP 계획 |
|---|---:|---:|
| 안착 및 전체 릴리스 | 성공 1/1 | 성공 1/1 |
| 위치 오차 최댓값 | 3.339 mm | 3.404 mm |
| 최종 위치 오차 | 0.665 mm | 0.689 mm |
| 최종 회전 오차 | 0.0404° | 0.0358° |
| 하중이 필요한 구간의 접촉 유지율 G / P / P | 100 / 100 / 100% | 100 / 100 / 100% |
| 무하중 인계 포함 접촉률 G / P / P | 100 / 86.22 / 86.25% | 100 / 86.23 / 86.25% |
| 좌·우 팁 누적 미끄러짐, 4~13초 | [0.0619 / 0.1065 mm](../pmi-stagewise/data/all-moving/slip.json) | [0.0619 / 0.1067 mm](data/replay/slip.json) |
| 최소 구동기 토크 여유 | 1.426 N·m | 1.427 N·m |
| 토크 한계 이벤트 | 0 | 0 |

팁의 하중 판정은 계획 법선력 0.1 N 초과, 그리퍼는 계획된 파지 유지 구간이다. 팁이 지그로 하중을 넘긴 뒤 떨어지는 시간도 두 번째 접촉률의 분모에 포함된다. 미끄러짐은 9,000개 셀에서 측정한 접촉점의 접선 상대 이동량을 누적했다. 최종 위치 오차는 0.024 mm 증가했다. 각 계획을 한 번씩 실행했으므로 이 결과로 성공률이나 외란 강건성의 차이를 추정할 수 없다. 1 ms는 시뮬레이션 간격이며 실시간 제어 성능은 이 시험에서 측정하지 않았다.

## 재현

저장소 루트에서 프로젝트의 시뮬레이션 및 검증 의존성을 설치한 환경으로 실행한다. [기존 비교 절차](../pmi-stagewise/README.md)와 같이 MuJoCo, CasADi 및 C++17/Eigen을 사용한다. 솔버는 각 프로세스에서 하나만 실행한다. 같은 CPU에서 반복 측정할 때는 백그라운드 부하도 통제해야 한다.

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
data=docs/validation/pmi-riccati/data
old=docs/validation/pmi-centered/data
tmp=$(mktemp -d)
opts=(--scheme contact_pmi_scc_centered --mode motion_cost --derivatives stagewise --max-num-dir 16)
python tools/audit_riccati.py "$data/linearization1.npz" --reg 1e4 --spectra
python tools/audit_riccati.py "$data/linearization4.npz" --reg 1e5 --spectra
python -m pytest -q tests/test_implicit_ddp.py tests/test_pmi_riccati_records.py

# 보관된 해를 새로 검산한다.
python tools/compare_pmi_contacts.py "${opts[@]}" --verify --backend ci-ddp-prox \
    --indices 1 3 4 --output "$data/prox"
python tools/compare_pmi_contacts.py "${opts[@]}" --verify --backend ci-ddp-merit \
    --indices 1 2 3 4 --output "$data"

# 새 해를 구한다. 비교 옵션의 2번 거절은 예상한 실패다.
for solver in ipopt ci-ddp-merit ci-ddp-prox; do
    for k in 1 2 3 4; do
        python tools/compare_pmi_contacts.py "${opts[@]}" --backend "$solver" \
            --indices "$k" --output "$tmp/$solver-$k"
    done
done

# 새 CI-DDP 결과로 네 이동 구간을 모두 교체한다.
mkdir "$tmp/plan"
cp "$old"/interval{0,5,6,7}.npz "$tmp/plan/"
for k in 1 2 3 4; do
    cp "$tmp/ci-ddp-merit-$k/interval$k.npz" "$tmp/plan/" || exit 1
done
python tools/replay_pmi_contacts.py --scc "$tmp/plan" --all-intervals \
    --scheme contact_pmi_scc_centered --release-duration .12 --output "$tmp/replay"
python tools/audit_pmi_slip.py --run "$tmp/replay" --start 4 --stop 13 \
    --output "$tmp/replay/slip.json"
```

저장된 계획을 그대로 실행할 때는 이동 구간의 복사 원본만 `"$data/interval$k.npz"`로 바꾼다. 독립 검산에 실패한 구간을 다른 솔버 결과로 채우지 않는다.

## 관련 방법과 한계

- [ProxDDP 및 CALIPSO와의 관계](../transition-65/protocol.md)와 [공개 구현 비교 계획](../../open-solver-plan.md)에서 단계별 원·쌍대 소거와 관성 검사를 참고했다. 이번 옵션은 이 프로젝트가 구현한 내부점 반복과 SciPy를 사용한다. 외부 ProxDDP나 CALIPSO 패키지 자체의 속도를 측정한 결과로 인용할 수 없다.
- 이번 측정은 같은 패널의 저장 초기값을 사용했다. 개발 중 1·4번과 정체가 나타난 2번의 잔차를 보고 알고리즘을 조정했다. 이 네 구간은 독립적인 일반화 표본이 아니다. 미관측 물체, 다른 초기값, 이동 베이스와 외란은 별도 검증이 필요하다.

## 검증 기록과 다음 확인 사항

관련 시험은 전체 구간 방향미분 검사와 Eigen 제어기 시험을 켜고 실행했다. 중복 없이 293개가 통과했고 선택 의존성인 Aligator 브리지와 QDLDL이 없어 관련 시험 네 개는 건너뛰었다. 기존 장면 변환에서 오일러각 특이점 경고 여섯 건이 있었다. 두 팔 키프레임, 고정 자세 렌치 여유, Panda 제어 및 세 팔 수축 접촉 예제도 실행했다.

다음 검증에서는 안착 구간의 미분 평가, Riccati 분해 및 선 탐색 시간을 격리하고 같은 조건으로 여러 번 측정한다. 그 뒤 박스와 가구 조립, RB5와 RBY1에 같은 설정을 적용해 별도의 검증 표본을 확보해야 한다. 기본 솔버 변경과 실제 로봇 적용은 이번 결과의 범위 밖이다.
