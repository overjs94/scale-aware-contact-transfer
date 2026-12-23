# 관절 PMI의 암시적 미분과 안착 CITO 속도

[구현](../../../src/contact_transfer/stage_derivatives.py) · [관절 방정식](../../../src/contact_transfer/discretization.py) · [미분 검사](../../../tests/test_stage_derivatives.py) · [이전 CI-DDP 비교](../pmi-riccati/README.md)

3-Panda 패널 안착에서 기존 미분을 `implicit-sx`로 바꿨을 때 평균 CPU 시간은 CI-DDP에서 **110.17초 → 37.60초**, IPOPT에서 **139.66초 → 44.09초**로 줄었다. 각 조건을 두 번 측정했다. CI-DDP로 다시 푼 네 구간을 포함한 30.581초 MuJoCo 실행은 안착과 릴리스까지 통과했다. **CI-DDP의 평균 가속은 2.93배로 목표인 3배에 조금 못 미쳤다.**

## 무엇을 변경했나

중심형 관절 PMI를 사용하는 이동 구간에 `implicit-sx` 미분 옵션을 추가했다. 솔버는 독립적으로 선택한다. 적용 범위는 고정 베이스의 스칼라 관절과 자유 물체를 포함한 `contact_pmi_scc_centered` 전사다. 기존 기본값과 접촉 후보, 동역학, 목적함수, 제어기는 유지했다. 부유 베이스 로봇의 전신 동역학은 이 옵션의 지원 범위에서 제외된다.

```python
from contact_transfer.optimization import SolverSettings

settings = SolverSettings(interval_backend="ci-ddp-merit", interval_derivatives="implicit-sx")
```

위 코드는 옵션 선택 예시다. 아래 비교에는 실험용 공통 설정에서 허용오차와 시간 예산을 적용했다. IPOPT를 쓰려면 `interval_backend="ipopt"`를 선택한다. CLI의 `--interval-derivatives implicit-sx`와 실험 도구의 `--derivatives implicit-sx`도 같은 설정을 사용한다. 중심형이 아닌 이산화 방식과의 조합은 명시적으로 거절한다.

### 방정식

한 셀의 입력은 $z=(q_k,q_{k+1},v_k,v_{k+1},h)$다. 팔마다 관성행렬의 대칭 양의 정부호 제곱근 $R_k, R_{k+1}$와 관절 중점 속도 $w$를 원래의 계산으로 구한다. $\operatorname{pack}$은 CasADi 열 우선 순서로 상삼각 성분을 모은다. 보조 변수 $y$에는 두 제곱근의 독립 성분과 $w$를 팔마다 모은다.

$$
B=\tfrac12(R_k+R_{k+1}),\qquad
G(z,y)=
\begin{bmatrix}
\operatorname{pack}(R_k^2-M(q_k))\\
\operatorname{pack}(R_{k+1}^2-M(q_{k+1}))\\
Bw-\tfrac12(R_kv_k+R_{k+1}v_{k+1})
\end{bmatrix}=0 .
$$

미분할 때만 내부 방정식 $G$를 노출한다. NLP의 변수나 제약은 늘어나지 않는다. $G_y$는 대각 블록에 두 개의 Sylvester 연산자 $X\mapsto RX+XR$와 $B$를 갖는다. 양의 정부호 관성행렬에서 이 연산자들은 가역이다. 고유값이 겹쳐도 고유벡터의 미분은 필요하지 않다.

셀 출력 $F$는 물체를 포함한 계의 동역학 충격량과 중점 속도다. 상위 라그랑지안에서 전달된 가중치를 $\lambda$라 하면 두 선형계를 CSparse로 푼다.

$$
G_yY=-G_z,\qquad T=\begin{bmatrix}I\\Y\end{bmatrix},
\qquad G_y^\top\eta=-F_y^\top\lambda .
$$

$$
D_z F(z,y(z))=[F_z\ F_y]T,\qquad
\mathcal L=\lambda^\top F+\eta^\top G,
\qquad
\nabla_z(\lambda^\top F(z,y(z)))=\mathcal L_z,
\qquad
\nabla^2_z(\lambda^\top F(z,y(z)))=T^\top \mathcal L_{(z,y)(z,y)}T .
$$

마지막 식의 편미분에서는 $\lambda,\eta$를 고정한다. CasADi SX로 셀 내 편미분을 만들고, 외부 접촉식과 비용은 중점 출력을 독립 입력으로 바꾼 뒤 공통 부분식을 제거한다. 이후 [기존 체인 룰](../pmi-stagewise/README.md)로 공유 노드, 비선형 접촉 좌표와 가변 시간 간격의 곡률까지 합성한다. 제곱근 자체의 계산, 영속도 근처의 에너지 보정 분기, 비완화 접촉 판정은 원래 방식을 따른다.

### 미분 검증

- Panda, RB5-850E, UR5e의 정지 및 이동 표본에서 내부 방정식 잔차, 출력값, 야코비안, 가중 기울기와 헤시안을 기존 자동미분과 대조했다.
- RB5와 Panda를 같이 둔 자유 힌지 박스와 다물체 가구 조립은 셀 단위로 수동 저항과 속도 의존 외력의 교차 미분을 대조했다. 이 시험에는 키프레임 최적화나 물리 실행이 포함되지 않는다.
- 3-Panda 패널 1·4번 구간의 전체 전사에서 임의 방향 2개씩 제약값, 야코비안 곱과 라그랑지안 헤시안 곱을 직접 자동미분한 결과와 대조했다. 절대 허용오차 2e−8, 상대 허용오차 2e−9를 적용했다. 이 검사는 특정 표본에서의 검산이며 접촉 전환 경계의 매끄러움을 보장하지 않는다.

## 안착 비교 조건

패널 4번 구간은 지그 후보 4개 × 16셀의 접촉 반력이 미정인 restricted CITO다. 결정변수 1,976개, 제약 행 3,662개다. [입력 및 결과 검사](../../../tests/test_pmi_implicit_sx_records.py)에서 보관된 초기 궤적과 전사한 초기 벡터, 끝점의 SHA-256을 각각 확인했다. 스텝 수, 초기값, 목적함수, 정확 헤시안, AD 방향 상한 16, 65회 반복 한도, 솔버 내부 CPU 예산 420초, 독립 검산 허용오차 2e−6을 고정했다.

각 솔버에 CPU 하나를 지정하고 BLAS 스레드를 1개로 제한했다. 각 측정은 새 프로세스에서 시작했다. A는 기존 미분 후 새 미분, B는 반대 순서다. 솔버 두 개는 별도 CPU에서 병행했다. 프로세서와 메모리 자원을 공유하는 환경이며 전용 호스트나 실시간 시스템은 아니다. 프로세스 CPU 시간에는 미분 그래프 준비가 포함된다. 모델 로드, 목적함수·제약 전사, 저장 후 독립 검산, 제어기 준비와 물리 실행은 별도다.

### 측정 결과

| 솔버 | 미분 | A CPU 초 | B CPU 초 | 평균 CPU 초 | 평균 경과 초 | 반복 | 비용 |
|---|---|---:|---:|---:|---:|---:|---:|
| CI-DDP | 기존 stagewise | [105.17](data/ddp-a-stagewise/comparison4.json) | [115.17](data/ddp-b-stagewise/comparison4.json) | 110.17 | 112.13 | 23 | 0.3841180810 |
| CI-DDP | implicit-sx | [38.55](data/ddp-a-implicit-sx/comparison4.json) | [36.65](data/ddp-b-implicit-sx/comparison4.json) | 37.60 | 38.25 | 23 | 0.3841180810 |
| IPOPT | 기존 stagewise | [105.79](data/ipo-a-stagewise/comparison4.json) | [173.54](data/ipo-b-stagewise/comparison4.json) | 139.66 | 141.70 | 29 | 0.3841344618 |
| IPOPT | implicit-sx | [44.38](data/ipo-a-implicit-sx/comparison4.json) | [43.81](data/ipo-b-implicit-sx/comparison4.json) | 44.09 | 44.62 | 30 | 0.3841344636 |

- CI-DDP는 이 저장소의 `ci-ddp-merit`이다. 같은 솔버 안에서 평균 CPU 시간비는 **2.93배**다. A는 2.73배, B는 3.14배였다. 두 번 모두 23회에 엄격 수렴했으며 비용 차이는 1e−15 미만이었다.
- IPOPT는 평균 CPU 시간비가 **3.17배**였다. A는 2.38배, B는 3.96배로 분산이 크다. 기존 미분의 B에서는 그래프 준비만 60.86초가 걸렸다. A의 준비 시간은 25.08초였다. 측정치 두 개로 그 차이의 원인을 특정하기 어렵다. 새 미분에서 반복 횟수는 1회 늘었고 비용이 1.84e−9 증가했다.
- 두 솔버 모두 새 미분을 쓸 때 CI-DDP는 IPOPT보다 평균 CPU 시간이 14.7% 짧았다. 솔버와 미분을 동시에 바꾼 시간비를 CI-DDP 알고리즘 자체의 가속으로 해석하면 안 된다. 모든 안착 해는 독립 검산을 통과했다.

### CI-DDP에서 줄어든 계산

| 단계 | 기존 평균 CPU 초 | 새 평균 CPU 초 |
|---|---:|---:|
| 미분 함수 준비 | 38.17 | 19.85 |
| 기울기와 야코비안 | 11.69 | 2.94 |
| 라그랑지안 헤시안 | 53.84 | 10.83 |
| 방향 계산, Riccati 분해·전후진·보정 포함 | 2.37 | 2.04 |
| 선 탐색 | 0.94 | 0.57 |
| 기타 조립과 초기화 등 | 3.16 | 1.37 |

선 탐색에는 시험점 평가와 그 안에서 일어나는 복구 계산이 포함된다. 방향 계산은 곡률 보정에 따른 재시도까지 포함한다. 이 시험에서 Riccati 분해 알고리즘은 동일하다. 주요 절감은 헤시안 평가와 미분 함수 준비에서 나왔다. 새 방식의 준비 시간이 전체의 약 53%를 차지한다. 이후에는 같은 모델과 전사를 반복해서 풀 때 미분 함수를 안전하게 재사용할 수 있는지 검증할 가치가 있다. 이 수치에는 재사용으로 인한 이득을 넣지 않았다.

## 3-Panda 패널 전체 실행

9개 키프레임을 연결하는 8개 전이 중 [1](data/ddp-a-implicit-sx/comparison1.json)·[2](data/ddp-a-implicit-sx/comparison2.json)·[3](data/ddp-a-implicit-sx/comparison3.json)번은 모드가 고정된 TO, [4번](data/ddp-a-implicit-sx/comparison4.json)은 안착 CITO다. 이 네 구간을 새 미분과 CI-DDP로 풀어 모두 엄격 수렴과 독립 검산을 통과했다. 나머지 0·5·6·7번은 [같은 보관 해](../pmi-centered/data)를 사용했다. 앞단의 접촉 수축, 유형 배치와 키프레임은 고정했다.

| 구간 | CPU 초 | 반복 | 비용 |
|---|---:|---:|---:|
| 1 | 33.07 | 20 | 0.4800206522 |
| 2 | 34.83 | 20 | 0.4798367689 |
| 3 | 29.87 | 17 | 0.5700693552 |
| 4, A | 38.55 | 23 | 0.3841180810 |
| 합계 | **136.32** | 80 | 1.9140448572 |

이 합계는 한 번씩 측정한 값이다. 안착만 두 번 측정했다. [기존 CI-DDP 해](../pmi-riccati/data)와 비교한 네 구간의 최대 토크 차이는 6.55e−10 N·m 미만이었다. 독립 검산에서 최대 운동량 잔차는 2.75e−9, 일 평형 오차는 4.43e−11 J 미만이었다. 안착의 비완화 Signorini–Coulomb 투영 잔차는 1.31e−6 N·s로 기존과 같으며 허용 한계 2e−6 N·s의 약 66%다.

### 자유 패널의 MuJoCo 검증

[기존 실행](../pmi-riccati/data/replay/result.json)과 [새 실행](data/replay/result.json)의 컴파일된 모델, 초기 자세, 접촉 설정 및 제어기 구성이 동일한지 확인했다. 두 개의 65 mm 구형 팁과 2F-85 그리퍼를 사용했다. 패널에 자세 명령이나 부착 구속을 주지 않았다. MuJoCo가 1 ms 간격으로 30.581초 동안 접촉과 물체 운동을 적분했다. 세 팔의 제어기는 반력 피드포워드와 힘 피드백, C++/Eigen 관절 PMI 토크 예측을 사용했고 릴리스 시간은 0.12초였다.

| 측정량 | 기존 CI-DDP | implicit-sx CI-DDP |
|---|---:|---:|
| 지그 안착 및 전 공구 릴리스 | 성공 | 성공 |
| 최종 위치 오차 (mm) | 0.68867 | 0.68859 |
| 최종 회전 오차 (°) | 0.03581 | 0.03582 |
| 지그의 최종 수직 반력 (N) | 19.62 | 19.62 |
| 최소 구동 토크 여유 (N·m) | 1.42703 | 1.42701 |
| 토크 한계 위반 (건) | 0 | 0 |
| 세 공구의 계획된 접촉 유지율 | 각 100% | 각 100% |
| 두 지지 팁의 누적 미끄럼 (mm) | [0.06194 / 0.10666](../pmi-riccati/data/replay/slip.json) | [0.06205 / 0.10662](data/replay/slip.json) |

미끄럼은 4~13초 사이 법선 하중 0.1 N 이상인 표본에서 계산했다. 두 팁 모두 9,000개 표본 전부가 해당한다. 지그가 패널 중량 19.62 N을 지지했다. 이 비교는 같은 명목 조건에서 각 계획을 한 번씩 실행한 결과다. 성공 확률, 외란 강건성, 전 형상 충돌 회피나 하드웨어 성능은 이 자료로 판단할 수 없다. IPOPT 비교는 안착 구간 최적화와 독립 검산까지 수행했다.

### 검증 범위와 다음 단계

- 관련 테스트 312건 중 중복 없이 308건이 통과했다. 전체 구간 미분 검사 4건은 별도 활성화해 통과했다. Aligator 연동 2건과 QDLDL 2건은 의존성이 없어 건너뛰었다. 기존 URDF 인터페이스의 오일러각 변환에서 짐벌 록 경고 6건이 발생했다.
- 다음에는 미분 함수 생성 비용을 줄이기 위해 그래프의 재사용 조건과 무효화 조건을 검증한다. 이를 평가할 때에는 첫 실행과 반복 실행 시간을 별도로 보고한다.
- 박스 열기와 가구 조립은 전체 궤적과 MuJoCo 실행을 검증해야 한다. RB5 혼합 구성과 이동 베이스, 외란 실험도 별도 검증 대상으로 남아 있다.

## 재현 절차

저장소 루트에서 프로젝트의 Python 3.12 환경으로 실행한다. 측정에 사용한 버전은 CasADi 3.7.2, NumPy 2.3.5, SciPy 1.17.0, MuJoCo 4.0.0이다. Linux에서 `taskset -cp $$`로 현재 프로세스가 사용할 수 있는 CPU를 먼저 확인하고 아래 번호를 환경에 맞춘다.

```bash
set -eu
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
out=$(mktemp -d)
data=docs/validation/pmi-implicit-sx/data
opts=(--scheme contact_pmi_scc_centered --mode motion_cost --max-num-dir 16)
benchmark_landing() {
    local cpu=$1 prefix=$2 backend=$3 spec
    for spec in a-stagewise a-implicit-sx b-implicit-sx b-stagewise; do
        taskset -c "$cpu" python tools/compare_pmi_contacts.py "${opts[@]}" \
            --indices 4 --backend "$backend" --derivatives "${spec#*-}" \
            --output "$out/$prefix-$spec"
    done
}
benchmark_landing 1 ddp ci-ddp-merit & ddp_pid=$!
benchmark_landing 2 ipo ipopt & ipo_pid=$!
wait "$ddp_pid"
wait "$ipo_pid"

for k in 1 2 3; do
    taskset -c 3 python tools/compare_pmi_contacts.py "${opts[@]}" \
        --indices "$k" --backend ci-ddp-merit --derivatives implicit-sx \
        --output "$out/motion$k"
done

# 보관된 결정변수를 독립 검산한다.
python tools/compare_pmi_contacts.py "${opts[@]}" --indices 1 2 3 4 \
    --backend ci-ddp-merit --derivatives implicit-sx \
    --verify --output "$data/ddp-a-implicit-sx"
CT_TEST_FULL_PMI=1 python -m pytest -q tests/test_stage_derivatives.py \
    tests/test_pmi_implicit_sx_records.py

# 정지 및 릴리스 구간을 고정하고 신규 4개 구간을 연결한다.
mkdir "$out/plan"
cp docs/validation/pmi-centered/data/interval{0,5,6,7}.npz "$out/plan/"
for k in 1 2 3; do
    cp "$out/motion$k/interval$k.npz" "$out/plan/"
done
cp "$out/ddp-a-implicit-sx/interval4.npz" "$out/plan/"
python tools/replay_pmi_contacts.py --scheme contact_pmi_scc_centered \
    --all-intervals --scc "$out/plan" --release-duration .12 --output "$out/replay"
python tools/audit_pmi_slip.py --run "$out/replay" --start 4 --stop 13 \
    --output "$out/replay/slip.json"
```

보관 해로 실행하려면 네 이동 구간에 `"$data/ddp-a-implicit-sx"/interval{1,2,3,4}.npz`를 사용한다. 위 명령은 측정 순서와 해를 재현하기 위한 것이다. 실제 측정 중에는 별도 코어에서 이동 구간, 시험 및 제어기 준비도 진행했으므로 절대 시간은 달라질 수 있다.
