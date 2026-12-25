# 관절 PMI 미분 그래프 재사용과 안착 CITO 실행 시간

[캐시 구현](../../../src/contact_transfer/stage_cache.py) · [미분 수식](../pmi-implicit-sx/README.md) · [측정 도구](../../../tools/benchmark_pmi_reuse.py) · [20회 측정 기록](reuse4.json) · [캐시 검사](../../../tests/test_derivative_cache.py)

3-Panda 패널 안착 문제를 같은 프로세스에서 다시 풀 때 미분 그래프를 재사용하면 **CI-DDP의 평균 솔버 CPU 시간이 38.32초에서 20.96초로, IPOPT는 45.61초에서 22.47초로 줄었다.** 비교 기준은 첫 실행 후 캐시를 끈 반복 실행이다. 두 솔버 모두 반복 횟수와 목적함수를 유지했고 20회 전부 독립 검산을 통과했다.

## 무엇을 측정했나

패널의 4번 전이는 지그 접촉 후보 4개와 시간 셀 16개를 가진 restricted CITO다. 결정변수 1,976개와 제약 행 3,662개를 사용했다. 중심형 관절 PMI와 `implicit-sx`의 정확 헤시안, 초기 궤적, 실제 초기 벡터, 끝점과 비용을 고정했다. 접촉 수축·유형 선택과 키프레임은 보관된 입력을 사용했다. 각 실행에서 새 Opti와 솔버를 만들고 같은 초기값으로 최적화했다.

| 솔버 | 조건 | 횟수 | 그래프 키 계산·조회 CPU 초 | 미분 함수 생성 CPU 초 | 솔버 CPU 초 | 솔버 경과 초 | 구간 전체 경과 초 |
|---|---|---:|---:|---:|---:|---:|---:|
| CI-DDP | 첫 실행 | 2 | 1.17 | 24.52 | 45.18 | 45.57 | 58.88 |
| CI-DDP | 반복, 캐시 끔 | 4 | 0 | 19.93 | 38.32 | 38.91 | 53.34 |
| CI-DDP | 반복, 재사용 | 4 | 0.99 | 0 | **20.96** | 21.23 | **32.42** |
| IPOPT | 첫 실행 | 2 | 1.18 | 23.84 | 48.52 | 48.90 | 63.30 |
| IPOPT | 반복, 캐시 끔 | 4 | 0 | 22.09 | 45.61 | 46.54 | 60.83 |
| IPOPT | 반복, 재사용 | 4 | 0.91 | 0 | **22.47** | 22.55 | **35.04** |

각 열은 산술평균이다. 조회와 생성 시간은 솔버 시간에 포함된다. 구간 전체는 `solve_interval` 호출의 경과 시간으로 초기 궤적 준비, 전사, 최적화, 결과 추출과 내부 검산을 포함한다. 프로세스 시작, 모델 로딩, 보관 입력 읽기, 결과 저장 후 재검산과 물리 시뮬레이션은 제외했다. 구간 전체 시간에 솔버 시간을 다시 더하지 않는다.

| 비교 | CI-DDP | IPOPT |
|---|---:|---:|
| 첫 실행 대비 재사용, 솔버 CPU | 2.16배, 53.6% 감소 | 2.16배, 53.7% 감소 |
| 캐시를 끈 반복 대비 재사용, 솔버 CPU | 1.83배, 45.3% 감소 | 2.03배, 50.7% 감소 |
| 캐시를 끈 반복 대비 재사용, 구간 전체 경과 시간 | 1.65배, 39.2% 감소 | 1.74배, 42.4% 감소 |

첫 실행에는 프로세스 내 초기화 비용도 섞인다. 캐시 효과 추정에는 같은 프로세스에서 반복한 두 조건을 사용했다. 재사용 시에도 현재 상태와 승수에 대한 야코비안·헤시안 평가, 수치 분해, 선 탐색, 검산은 매번 수행한다.

### 실행 순서와 편차

솔버별로 두 개의 새 프로세스에서 아래 순서로 시험했다. 첫 실행에서 그래프를 하나 저장했다. 캐시를 끈 대조 실행은 바깥 캐시를 읽거나 덮어쓰지 않는다. 표의 개별 수치는 솔버 CPU 초다.

| 솔버·순서 | 1회차 | 2회차 | 3회차 | 4회차 | 5회차 | 반복 평균 시간비 (끔 / 재사용) |
|---|---:|---:|---:|---:|---:|---:|
| CI-DDP A | 첫 38.76 | 재사용 17.16 | 끔 33.51 | 끔 29.83 | 재사용 16.84 | 1.86 |
| CI-DDP B | 첫 51.61 | 끔 45.50 | 재사용 25.68 | 재사용 24.17 | 끔 44.46 | 1.80 |
| IPOPT A | 첫 55.39 | 재사용 26.55 | 끔 53.60 | 끔 49.22 | 재사용 23.43 | 2.06 |
| IPOPT B | 첫 41.65 | 끔 40.53 | 재사용 20.12 | 재사용 19.75 | 끔 39.08 | 2.00 |

네 프로세스를 서로 다른 논리 CPU에 고정하고 BLAS 스레드를 1개로 제한했다. 공유 호스트에서 프로세스와 일부 테스트가 병행됐고 코어별 편차가 컸다. 두 순서에서 모두 재사용이 빨랐지만, 한 안착 문제의 소수 측정으로 다른 과제의 가속률이나 솔버 서열을 추정하기는 어렵다. [이전 측정](../pmi-implicit-sx/README.md)의 절대 시간과 합산하지 않았다.

## 해와 캐시의 유효성

| 솔버 | 검산 통과 | 반복 횟수 | 목적함수 | 비완화 SCC 투영 잔차 (N·s) | 보관 해 |
|---|---:|---:|---:|---:|---|
| CI-DDP (`ci-ddp-merit`) | 10/10 | 23 | 0.3841180810 | 1.31313e−6 | [interval4.npz](../pmi-implicit-sx/data/ddp-a-implicit-sx/interval4.npz) |
| IPOPT | 10/10 | 30 | 0.3841344636 | 1.30600e−6 | [interval4.npz](../pmi-implicit-sx/data/ipo-a-implicit-sx/interval4.npz) |

두 솔버 모두 잔차 한계 2e−6 N·s를 만족했다. 매번 저장한 해를 다시 읽어 독립 검산했다. [기록 검사](../../../tests/test_pmi_reuse_records.py)는 각 해 파일의 SHA-256, 초기 벡터·끝점·시드, 반복 횟수, 목적함수와 접촉 잔차를 해당 솔버의 기존 보관 해와 대조한다. 솔버별 10개 파일이 각각 동일해 기존 파일을 연결했다. CI-DDP 파일은 [이전 MuJoCo 안착·릴리스 실행](../pmi-implicit-sx/data/replay/result.json)의 4번 구간과 바이트 단위로 같다. 이번 20회는 최적화와 독립 검산 횟수다. MuJoCo 실행을 반복하거나 성공 확률을 추정하지 않았다.

### 어떤 경우에 재사용하나

`stagewise`와 `implicit-sx`가 생성하는 CasADi 함수 `jac_g(x,p)`, `hess_lag(x,p,σ,λ)` 한 쌍을 메모리에 저장한다. 새로 전사한 문제에서 Opti 입력 이름을 표준화하되 입력 성분의 순서를 유지한다. 목적함수, 제약식, 상·하한, 셀 입력·출력, 중점 커널을 직렬화하고 미분 방식과 AD 방향 상한까지 SHA-256 키에 포함한다. 서로 다른 솔버도 동일한 호출 규약과 그래프를 사용하면 같은 함수를 사용할 수 있다. 이번 시간 비교는 솔버별로 독립된 캐시에서 수행했다.

- 로봇 URDF의 질량, 물체 질량, 외력식, 마찰계수, 접촉점, 토크 한계, 목표 자세, 시간 셀 수, 비용 가중치, 제약 순서, AD 방향 상한 또는 미분 방식을 바꾸어 시험했다. **변경된 그래프는 차원이 같아도 다시 생성**했다.
- 입력 그래프를 유지하고 초기값이나 심볼릭 파라미터의 수치만 바꾸면 기존 함수를 새 값으로 평가한다. 초기값 변경이 접촉 좌표 선택까지 바꾸면 그래프가 달라질 수 있다.
- [전체 구간 미분 검사](../../../tests/test_stage_derivatives.py)는 패널 이동과 안착에서 각각 Opti를 새로 만들고, 이전 Opti에서 생성한 함수를 재사용한다. 제약값과 두 임의 방향의 야코비안 곱 및 라그랑지안 헤시안 곱이 새 문제의 직접 자동미분과 일치했다. 절대 허용오차는 2e−8, 상대 허용오차는 2e−9다.
- 직렬화에 실패하거나 지원 범위 밖의 중첩 함수가 포함되면 재사용을 건너뛴다. 생성 실패가 기존 항목을 오염시키지 않는지 확인했다. 용량을 초과하면 마지막 사용 시점이 가장 오래된 항목부터 제거한다. 별도 스레드와 프로세스에서 상위 캐시의 함수를 조회하지 않는다.

관련 회귀·미분·기록 시험 163건이 통과했다. Aligator 브리지와 QDLDL 의존성이 없어 선택 시험 각 2건을 건너뛰었다. 별도로 접촉 수축 입력의 3-arm 예제, dual-arm 키프레임, 접촉점 refinement, 고정 자세 wrench margin, Panda 관절 제어 예제를 실행했다.

## 사용과 재현

기본적으로 캐시는 꺼져 있다. Python에서는 반복 호출 전체를 한 범위로 묶는다. 아래 예시는 동일한 전사 조건으로 `solve_interval`을 두 번 호출한다. `problem`, 양 끝 키프레임과 `seed`는 [측정 도구의 입력 준비](../../../tools/compare_pmi_contacts.py)를 따른다.

```python
from contact_transfer import SolverSettings, derivative_cache
from contact_transfer.full_trajectory import solve_interval

settings = SolverSettings(interval_backend="ci-ddp-merit", interval_derivatives="implicit-sx")
with derivative_cache(capacity=1) as cache:
    for _ in range(2):
        timing = {}
        result, _, _ = solve_interval(
            problem, 4, left, right, settings, steps=len(seed.dt), initial_guess=seed,
            configuration_update="contact_pmi_scc_centered", matched_integration=True,
            timings=timing,
        )
        print(timing["derivative_cache"], timing["solver_cpu_s"])
    print(cache.misses, cache.hits)
```

`capacity`의 단위는 구간 그래프 쌍이다. `cache.clear()`는 누적 횟수를 유지하고 그래프를 비운다. 범위를 벗어나면 보관된 함수 참조를 해제한다. CLI에서는 중심형 PMI를 사용하도록 구성한 `contact-transfer run`에 `--interval-derivatives implicit-sx --derivative-cache-size 1`을 추가한다. 다른 프로세스로 재시작하면 캐시는 비어 있다. 같은 그래프가 반복되지 않는 단일 실행에서는 조회 비용만 추가될 수 있다.

측정 환경은 Python 3.12.14, CasADi 3.7.2, NumPy 2.3.5, SciPy 1.17.0이다. 저장소 루트에서 아래 명령을 실행한다. 사용 가능한 CPU 번호는 `taskset -cp $$`로 확인하고 환경에 맞춰 바꾼다.

```bash
set -eu
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
out=$(mktemp -d)
run_trial() {
    taskset -c "$1" python tools/benchmark_pmi_reuse.py --backend "$2" \
        --order "$3" --index 4 --output "$out/$2-$3"
}
run_trial 1 ci-ddp-merit A & ddp_a=$!
run_trial 2 ipopt A & ipo_a=$!
run_trial 3 ci-ddp-merit B & ddp_b=$!
run_trial 4 ipopt B & ipo_b=$!
wait "$ddp_a"
wait "$ipo_a"
wait "$ddp_b"
wait "$ipo_b"
python tools/benchmark_pmi_reuse.py --summarize --output "$out"
cat "$out/reuse4.json"
CT_TEST_FULL_PMI=1 python -m pytest -q tests/test_derivative_cache.py \
    tests/test_stage_derivatives.py tests/test_pmi_reuse_records.py
```
