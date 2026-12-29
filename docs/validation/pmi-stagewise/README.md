# PMI 구간 미분과 그리퍼 릴리스 검증

[후속 검증](../pmi-riccati/README.md)에서 CI-DDP의 선형계와 선 탐색을 수정하고 같은 초기값으로 네 이동 구간을 다시 풀었다. 이 페이지의 실패 수치는 수정 전 구현의 기록이다.

3-Panda 패널의 **이동과 지그 안착 두 구간에서 IPOPT의 합산 CPU 시간은 579.45초에서 219.93초로 62.0% 감소**했다. 두 구간의 속도비는 2.63배다. 목표인 3배에는 미달했다. [이전 대칭형 PMI–SCC 실험](../pmi-centered/README.md)의 접촉식과 제어기를 기준으로 계획기와 그리퍼 변경을 분리해 평가했다.

## 1. 동일한 문제에서 미분 계산 변경

- [구현](../../../src/contact_transfer/stage_derivatives.py) · [계획기 연결](../../../src/contact_transfer/trajectory.py) · [자동미분 대조 시험](../../../tests/test_stage_derivatives.py)
- 65 mm 구형 팁 두 개와 2F-85 한 개를 사용한다. 같은 물체, 9개 키프레임, 구간별 16개 셀, 동일한 접촉 후보, 기하 차트, 힘 좌표, 끝점과 저장 초기값을 사용한다. 1번은 접촉 모드가 정해진 TO이고 4번은 지그의 4점 × 16셀에서 반력을 결정하는 restricted CITO다.
- 같은 목적함수와 허용오차를 사용했다. 전역 자동미분과 스텝별 미분에서 1번은 결정변수 1,784개와 제약 행 2,850개, 4번은 결정변수 1,976개와 제약 행 3,662개다. 저장 파일의 SHA-256과 실제로 전사한 초기 벡터의 SHA-256을 따로 대조한다.

각 스텝의 관절 관성행렬 제곱근, 변환 속도와 운동량을 계산하는 함수를 $K_k$라고 하자. $x$는 전체 결정변수, $z(x)$는 이웃하는 두 상태와 시간 간격을 스텝별로 모은 벡터다. $y=K(z)$는 중점 함수들의 출력이다. $f$와 $g$를 일시적으로 $(x,y)$의 함수로 쓰고 $L=\sigma f+\lambda^\top g$로 둔다.

$$
Z=D_x z,\quad B=\operatorname{blkdiag}(D K_k),\quad
Y=B Z,\quad R=\begin{bmatrix}I\\Y\end{bmatrix},\quad
J_g=g_x+g_yY.
$$

$$
\nabla_x^2 L(x,K(z(x))) =
R^\top \nabla_{(x,y)}^2 L R
+ Z^\top \operatorname{blkdiag}\left(
  \nabla_{z_k}^2 [a_k^\top K_k]
\right) Z
+ \sum_i (B^\top a)_i\nabla_x^2 z_i,
\qquad a=\partial_y L.
$$

식의 마지막 두 항에서는 가중치를 고정한다. 마지막 항은 접촉 차트로 복원되는 좌표의 곡률을 포함한다. $y$는 미분할 때만 사용하는 기호이며 추가 결정변수나 별도의 물리 구속을 만들지 않는다. IPOPT에는 상삼각 헤시안을 전달하고 CI-DDP와 sparse KKT에는 대칭 행렬을 복원해 전달한다. 기존 축소 정지·철수 문제는 자체 함수의 전역 미분을 유지한다.

Franka와 RB5의 두 스텝 문제에서 정지 상태와 비영 속도 상태의 전체 야코비안과 라그랑지안 헤시안을 대조했다. 실제 패널의 1·4번 초기값에서도 각각 두 개의 난수 방향과 승수에 대해 원래 식의 직접 자동미분과 $J_g v$, $H_L v$를 비교했다. 전체 문제 대조 허용오차는 절대 2e−8, 상대 2e−9다. 이 검사는 미분 구현의 일치도를 확인한다. 최종 물리 잔차는 별도로 Pinocchio와 NumPy로 계산했다.

## 2. 솔버 비교

| 구간 | 미분 | 솔버 CPU (s) | 솔버 경과 (s) | 반복 | 운동 비용 | 독립 검산 |
|---|---|---:|---:|---:|---:|---|
| 1 이동 | [전역](data/global/comparison1.json) | 212.83 | 213.24 | 38 | 0.480018878 | 통과 |
| 1 이동 | [스텝별](data/stagewise/comparison1.json) | 92.94 | 100.35 | 27 | 0.480021078 | 통과 |
| 4 안착 | [전역](data/global/comparison4.json) | 366.63 | 369.09 | 32 | 0.384134462 | 통과 |
| 4 안착 | [스텝별](data/stagewise/comparison4.json) | 126.99 | 159.89 | 29 | 0.384134462 | 통과 |

1번은 2.29배, 4번은 2.89배 빨라졌다. 1번 최종 비용은 0.00046% 증가했다. 4번의 절대 비용 차이는 6.2e−10이다. 스텝별 미분을 쓴 안착 해의 최대 운동량 잔차는 6.72e−7, 비완화 접촉 투영 잔차는 1.31e−6 N·s, 일 평형 잔차는 1.63e−9 J였다. 투영 잔차는 2e−6 한계에 가까워 추가 외란에 대한 여유를 뜻하지 않는다.

계측은 반복 횟수 변화와 미분 그래프 준비 비용을 포함한다. 각 조건은 1회 실행했고 병행 작업이 있어 경과 시간과 CPU 시간을 함께 남겼다. 모델 로드, 문제 전사, 독립 검산, 제어기 컴파일과 물리 실행은 솔버 CPU 시간에 포함하지 않았다. JSON의 `solve_wall_s`는 구간 풀이 호출 전체의 경과 시간이다. 시간비는 전체 프레임워크나 실시간 제어 성능으로 일반화할 수 없다.

나머지 두 이동 구간도 같은 스텝별 미분으로 풀었다. [2번](data/stagewise/comparison2.json)은 CPU 112.97 s, 29회, 비용 0.479835160이고 [3번](data/stagewise/comparison3.json)은 CPU 132.50 s, 36회, 비용 0.570068397이다. 네 이동 구간의 CPU 시간 합은 465.40 s다. 이번에 전역 미분으로 재실행한 1·4번만 속도비 계산에 사용했다.

### 같은 구간에서 다른 솔버 사용

모두 같은 초기 궤적에서 비용을 직접 최적화했다. 각 셀의 접촉 후보와 최종 검산 조건을 고정했다. CI-DDP는 이 저장소의 암시적 다중 사격 및 제약 Riccati 구현이다. sparse KKT는 같은 내부점 반복에서 방향 계산을 SciPy의 희소 LU 분해로 교체한다. FATROP은 CasADi 플러그인이며 각 셀에 다음 상태의 복사본과 일치 제약을 추가하므로 실제 내부 차원은 표의 원본 NLP보다 크다. [변환 코드](../../../src/contact_transfer/fatrop_interval.py)를 참고한다.

| 알고리즘 | 1번 이동 | 4번 안착 |
|---|---|---|
| IPOPT 전역 | [212.83 s · 통과](data/global/comparison1.json) | [366.63 s · 통과](data/global/comparison4.json) |
| IPOPT 스텝별 | [92.94 s · 통과](data/stagewise/comparison1.json) | [126.99 s · 통과](data/stagewise/comparison4.json) |
| CI-DDP 전역 | [462.92 s · CPU 예산 소진](data/ddp/comparison1.json) | [114.13 s · 곡률 보정 실패](data/ddp/comparison4.json) |
| CI-DDP 스텝별 | [200.35 s · 반복 한도](data/ddp-stagewise/comparison1.json) | [46.51 s · 곡률 보정 실패](data/ddp-stagewise/comparison4.json) |
| sparse KKT 스텝별 | [224.72 s · 반복 한도](data/sparse-kkt/comparison1.json) | [285.90 s · 반복 한도](data/sparse-kkt/comparison4.json) |
| FATROP OCP | [≥420 s · CPU 한도에서 중단](data/fatrop/comparison1.json) | [≥420 s · CPU 한도에서 중단](data/fatrop/comparison4.json) |

이동 구간에서 CI-DDP의 원시 잔차는 1e−9 미만이었지만 쌍대 잔차는 전역 0.913, 스텝별 0.299로 남았다. 안착에서는 두 방법 모두 양의 정부호 방향을 얻기 위한 정규화가 한계를 넘었다. sparse KKT의 안착 원시 잔차는 0.00301이었다. 이 결과만으로 물리적 불가능이나 수식 오류를 단정할 수 없다. 다음 검토 대상은 마찰·접촉 행의 스케일, 활성 제약의 수치적 랭크, 장벽 파라미터와 승수 갱신이다.

IPOPT와 CI-DDP 계열의 내부 CPU 예산은 420초, 반복 상한은 65회다. 내부 시간 제한은 그래프 구성 등을 제외하므로 기록된 전체 솔버 시간이 더 길 수 있다. 특히 CI-DDP 이동 구간의 462.92초는 그래프 구성 시간을 포함한다. FATROP은 별도 프로세스에서 전사된 초기값을 기록한 시점부터 CPU 시간을 제한했다. 프로세스 타이머의 신호 전달이 지연될 수 있어 중단된 경우에는 하한만 표시했다. 따라서 실패한 실행의 시간은 수렴 속도비로 쓰지 않는다. 예비 FATROP 1번 실행은 약 811 CPU초 후 중단했고, 표에는 독립 프로세스에서 예산을 적용한 실행만 넣었다. 모든 실패는 다른 솔버의 해로 대체하지 않고 기록했다.

## 3. 2F-85 릴리스와 MuJoCo 실행

[그리퍼 제어기](../../../src/contact_transfer/robotiq.py)는 파지 중 측정한 양쪽 조의 법선 반력으로 기존 PMI 어드미턴스 명령을 갱신한다. 릴리스 신호가 들어오면 가상 속도를 초기화하고 마지막 텐던 위치 명령 $\theta_0$에서 개방 명령 0까지 이동한다.

$$
u=\min(1,\Delta t_{\rm release}/T),\qquad
\theta_{\rm cmd}=\theta_0(1-10u^3+15u^4-6u^5).
$$

$T=0$이면 기존 즉시 개방 명령을 사용한다. 비교에는 $T=0.12$ s를 사용했다. 이는 명령 보간 시간이다. 파지 해제와 실제 개방 시간은 기구와 접촉 동역학으로 결정된다. 패널은 자유 물체이고 변위 강제, 부착 구속과 외부 힘은 없다. 팔은 C++/Eigen 관절 PMI 예측과 하이브리드 피드백을 사용하고, 물리 상태 적분과 접촉은 MuJoCo 4.0.0이 1 ms 간격으로 처리한다.

| 재생 계획 | 안착·릴리스 | 최종 오차 (mm) | 최대 오차 (mm) | 최대 조 힘 (N) | 드라이버 포화 (ms/개) | 두 팁의 누적 미끄럼 (mm) |
|---|---|---:|---:|---:|---:|---|
| [즉시 개방, 기존 계획](../pmi-centered/data/full/result.json) | 통과 | 0.702 | 3.364 | 36.22 | 12 | [0.06212 / 0.10701](../pmi-centered/data/full/slip.json) |
| [120 ms, 기존 계획](data/release/result.json) | 통과 | 0.702 | 3.364 | 36.22 | 0 | [0.06212 / 0.10701](data/release/slip.json) |
| [120 ms, 1·4번 교체](data/replay/result.json) | 통과 | 0.666 | 3.358 | 30.98 | 0 | [0.06191 / 0.10689](data/replay/slip.json) |
| [120 ms, 1~4번 교체](data/all-moving/result.json) | 통과 | 0.665 | 3.339 | 32.29 | 0 | [0.06191 / 0.10647](data/all-moving/slip.json) |

네 실행 모두 파지와 두 팁의 계획된 하중 지지 구간에서 각각 100%를 유지했고 지그 최종 수직 반력은 19.62 N이었다. 미끄럼은 두 팁에 공통으로 4~13초의 9,000개 접촉 셀을 사용했다. 각 실행은 명목 조건 1회다. 마지막 행은 네 이동 구간만 다시 풀었으며 0·5·6·7번의 정지·철수 해는 이전 계획을 재사용했다.

[두 원시 실행의 비교](data/release/pair.json)에서 처음으로 토크가 달라진 시각은 25.001초다. 30,581개 제어 구간의 시각과 전체 관절 기준 배열이 일치했다. 제어기 파일도 포함하는 보간 캐시 해시는 달라졌다. [비교 도구](../../../tools/audit_jaw_release.py)는 이 두 해시를 보존하고 계획 ID, 물리 모델, 초기 조건, 전체 기준 배열과 토크 차이 직전까지의 실측 관절·물체 상태를 비교한다. 같은 계획에서 좌우 드라이버의 최대 절대 토크는 2.50 N·m에서 각각 1.082, 1.087 N·m로 줄었다. 40 N의 조 접촉력 한계와 2.5 N·m의 드라이버별 토크 한계는 별도 판정이다.

![동일 계획에서 측정한 두 드라이버의 최대 절대 토크와 조의 최대 법선력](data/release/release.svg)

[1 ms 표본](data/release/samples.csv)에서 측정한 큰 쪽 조의 힘이 0.1 N을 넘는 마지막 제어기 표본은 즉시 개방에서 0 ms, 120 ms 명령에서 +32 ms였다. 시각 0은 첫 토크 차이를 기준으로 한다. 이 수치는 로그의 측정 시각이며 정확한 기하학적 분리 시각에는 한 스텝의 차이가 있을 수 있다. 파지 해제 직후 빠르게 철수하는 다른 과제에서는 이 지연을 확인해야 한다.

## 4. 재현 방법

Linux, Python 3.12.14, CasADi 3.7.2, IPOPT 3.14.11과 MUMPS 5.4.1, NumPy 2.3.5, Pinocchio 4.1.0, MuJoCo 4.0.0에서 실행했다. C++17 컴파일러와 Eigen, 저장소의 고정된 로봇 자산이 필요하다. [기본 설치](../../../README.md) 후 루트에서 다음 명령을 사용한다.

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
out=$(mktemp -d)
data=docs/validation/pmi-stagewise/data
old=docs/validation/pmi-centered/data
update=contact_pmi_scc_centered
opts=(--scheme "$update" --mode motion_cost --max-num-dir 16)

CT_TEST_FULL_PMI=1 python -m pytest -q tests/test_stage_derivatives.py \
    tests/test_jaw_release.py tests/test_pmi_stagewise_records.py
python tools/compare_pmi_contacts.py "${opts[@]}" --indices 1 4 --verify --output "$data/global"
python tools/compare_pmi_contacts.py "${opts[@]}" --indices 1 2 3 4 --derivatives stagewise \
    --verify --output "$data/stagewise"

# 같은 보관 초기값에서 새로 풀기
python tools/compare_pmi_contacts.py "${opts[@]}" --indices 1 4 --output "$out/global"
python tools/compare_pmi_contacts.py "${opts[@]}" --indices 1 4 --derivatives stagewise --output "$out/staged"
python tools/compare_pmi_contacts.py "${opts[@]}" --indices 2 3 --derivatives stagewise --output "$out/extra"

# 각 명령은 독립 실행하며 실패 시에도 구간별 JSON을 남기고 종료 코드는 1이다.
python tools/compare_pmi_contacts.py "${opts[@]}" --indices 1 4 --backend ci-ddp --output "$out/ddp"
python tools/compare_pmi_contacts.py "${opts[@]}" --indices 1 4 --backend ci-ddp \
    --derivatives stagewise --output "$out/ddp-stagewise"
python tools/compare_pmi_contacts.py "${opts[@]}" --indices 4 1 --backend sparse-kkt \
    --derivatives stagewise --output "$out/sparse"
python tools/compare_pmi_contacts.py "${opts[@]}" --indices 1 4 --backend fatrop-ocp \
    --hard-cpu-s 420 --output "$out/fatrop"
```

물리 실행은 보관 해로 재현할 수 있다. 새 해를 실행하려면 검산을 통과한 NPZ만 해당 번호에 넣는다. 재생기는 매번 끝점과 개별 동역학·접촉 검사를 다시 수행한다.

```bash
mkdir "$out/pair" "$out/all"
cp "$old"/interval*.npz "$out/pair/"
cp "$old"/interval*.npz "$out/all/"
cp "$data"/stagewise/interval{1,4}.npz "$out/pair/"
cp "$data"/stagewise/interval{1,2,3,4}.npz "$out/all/"
python tools/replay_pmi_contacts.py --scheme "$update" --all-intervals \
    --scc "$old" --output "$out/step"
for trial in release pair all; do
    plan="$out/$trial"
    if [ "$trial" = release ]; then plan="$old"; fi
    python tools/replay_pmi_contacts.py --scheme "$update" --all-intervals \
        --scc "$plan" --release-duration .12 --output "$out/$trial-run"
    python tools/audit_pmi_slip.py --run "$out/$trial-run" --start 4 --stop 13 \
        --output "$out/$trial-run/slip.json"
done
python tools/audit_jaw_release.py --before "$out/step" --after "$out/release-run" \
    --output "$out/pair.json" --samples-csv "$out/samples.csv"
```

공통 API는 `SolverSettings(interval_derivatives='stagewise')`이고 CLI는 `contact-transfer run --interval-derivatives stagewise`다. [실행 설정 예시](../../../configs/pmi-scc-release.json)를 `--configuration`으로 지정할 수 있다. 기본값은 전역 자동미분과 즉시 개방이다. 이 설정으로 처음부터 전체 파이프라인을 실행하면 상류 접촉점과 초기 자세도 다시 산출될 수 있다. 위의 보관된 초기값 비교와는 구분한다.

## 5. 검증 범위

관련 테스트 271개 중 중복을 제외한 267개가 통과했다. 이 중 전체 전사 방향미분 검사 2개와 Eigen 검사 3개는 해당 옵션을 켜고 실행했다. Aligator 브리지와 QDLDL이 필요한 4개는 이 환경에서 실행하지 못했다. 초기 장면 변환의 Euler 각 특이점 경고가 6회 발생했다. [구간 및 재생 기록 테스트](../../../tests/test_pmi_stagewise_records.py)는 각 솔버의 초기값과 판정, 재생한 구간 파일의 해시를 대조한다. 두 팔 키프레임, 고정 자세 힘 여유, Panda 제어 및 세 팔 접촉 예제를 실행했다.

이번 물리 실행은 단일 3-Panda 패널의 명목 조건이다. 상자, 가구 조립, 이동 베이스, RB5의 물리 실행, 하드웨어 실시간 마감 및 외란 분포에서의 성공률은 별도 검증이 필요하다. 제한된 후보 집합의 NLP와 이 실행 결과로 모든 메시 충돌이나 임의의 접촉 전이를 보장할 수 없다.
