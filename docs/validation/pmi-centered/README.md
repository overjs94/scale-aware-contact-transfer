# 관절 PMI와 지그 접촉의 일관성

`contact_pmi_scc_centered`는 [기존 PMI–SCC](../pmi-scc/README.md)를 기준으로 비교하는 Sec. IV 선택 옵션이다. Kim 외 [IJRR 2017](https://doi.org/10.1177/0278364917731821)의 관절 관성행렬 제곱근 변환을 쓰고, 두 끝점의 제곱근을 대칭적으로 결합하는 부분과 평면 접촉 적분은 이 저장소에서 추가했다. [실행 설정](../../../configs/pmi-scc-centered.json)은 `declared_extension`이다. 이전 방식과 기본 설정은 유지한다.

## 관절 운동과 접촉

스텝 크기를 $h$로 두고 첨자 $+$는 다음 스텝을 뜻한다. 고정 베이스 팔마다 대칭 양의 정부호 주제곱근을 구한다.

$$
S=M(q)^{1/2},\quad S_+=M(q_+)^{1/2},\quad
z=Sv,\quad z_+=S_+v_+,\quad \bar z=(z+z_+)/2.
$$

$$
B=(S+S_+)/2,\qquad w=B^{-1}\bar z,\qquad D=(S_+-S)/h.
$$

$BD+DB=(M_+-M)/h$는 두 제곱근이 가환하지 않아도 성립한다. $B$는 중점에서 다시 평가한 관성행렬의 제곱근과 일반적으로 다르다. $q_m=(q+q_+)/2$에서

$$
A=C(q_m,w)-BD,\qquad K=(A-A^T)/2,\qquad g=\nabla V(q_m).
$$

자유운동 시 독립 관절은 $q_+=q+hw$를 따른다. 접촉 구속으로 재구성한 종속 관절은 이 관계와의 차이를 따로 측정한다. 비선형 중력의 일 보정과 관절 충격량은 다음과 같다.

$$
\gamma=\frac{V(q_+)-V(q)-h g^Tw}{\bar z^T\bar z},
\qquad I=B(z_+-z+\gamma\bar z)+h(g+Kw).
$$

$w^TKw=0$이므로 $w^TI=E(q_+,v_+)-E(q,v)$이다. $\bar z^T\bar z\le 10^{-12}$ J에서는 $\gamma=0$으로 두고 실제 에너지 차이와 외부 일의 잔차를 독립 검사한다. 철수 시 팔의 위치 적분을 강제하므로 보정에 $q+hw$를 쓴다. 고정 베이스 스칼라 관절의 Christoffel 행렬에 대해 $(C-C^T)w=b(q_m,w)-\partial_q E(q_m,w)$이다. 여기서 $b=Cw+g$이고 편미분 중 $w$는 고정한다. [CasADi 구현](../../../src/contact_transfer/discretization.py)은 이 항등식을 이용한다. [검산기](../../../src/contact_transfer/full_validation.py)는 Pinocchio의 전체 $C$와 NumPy의 스펙트럼 분해를 쓴다.

팔과 물체 사이의 국소 상대 속도 $u=J(q_m)w_{\rm sys}$와 일반화 충격량 $J(q_m)^Tp$에는 같은 야코비안을 쓴다. $w_{\rm sys}$는 각 팔의 $w$와 물체의 평균 속도를 쌓은 벡터다. 자유 물체의 자세는 몸체 트위스트로 $SE(3)$ 위에서 반 스텝 전진한다. 구형 팁의 축 정렬도 같은 자세에서 평가한다. 물체의 자유도에는 기존 물체별 일 보정을 유지한다. 중점에서 성립하는 비미끄럼 조건은 스텝 끝의 순간 속도나 닫힌 루프의 실제 미끄럼을 보장하지 않는다.

## 고정 평면과 단일 자유 강체

몸체 트위스트가 한 스텝 동안 일정하면 중점 기준의 회전 평균을 닫힌 식으로 쓸 수 있다. $\theta$는 고정 접촉 좌표계로 표현한 각속도에 $h$를 곱한 벡터, $a=\lVert\theta\rVert$이다.

$$
\bar J=\left(I+\frac{1-\sin(a/2)/(a/2)}{a^2}[\theta]_\times^2\right)J(q_m).
$$

작은 각도에서는 계수를 $1/24-a^2/1920+a^4/322560$으로 계산한다. 이 경우 $h\bar J w_{\rm sys}$가 물질점 변위이므로 $u_n=\bar J_n w_{\rm sys}+\phi_k/h=\phi_{k+1}/h$가 된다. 적분 등식이 성립할 때 법선 비침투와 닫힘은 끝점 조건과 중복된다. 중복 행을 제거하고 미정 접촉에서는 $p_n\phi_{k+1}\le h\epsilon_f$와 기존 간극 상보성 한계를 유지한다. 마찰과 충격량에도 같은 $\bar J$를 쓴다. 최종 판정에는 실제 시작 간극과 10점 Gauss–Legendre 적분으로 구한 속도를 대입해 완화하지 않은 Signorini–Coulomb 조건을 다시 확인한다. 이 단순화는 로봇 팁, 힌지 물체, 물체 간 접촉에는 적용하지 않는다.

## 같은 경계조건에서 다시 푼 두 이동 구간

3-Panda 패널의 구간 1과 2는 각각 16스텝이다. 두 방법의 경계 자세, seed 파일, IPOPT에 전달된 초기 벡터의 SHA-256을 확인했다. 구간별 변수 1,784개와 제약 2,850개, 목적함수와 종료 허용오차가 같다. 같은 [기존 해](../pmi-scc/data/optimized)를 다시 풀어 두 NPZ 파일이 바이트 단위로 동일한 것을 확인했다. [재측정 기록](data/baseline.json) · [구간 1](data/comparison1.json) · [구간 2](data/comparison2.json)

| 지표 | 기존 1 | 대칭형 1 | 기존 2 | 대칭형 2 |
|---|---:|---:|---:|---:|
| 운동 비용 | 0.48002288 | 0.48001888 | 0.47976989 | 0.47983847 |
| 구형 팁의 끝점 접선 속력 최대 (mm/s) | 0.23393 | 0.01484 | 0.15481 | 0.01530 |
| 종속 관절 재구성 차이 최대 (rad) | 2.2143e−4 | 7.6909e−7 | 8.7966e−4 | 4.9386e−6 |
| 물체 또는 팔 한 개의 일 보정 최대 (J) | 1.436e−3 | 1.317e−5 | 1.097e−2 | 3.742e−5 |
| 보정 후 독립 일 잔차 최대 (J) | 1.140e−11 | 5.329e−14 | 9.410e−11 | 1.308e−9 |
| 솔버 CPU 시간 (s) | 230.46 | 412.73 | 239.23 | 380.02 |

두 구간의 운동 비용 합은 0.95979278에서 0.95985736으로 0.0067% 증가했다. 최대 끝점 접선 속력과 재구성 차이는 두 구간 모두 줄었다. 계획상의 잔차와 실제 접촉에서 미끄러진 거리는 서로 다른 측정치다.

[한 팔의 단계 계산](data/stage.json)은 동일한 100개 입력에서 호출 순서를 매번 바꿔 측정했다. 아래 수치는 CasADi 함수의 CPU 시간 중앙값이며 Python 호출을 포함한다. 표의 야코비안은 관절 충격량과 대표 속도를 양 끝 자세, 속도, 스텝 크기에 대해 미분한 행렬이다.

| 단일 팔 | 기존 함수 (µs) | 대칭형 함수 (µs) | 기존 야코비안 (µs) | 대칭형 야코비안 (µs) |
|---|---:|---:|---:|---:|
| Panda | 483 | 467 | 10,641 | 4,804 |
| RB5 | 357 | 331 | 5,192 | 2,440 |
| UR5e | 355 | 342 | 5,168 | 3,540 |

매끄러운 이차 관절 경로에서 스텝을 0.16 s부터 0.02 s까지 반으로 줄였다. 한 스텝 위치 잔차 $\|q_+-q-hw\|$의 관측 차수는 세 팔에서 기존 약 2, 대칭형 약 3이었다. 접촉 전환을 포함한 전체 궤적의 수렴 차수는 이 검사로 알 수 없다.

전체 NLP의 측정 CPU 시간 합은 469.69 s에서 792.75 s로 늘었다. IPOPT 3.14.11과 MUMPS, 정확한 라그랑지안 헤시안을 사용했다. 공유 CPU 환경에서 각 구간을 한 번 측정했고 메모리 제약으로 CasADi의 최대 미분 방향 수를 기존 64에서 대칭형 16으로 조정했다. 구간 2 측정에서는 $C$를 직접 계산하고, 구간 1 및 단일 팔 측정에서는 위 에너지 기울기 항등식을 사용했다. 독립 검산식은 공통이다. 수식만으로 발생한 시간 차이를 분리할 수 없고, 전체 최적화가 빨라졌다는 근거도 없다.

### 채택하지 않은 시도

- 관성행렬 제곱근을 별도 변수와 등식으로 표현한 시도는 미분 그래프의 메모리 사용량으로 중단했다.
- 상수 목적함수로 실현 가능성만 찾은 구간 1은 동역학·접촉 검사를 통과해도 운동 비용이 12.1382, 끝점 접선 속력이 3.542 mm/s여서 재생에 쓰지 않았다. [진단 기록](data/feasibility1.json)
- 목적함수만의 헤시안과 작은 대각 보정을 쓰는 근사, L-BFGS로 운동 비용을 낮추는 시도에서는 반복 한도 도달 또는 잔차 상승을 관찰했다. 채택한 해에는 완화된 종료 기준이나 실패한 반복값을 사용하지 않았다.

## 9개 키프레임 전체 재계획

기존의 인증된 패널 키프레임을 고정하고 전이 8개를 각각 다시 풀었다. 학습, 접촉 축약, 축소 모형 refinement와 target realization을 다시 추정하지 않았다. 최적화한 구간 8개는 각 16스텝이며, 128스텝을 하나의 결합 NLP로 풀지는 않았다. 팔은 3대의 고정 베이스 Panda로 구성했다. 한 팔은 가장자리를 잡고 두 팔은 65 mm 구형 팁으로 지지한다.

| 구간 | 해법 | 초기화 | IPOPT 반복 | 운동 비용 | 최대 종속 관절 차이 (rad) | CPU (s) |
|---|---|---|---:|---:|---:|---:|
| 0, 5, 6 | 정지 상태의 하중 지지·이관·릴리스 | smooth | 20, 41, 7 | 합 0.61124 | — | 합 2.65 |
| 1 | 고정 모드 TO | 질량 제곱근 계획 | 38 | 0.480019 | 7.69e−7 | 412.73 |
| 2 | 고정 모드 TO | 질량 제곱근 계획 | 30 | 0.479838 | 4.94e−6 | 380.02 |
| 3 | 고정 모드 TO | 관절 할선 계획 | 35 | 0.570082 | 8.57e−7 | 328.22 |
| 4 | 제한된 CITO | 관절 할선 계획 | 32 | 0.384134 | 3.77e−6 | 295.19 |
| 7 | 릴리스 이후 자유 팔 철수 | smooth | 19 | 0.397014 | — | 59.79 |

[구간 3](data/comparison3.json) · [구간 4](data/comparison4.json) · [정지와 철수](data/stationary.json)

- 4구간에서 지그 네 점의 16스텝, 총 64개 지지 반력이 미정이다. 지그의 마지막 스텝 법선 충격량은 각 2.028, 2.053, 0.958, 0.964 N·s이고 그 이전의 최대값은 1.31e−6 N·s이다. 최초 접촉 시간을 지정하거나 임의로 고정하는 코드를 추가하지 않았다.
- 지그 구간의 최대 운동량 잔차는 7.37e−9, 비완화 접촉 투영 잔차는 1.31e−6 N·s이다. 마찰 일 잔차는 4.31e−7 J이다. 최적화의 평활화된 마찰 조건과 독립 검산의 원래 마찰 법칙은 구별한다.
- 8구간 운동 비용 합은 2.92232319, 채택한 해의 솔버 CPU 시간 합은 1,478.60 s이다. 예비 시도와 모델 준비, 검산, 컴파일 및 물리 실행 시간은 제외했다. 실시간 계획 성능으로 해석할 수 없다.
- 정지와 철수는 별도 축소 문제다. [정지 구간 기록](data/stationary.json)의 `planned=false`는 해당 파일에 4개 구간만 들어 있는 경우의 전체 계획 플래그다. 8개 파일의 검산과 실제 실행 여부는 아래 전체 실행 기록으로 확인한다.
## MuJoCo 4.0.0에서의 실제 접촉 실행

세 기록의 컴파일된 물리 모델, 초기 자세, 제어기 설정, 1 ms 시간 간격과 물체 조건이 동일하다. 패널은 자유 물체이고 부착 구속과 명령된 물체 위치는 없다. 팔은 계획 반력 피드포워드와 측정된 힘 피드백을 사용하며 그리퍼도 측정된 접촉력을 사용한다. 세 기록 모두 시뮬레이션 시간은 30.581 s이다.

| 측정값 | 기존 PMI–SCC | 1·2구간만 대칭형 | 8구간 모두 대칭형 |
|---|---:|---:|---:|
| 지그 안착 및 전 공구 릴리스 | 통과 | 통과 | 통과 |
| 파지와 양쪽 팁 지지 유지율 | 각 100% | 각 100% | 각 100% |
| 지그 최종 수직 반력 (N) | 19.62 | 19.62 | 19.62 |
| arm1 누적 미끄럼 (mm) | 0.06287 | 0.06201 | 0.06212 |
| arm2 누적 미끄럼 (mm) | 0.10678 | 0.10751 | 0.10701 |
| 최대 위치 오차 (mm) | 3.167 | 3.196 | 3.364 |
| 최종 위치 오차 (mm) | 0.663 | 0.668 | 0.702 |
| 최종 회전 오차 (rad) | 0.000661 | 0.000724 | 0.000710 |
| 한쪽 조의 최대 접촉력 (N) | 30.27 | 31.50 | 36.22 |
| 그리퍼 드라이버별 2.5 N·m 포화 시간 (ms) | 12 | 12 | 12 |

[기존 실행](../pmi-scc/data/optimized/result.json) · [두 구간 교체](data/matched/result.json) · [전체 재계획](data/full/result.json) · [두 구간 미끄럼](data/matched/slip.json) · [전체 재계획 미끄럼](data/full/slip.json)

1·2구간만 바꾼 비교에서 한쪽 팁은 미끄럼이 줄고 다른 쪽은 늘었다. 미끄럼은 [기존 측정법](../pmi-scc/README.md)으로 4–13 s 동안 접촉한 두 물질점의 접선 변위를 누적했다. 각 팁의 유효 표본은 9,000개다. 계획 단계의 순간 속도 오차 감소가 실행 정확도 개선으로 이어진다는 결론은 내릴 수 없다.

전체 재계획에서는 50 ms마다 측정한 세 접촉의 wrench 한계 검사에서 각각 459개 표본이 통과했다. 최대 조 접촉력은 40 N 한계보다 3.78 N 낮았다. 반면 릴리스 시 두 드라이버가 각각 25.001–25.012 s에 토크 한계에 도달했다. 접촉력 한계와 모터 토크 한계는 별개다. 다음 비교에서는 현재 계획을 고정한 채 릴리스 시 그리퍼 힘 기준의 감쇠와 개방 시점이 포화 및 최종 오차에 미치는 영향을 측정할 필요가 있다.

## 검산과 재현

리포지터리 루트에서 패키지와 MuJoCo, Pinocchio, CasADi, C++17 컴파일러와 Eigen을 준비한다. Eigen 기본 경로는 CasADi 배포본의 `include/eigen3`이다. 별도 경로는 `EIGEN3_INCLUDE_DIR`로 지정한다.

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
update=contact_pmi_scc_centered
data=docs/validation/pmi-centered/data
out=$(mktemp -d)

# 저장된 해를 불러와 동역학, 일, 기하, 마찰 조건을 다시 검산한다.
python tools/compare_pmi_contacts.py --scheme "$update" --mode motion_cost \
    --output "$data" --indices 1 2 3 4 --verify
python tools/benchmark_pmi_stage.py --samples 100 --output "$out/stage.json"
CT_TEST_EIGEN=1 python -m pytest -q tests/test_native_servo.py \
    tests/test_mass_root.py tests/test_discretization.py tests/test_signorini.py \
    tests/test_pmi_centered_records.py

# 같은 두 구간 대조 실행과 전 구간 새 계획 실행을 구별한다.
python tools/replay_pmi_contacts.py --scheme "$update" --scc "$data" \
    --output "$out/matched"
python tools/replay_pmi_contacts.py --scheme "$update" --scc "$data" \
    --all-intervals --output "$out/full"
for trial in matched full; do
    python tools/audit_pmi_slip.py --run "$out/$trial" --start 4 --stop 13 \
        --output "$out/$trial/slip.json"
done
```

새로 최적화하려면 위 명령의 `out`과 `update`를 유지하고 아래 명령을 실행한다. 한 프로세스에서 여러 풀이를 동시에 만들면 메모리 사용량이 커질 수 있다. 구간 1–4에는 양 끝의 키프레임과 기저 계획을 고정한 명시적 초기값이 필요하다. `compare_pmi_contacts.py`가 저장소에 포함된 해당 구간의 NPZ를 읽는다. 동일한 목적함수와 수렴 게이트를 사용해도 자동미분 경로, 라이브러리 버전과 CPU 환경에 따라 반복 횟수와 최종 해가 달라질 수 있다.

```bash
python tools/compare_pmi_contacts.py --scheme contact_pmi_scc --mode motion_cost \
    --indices 1 2 --output "$out/baseline"
python tools/benchmark_sequence.py --root docs/validation/realization/rerank \
    --task panel --backend ipopt --policy auto --budget 420 --update "$update" \
    --indices 0 5 6 7 --output "$out/rest"
mkdir "$out/plan"
cp "$out/rest"/interval*.npz "$out/plan/"
for i in 1 2 3 4; do
    directions=16
    if [ "$i" = 4 ]; then directions=24; fi
    python tools/compare_pmi_contacts.py --scheme "$update" --mode motion_cost \
        --max-num-dir "$directions" --indices "$i" --output "$out/moving$i" || exit 1
    cp "$out/moving$i/interval$i.npz" "$out/plan/"
done
python tools/replay_pmi_contacts.py --scheme "$update" --scc "$out/plan" \
    --all-intervals --output "$out/fresh"
```

## 해석 범위

- [이전 IJRR 식과 제어기 검증](../pmi-native/README.md)의 C++/Eigen 관절 토크 예측과 `hybrid_feedback`을 고정했다. 이번 변경의 대상은 계획기의 적분과 접촉식이다. MuJoCo의 상태 적분 및 마찰 접촉 엔진은 그대로 사용한다.
- 7개 고정 베이스 모델에서 운동량과 일, 정지 상태를 검사했다. RB5는 수학적 모델의 검산에 포함했으며 토크 명령을 내리거나 하드웨어의 관절 한계를 검증하지 않았다. 이동 베이스, 전신 휴머노이드, 하드웨어 및 1 kHz 실시간 마감은 이 실험의 검증 범위 밖이다.
- 3-Panda 패널 작업의 한 명목 조건이다. 상자와 가구 조립의 전체 시계열, 외란 분포에 대한 성공률 및 전체 메시 충돌을 보증하지 않는다. 구간별 제한된 NLP와 닫힌 루프 물리 실행은 서로 다른 판정이다.
