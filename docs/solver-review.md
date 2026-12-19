# 그리퍼 파지와 최적화 성능 검토

> 이 문서는 첫 비교 당시의 설정과 결과입니다. [후속 검증](evaluation-suite.md)에서 III-B IPOPT의 SX 전개를 기본 적용하고, 최소 가속도 초기화의 인양 구간 및 FDDP 초기화의 재배향 구간을 각각 교체해 전체 동작을 실행했습니다. [측정 장면과 비교표](https://overjs94.github.io/Contact_contraction/evaluation/)에서 확인할 수 있습니다.

[기준 연구 코드 9f42d93](https://github.com/overjs94/scale-aware-contact-transfer/tree/9f42d939c031835cecb5735c0a935d27bb62f29f)에서 시작했다. 입력은 `docs/validation/research_2026-11-24/plans`의 full 설정과 선택된 접촉 조합이다. 공개 뷰어는 기록된 상태를 재생한다. 이 검증은 Python 연구 패키지에서 실행했으며 다른 브랜치, 실제 하드웨어, 학습 네트워크의 성능을 보증하지 않는다.

## 무엇이 물체를 붙잡는가

**실행 중에는 MuJoCo의 패드 법선력과 마찰력이 물체를 지지한다.** 파지 중 접촉이 끊기거나 미끄러질 수 있다. 다음 세 단계를 구분해야 한다.

1. 계획기는 주어진 그룹과 P/G 후보로 키프레임을 구성한다. `trajectory.py`의 `attached_steps`는 파지 구간과 위치·속도 일치 조건을 지정한다. 이 실험은 파지한 상태에서 시작한다. 접근, 물체 인지, 첫 접촉 탐색은 시험하지 않았다.
2. `paper_execution.py`의 `attached()`는 파지 유지와 손가락 개방 명령을 선택한다. `robotiq.py`는 실제 두 패드의 측정 반력 중 큰 값과 목표 힘의 차이로 가상 어드미턴스를 갱신한다. 패널에서는 손가락당 18 N이 목표이며 계획·실행 검사 한도는 40 N이다. 독립 블록 시험의 40 N 목표와 구분한다. P는 접촉 법선의 힘 피드백을 사용한다. 팔은 계획 반력 피드포워드와 관절 영공간 임피던스를 사용한다.
3. `full_scene.py`는 로봇별 그리퍼 기구 내부의 링크 연결과 구동축 결합만 만든다. 전체 장면에서는 유한 구동력의 위치 서보로 기구를 움직인다. 독립 부품 시험에서는 원본 tendon 구동기를 사용한다. `contact_simulation.py`의 범용 실행기는 equality 이벤트도 지원하지만 `run_full_episode`는 이를 넘기지 않는다. 로봇의 초기값을 설정한 뒤 자유 물체의 위치를 매 스텝 대입하는 코드가 없다. `mj_contactForce`로 힘을 읽고 `mj_step`으로 적분한다. 패널 시험의 외력 스케줄은 비어 있다. 별도의 흡착 공구 모델은 이번 결론의 범위 밖이다.

이번에 추가한 `check_passive_objects`는 전체 장면의 컴파일된 모델을 확인한다. 자유 관절, 물체 측 구동기와 중력 보상, mocap, 비활성 상태를 포함한 equality를 검사한다. gripper가 속한 로봇 외부로 연결된 구속과 weld는 거부한다. 임의의 외부 플러그인이나 다른 실행 경로까지 보증하는 검사는 아니다.

### 직접 대조

[부품 시험](validation/solver-review/grasp.json)에서는 같은 초기 상태와 같은 모터 명령을 사용해 0.1 kg 블록과 좌우 패드의 충돌 쌍만 제외했다. 초기 간격은 블록 두께보다 0.2 mm 좁다. 0.5 ms 간격으로 100회 적분했다. 대조군 블록이 다른 링크에 닿기 전인 50 ms까지만 비교했다.

| 조건 | 블록 하강 | 왼쪽·오른쪽 평균 법선력 |
|---|---:|---:|
| 패드 접촉 유지 | 0.0326 mm | 11.388 / 11.388 N |
| 두 패드와 블록의 접촉 제외 | 12.3851 mm | 0 / 0 N |

대조군은 중력 하에서 이산 자유낙하 거리 $g h^2 N(N+1)/2$와 일치했다. 별도 4초 보정 실행의 마지막 1초 평균은 각 39.999 N이었다. 이 부품 시험 하나로 세 팔 전체의 파지 성공을 추론하지 않았다.

추가로 처음에 두 패드가 모두 블록과 떨어져 있게 했다. 블록을 받치는 테이블 없이 동일한 유지 명령을 재생했다. 총 여유 폭은 개구 폭에서 블록 폭을 뺀 값이다.

| 초기 총 여유 폭 | 양쪽에 처음 힘이 생긴 시간 | 50 ms 후 하강 | 마지막 좌우 법선력 |
|---|---:|---:|---:|
| 0.5 mm | 2.0 ms | 0.0134 mm | 각 7.254 N |
| 1, 2, 4 mm 각 1회 | 관측 안 됨 | 각 12.3851 mm | 0 N |

패드와 블록의 접촉이 처음부터 없더라도 일찍 닫히면 접촉력이 생겼다. 유지 명령만으로 블록을 놓치는 경우도 있었다. 이 값은 가상의 부착 임계 거리나 제품의 파지 허용 공차가 아니다. 전체 팔 접근과 물체 인지까지 결합한 파지 시험은 다음 단계로 남는다.

## 같은 입력에서의 성능 비교

패널은 G/P/P, 박스와 조립은 G/P/G다. 세 경우 모두 기존에 선택된 팔 배치와 입력 contact를 고정했다. P/G 조합 탐색과 새 학습 추론의 성능을 측정한 결과는 아니다.

- **III-B**에서 원본 입력의 자세와 disturbance vertex를 유지했다. 매번 source 캐시를 우회하고 접촉 보정, 스케일 변환, 별도 검증까지 측정했다. `expand`는 CasADi의 MX 그래프를 SX 연산으로 전개한다. SPRAL은 IPOPT 내부의 희소 선형계 풀이를 바꾼다.
- **III-C**에서는 같은 source를 사전 계산해 고정했다. 첫 목표 키프레임의 자세와 반력을 함께 최적화하고 기존 보정과 독립 역학 검사, 장면 형상 검사까지 측정했다.
- **IV**에서는 이동이 있는 패널 키프레임 1→2의 16개 구간을 사용했다. 기존 양 끝 상태를 검사한 뒤 새 초기화, CITO, 독립 역학 및 샘플 형상 검사를 측정했다. 로봇별 모델 구성 시간과 30초 물리 실행 시간은 제외했다. 이 구간은 그리퍼 한 개와 지지점 두 개를 유지한다. 지그 접촉 시점 탐색이나 재파지의 속도는 별도 검증이 필요하다.

측정은 각 설정을 번갈아 실행했다. 수치는 동일 문제를 여러 번 푼 중앙값이다. 다른 과제의 성공률이나 유의성 검정으로 해석할 수 없다. 단일 스레드로 제한한 공유 CPU에서 다른 검증 작업도 진행했으므로 원시 측정값의 산포와 반복 횟수를 함께 확인해야 한다.

| 단계와 입력 | 비교 설정 | 기준 중앙값 | 변경 중앙값 | 기준 대비 시간 | 각 설정 검증 |
|---|---|---:|---:|---:|---:|
| [III-B 패널 K0](validation/solver-review/source.json) | SX 전개 | 1.269 s | 0.710 s | −44.0% | 6/6 |
| III-B 패널 K0 | SX 전개 + SPRAL | 1.269 s | 0.948 s | −25.3% | 6/6 |
| [III-B 박스 K0](validation/solver-review/box-source.json) | SX 전개 | 14.104 s | 3.468 s | −75.4% | 4/4 |
| [III-B 조립 K0](validation/solver-review/assembly-source.json) | SX 전개 | 23.248 s | 5.685 s | −75.5% | 4/4 |
| [III-C 패널 K0](validation/solver-review/target.json) | SX 전개 | 15.323 s | 17.176 s | +12.1% | 4/4 |
| [IV 패널 K1→K2](validation/solver-review/cito.json) | FDDP 초기화 | 62.818 s | 50.821 s | −19.1% | 4/4 |

III-B의 검산 마진은 패널 0.532067, 박스 14.258953, 조립 3.513292다. 같은 과제에서 솔버 설정에 따른 차이는 최대 $1.54\times 10^{-12}$다. 과제별 외란 기저와 정규화가 달라 물체 간 숫자 크기를 순위로 해석하면 안 된다. III-C는 목표 마진 8.081945를 유지했으나 시간 이득이 없었다. 이 구간의 SX 전개를 기본값으로 채택하지 않았다.

IV의 최종 목적값은 0.482044545 → 0.482044527, 원래 문제의 제약 잔차는 $9.93\times10^{-12}$ → $8.66\times10^{-12}$였다. 두 설정에서 초기 타당성 탐색은 2회, 본 최적화는 각각 49회와 37회였다. 시간 범위는 54.41–105.16초와 43.73–58.50초다. [DDP 한 번](validation/solver-review/ddp.json)도 같은 목적값으로 수렴했고 [최소 가속도 초기화 한 번](validation/solver-review/minimum-acceleration.json)은 36회로 수렴했다. FDDP의 고유한 이점과 단순히 초기 속도 곡선을 바꾼 효과는 분리해 추가 검증해야 한다. 최소 가속도와 DDP는 물리 재실행을 하지 않았다.

### 축소 초기화가 하는 일

기존 속도 함수는 정규화한 $30s^2(1-s)^2$다. 선택 가능한 Crocoddyl DDP/FDDP는 경로 진행률 $s$, 정규화 시간에 대한 속도 $v$, 가속도 $u$를 사용한다. $h=1/N$이다.

$$
x_{k+1}=A x_k + B u_k,\quad
x_k=(s_k,v_k)^\top,\quad
A=\begin{bmatrix}1&h\\0&1\end{bmatrix},\quad
B=\begin{bmatrix}h^2/2\\h\end{bmatrix}.
$$

$$
\min \frac{h}{2}\sum_{k=0}^{N-1}(u_k^2+0.1v_k^2)
+\frac{10^5}{2}\lVert x_N-(1,0)^\top\rVert^2,\qquad x_0=(0,0)^\top .
$$

$C=[A^{N-1}B,\ldots,B]$를 사용해 $u\gets u+C^\top(CC^\top)^{-1}((1,0)^\top-Cu)$로 종단 오차를 없앤다. 실제 속도는 $v/T$이다. 0에서 같은 보정을 적용하면 최소 가속도 제곱합의 닫힌 해가 된다. 이 선형 이차 문제에서는 iLQR과 DDP의 동역학 2차항 차이가 사라진다. DDP와 FDDP를 서로 독립된 접촉 탐색 방법으로 세지 않았다.

$(s,v)$ → 물체 경로 및 URDF IK → 접촉 속도 투영 → 고정 상태에서 힘·토크 분배 → 원래 CITO 순으로 초기값을 전달한다. 구조는 [ROM-CIMPC](https://arxiv.org/abs/2502.15630)의 축소 모델로 초기 궤적을 제공한다는 아이디어를 사용한다. 현재 구현은 오프라인 스칼라 경로 시간 최적화다. 휴머노이드 HLIP, 온라인 재계획, 접촉 동역학의 미분, CI-DDP는 구현 범위에 들어가지 않는다. 최종 제한된 CITO는 여전히 CasADi와 IPOPT로 풀었다. 접촉력, 관절 한도, 상보성 조건을 축소 모델로 대체하지 않았다.

### 대안 솔버의 채택 기준

[8구간 단일 강체 정지 지지 진단](validation/solver-review/stationary.json)에서 IPOPT와 CasADi SQP+OSQP는 각각 3/3 통과했다. 중앙값은 각각 0.733초와 1.770초였다. SQP+DAQP와 SQP+QRQP는 각각 0/3이었다. [패널 III-B의 DAQP](validation/solver-review/src-daqp.json)와 [OSQP](validation/solver-review/src-osqp.json)는 QP 하위 문제에서 실패했다. [움직이는 패널에서의 SQP+OSQP](validation/solver-review/moving-osqp.json)는 프로세스 시작부터 150초의 외부 시간 제한에 도달했다. 시간 초과와 수치 실패로 물리적 불가능성을 단정할 수 없다. DAQP와 OSQP는 SQP 내부의 QP 풀이에만 사용했다. IPOPT를 전체적으로 바꾸지 않았다.

## 전체 동작의 물리 검증

[기존 계획 재실행](validation/solver-review/panel-baseline.json)과 [한 구간 재최적화](validation/solver-review/panel-optimization.json)를 분리했다. 나머지 구간과 키프레임은 원본 기록을 독립 검증해 사용했다. 새 구간을 넣은 후 기존 보간 캐시를 제거하고 전체 참조를 다시 구성했다. 재최적화 구간의 독립 운동량 잔차는 $8.66\times10^{-12}$, 상보성 잔차는 $1.34\times10^{-14}$이다. 시뮬레이션은 유한 시간 스텝과 샘플 형상 검사를 사용한다. 연속시간 무충돌 증명이나 실제 장비의 인증 결과는 제공하지 않는다.

| 30.581초 MuJoCo 패널 실행 | 보존 계획 | [FDDP를 사용한 구간 교체](validation/solver-review/panel-fddp.json) |
|---|---:|---:|
| 최대 위치 오차 | 3.965 mm | 3.965 mm |
| 최종 위치 오차 | 0.741 mm | 0.742 mm |
| 마지막 지그 수직 지지력 | 19.62 N | 19.62 N |
| 양쪽 패드의 최대 법선력 | 31.286 / 19.333 N | 31.286 / 19.333 N |
| 지그 안착과 전체 릴리스 | 통과 | 통과 |

새 실행의 물체 구속 0개, 물체 구동기 0개, 내부 기구 구속 3개, 부착 이벤트 0건을 확인했다. 하중이 필요했던 샘플에서 그리퍼 접촉 유지율은 99.9956%였다. 두 실행 모두 하이브리드 피드백 모드이며 외란은 없었다. 계산시간 단축과 함께 이 작업의 실행 정확도가 유지됐다. 1회씩의 실행으로 성공 확률의 차이까지 추정할 수 없다. [재계산한 구간 데이터](validation/solver-review/panel-new-interval.npz)에는 관절·물체 상태, 속도, 토크, 시간 간격, 접촉 임펄스가 들어 있다.

## 다음 개선 순서

1. **자유 접근 파지**를 추가한다. 열린 그리퍼 접근, 첫 접촉, 양쪽 압축력 발생, 들어 올리기, 이탈을 시험한다. 위치·각도·마찰·질량 오차를 주고 무접촉 및 저마찰 음성 대조군과 비교한다. 물체 위치 재설정 없이 미끄럼과 낙하율을 측정한다.
2. **상태가 바뀌는 전이**에서 최소 가속도 해와 DDP/FDDP를 비교한다. 지그 안착과 박스 힌지, 다리 삽입을 포함하고 접촉 후보 수, 전환 시점, 반복 수, 최종 목적값, 토크 여유, 물리 실행 성공률을 함께 본다. 타깃 몸체와 손목 도구를 바꿔 같은 설정으로 재검증한다.
3. **접촉 미분과 폐루프**를 분리해 검증한다. [Le Cleac’h·Manchester 등의 CI-MPC](https://arxiv.org/abs/2107.05616), Kim 등의 IROS 2022 CI-DDP, [Carpentier 연구진의 ContactBench](https://github.com/Simple-Robotics/ContactBench), [Crocoddyl](https://github.com/loco-3d/crocoddyl)을 기준으로 마찰, 접촉 모드 경계, 미분 오차를 먼저 검사한다. 이후 수평선 이동과 상태 피드백을 붙여 지연 p95, 마감 초과율, 마진 안쪽 외란에서의 성공률을 평가한다.
4. **앞단과 전체 선택**에서는 초기 접촉 후보와 힘을 동일하게 고정한 채 vertex별 선형계 구조 재사용과 SOCP 검산 비용을 측정한다. P/G 선택까지 다시 열어 전체 계산시간, 검증 통과율과 최종 물리 실행을 기준으로 기본값을 정한다. 특정 장면별 분기나 실패 시 묵시적인 솔버 변경은 넣지 않는다.

## 회귀 검증 기록

pytest가 수집한 고유 테스트 270개를 나누어 실행해 모두 통과했다. 전체를 한 번에 실행한 기록은 아니다. 중복 실행을 중단하면서 한 조립용 source 검사가 인터럽트를 받아 IPOPT 예외가 발생했고, 별도 실행과 최종 재검사에서 통과했다. 처음에 mesh가 없어 건너뛴 세 검사는 고정 리비전의 RBY1과 RB5 형상을 내려받고 다시 실행해 통과했다. RBY1 이동 기반 인계와 RB5 위치 명령 시험은 기존 기능의 회귀 검증이다. 이 로봇들에 대해 이번 FDDP 개선의 효과를 비교하지 않았다. URDF를 만들 때 일부 자세에서 SciPy의 Euler 각 특이점 경고가 발생했다. 물리 모델과 독립 검사는 통과했다.

## 재현

연구 저장소 루트에서 실행한다. 수치 환경과 각 반복의 측정치는 위 표의 JSON에 기록했다. native mesh는 원본 fetch 도구를 사용한다.

```bash
python -m pip install -e '.[full,alternative-solvers,shooting,dev]'
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python tools/fetch_robotiq_assets.py
python tools/fetch_panda_meshes.py
python tools/audit_grasp_physics.py
python tools/compare_solver_profiles.py --stage source --profiles base expand expand-spral --rounds 6 --output outputs/source.json
python tools/compare_solver_profiles.py --task box --stage source --profiles base expand --rounds 4 --output outputs/box-source.json
python tools/compare_solver_profiles.py --task assembly --stage source --profiles base expand --rounds 4 --output outputs/assembly-source.json
python tools/compare_solver_profiles.py --stage target --profiles base expand --rounds 4 --output outputs/target.json
python tools/compare_solver_profiles.py --stage cito --profiles base fddp --rounds 4 --output outputs/cito.json
python tools/qualify_solver.py --stage cito --seed ddp --output outputs/ddp.json
python tools/qualify_solver.py --stage cito --seed minimum_acceleration --output outputs/minimum-acceleration.json
python tools/benchmark_cito_solvers.py --backends ipopt sqp-daqp sqp-osqp sqp-qrqp --repeats 3 --timeout 25 --output outputs/stationary.json
python tools/qualify_solver.py --stage source --backend sqp-osqp --output outputs/source-osqp.json
python tools/qualify_solver.py --stage source --backend sqp-daqp --output outputs/source-daqp.json
timeout 150 python tools/qualify_solver.py --stage cito --backend sqp-osqp --output outputs/moving-osqp.json
python tools/run_controller_replay.py --root docs/validation/research_2026-11-24/plans --output outputs/baseline --task panel --case full --mode baseline
python tools/replay_reoptimized_interval.py --seed fddp --output outputs/changed-interval
python -m pytest -q
```

실패를 검증하는 명령은 종료 코드가 0이 아닐 수 있다. 매 물리 실행에는 새 출력 경로를 사용한다. 새 전체 계획에는 `tools/run_full_scenarios.py`의 `--source-solver ipopt --source-expand --solver ipopt --interval-seed fddp` 옵션을 조합할 수 있다. 기존 기본값은 유지했다. 과거 실험 구성은 기본 시나리오와 차이가 있으므로 정확한 비교에는 위 보존 입력을 사용한다.
