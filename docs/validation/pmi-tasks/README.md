# 3-Panda 박스 열기와 가구 조립의 전 구간 PMI 검증

[후속 검증](../pmi-strict/README.md)에서는 허용 종료를 끄고 가구 삽입을 다시 풀었다. 이 페이지는 이전 조건의 기록이다.

[구간별 박스 CSV](data/box/intervals.csv) · [구간별 조립 CSV](data/assembly/intervals.csv) · [박스 실행 비교](data/box/summary.json) · [조립 실행 비교](data/assembly/summary.json) · [반복 검증](data/repeats.json)

**질문**　같은 키프레임과 접촉 후보를 주면 어떤 솔버가 실행 가능한 궤적을 더 빨리 얻는가?

두 솔버 모두 새로 계산한 박스 7구간과 가구 조립 9구간을 각각 연결했다. 첫 시도에서 네 조합 모두 한 구간 이상 실패했다. 아래 표는 실패 분석 후 같은 수식과 수치 설정으로 각 솔버에서 통과한 구간을 모은 결과다. **조립 5→6은 최적성 허용치를 완화한 결과**다. 원래 종료 조건에서는 이 구간이 두 솔버 모두 검산을 통과하지 못했다.

| 과제 | 솔버 | 통과 구간 | 솔버 CPU 초 | 채택 구간 CPU 초 | 채택 구간 경과 초 | 목적함수 합 | MuJoCo 성공 |
|---|---|---:|---:|---:|---:|---:|---:|
| 박스 | CI-DDP | 7/7 | 163.83 | 195.62 | 279.09 | 1.911255 | 1/1 |
| 박스 | IPOPT | 7/7 | 266.33 | 300.95 | 517.01 | 1.911176 | 1/1 |
| 가구 | CI-DDP | 9/9 | 372.96 | 425.77 | 906.54 | 2.967227 | 1/1 |
| 가구 | IPOPT | 9/9 | 386.91 | 456.40 | 1041.65 | 2.981474 | 1/1 |

솔버 CPU는 미분 그래프 구성과 솔버 호출을 포함한다. 채택 구간 CPU는 구간 문제 구성부터 해 추출 및 독립 검산까지 포함한다. 경과 시간은 각 구간의 측정값 합이다. 장면 로딩, 키프레임 생성, 기록 파일 입출력과 MuJoCo 시간은 분리했다. 같은 과제 안에서만 목적함수를 비교한다. 고정 모드 구간과 전환 구간 각각의 원래 시간 가중 비용을 합산했다.

채택한 구간 CPU 기준으로 CI-DDP가 박스에서 35.0%, 조립에서 6.7% 짧았다. 조립은 정지한 채 하중을 넘기는 6→7의 영향이 크다. 한 호스트에서 다른 작업과 동시에 실행해 경과 시간의 편차가 크고, 전체 시퀀스 반복 수가 적다. 이 결과로 일반적인 솔버 우위를 결론 내리기는 어렵다.

## 첫 실행과 재시도 비용

| 과제 | 솔버 | 처음 통과 | 첫 실행 CPU 초 | 첫 실행에서 탈락한 구간 번호 | 첫 실행과 최종 재시도 합계 초 | 기록된 추가 실패 포함 초 |
|---|---|---:|---:|---|---:|---:|
| 박스 | CI-DDP | 6/7 | 234.97 | 3 | 286.69 | 586.43 |
| 박스 | IPOPT | 5/7 | 267.08 | 3, 5 | 465.75 | 465.75 |
| 가구 | CI-DDP | 6/9 | 583.26 | 3, 4, 5 | 688.98 | 688.98 |
| 가구 | IPOPT | 6/9 | 349.22 | 3, 4, 5 | 684.97 | 684.97 |

구간 번호는 0부터 시작한다. 첫 실행은 이동 구간 65회, 정지·후퇴 최대 1000회다. 첫 실행에서 실패한 구간의 목적함수는 합산하지 않는다. 첫 실행 자체로는 완성된 궤적이 없어 물리 실행 대상이 0개였다. 표의 마지막 두 열은 재시도 정책의 영향을 보여 준다. 다섯째 열에 적힌 구간을 최종 설정으로 한 번씩 다시 푼 비용과, [채택 계획](data/box/ci-ddp-merit/planning.json)의 실패 이력까지 더한 비용을 구분했다. 박스 CI-DDP 3→4에서 원식을 240회까지 푼 추가 실패만 299.74초다. 별도 수치 진단과 구현 탐색, 반복 측정 비용은 두 열에서 제외했다. 실패를 포함하면 정해진 실행 절차에 따라 시간 순서가 달라진다.

박스 IPOPT는 3→4, 5→6을 원식으로 각각 119회, 104회에 풀 수 있었다. 이 [별도 20초 실행](data/diagnostics/ipopt/direct-box/replay/result.json)도 성공했다. 짝지은 비교에는 동일하게 보정한 3→4를 사용했다. 5→6에서 CI-DDP의 상한도 65회에서 240회로 늘려 별도로 풀었고, 같은 24회에 종료했으며 모든 결정 배열이 일치했다. [기록](data/repeats.json)

## 어떤 최적화를 풀었나

- [65 mm 툴의 입력 자료](../short-tip/plans)는 G–P–G, 3대의 Panda, 2F-85 두 개와 공통 구형 팁 한 개다. 이전 단계에서 정한 접촉점·유형·팔 배정과 양 끝 키프레임을 고정했다. 기존 이동 궤적은 초기값에만 썼다. 이 시험은 Sec. IV와 폐루프 실행을 다룬다. 학습, 수축, refinement, scale transfer, 유형 선택은 다시 수행하지 않았다.
- 두 과제 모두 패널과 같은 중심형 질량 제곱근 PMI와 중점 Signorini–Coulomb 접촉식을 사용했다. 이동 구간의 미분은 CasADi `implicit-sx`, 정지·후퇴는 축소된 고정 모드 문제의 `global`이다. 구간별 새 솔버를 만들었고 미분 캐시는 껐다. 각 해의 `literal`은 구형 말단 속도 적분과의 차이를 나타낸다. 판정에는 동일 PMI로 Pinocchio를 이용해 다시 계산한 `independent`를 사용한다.
- 박스는 8개 키프레임, 112셀 전부 모드가 정해진 궤적 최적화다. 조립은 10개 키프레임, 192셀 중 5→6에서만 접촉 선택이 열린다. 이때 3개의 다리 어깨 접촉 후보 각각을 16셀에서 최적화했다. 나머지 8개 구간은 고정 모드다. 접촉이 이미 정해진 구간에 임의의 접촉 전환을 추가하지 않았다.
- CI-DDP는 저장소의 `ci-ddp-merit` 구현이다. 접촉을 포함한 암시적 다중 사격 문제에서 내부점 단계의 방향을 Riccati 재귀로 계산한다. IPOPT 3.14.11은 MUMPS 5.4.1을 사용했다. 두 솔버는 동일하게 구간 자체를 최적화했다. [CI-DDP](../../../src/contact_transfer/proximal_riccati.py) · [전사](../../../src/contact_transfer/trajectory.py) · [독립 검산](../../../src/contact_transfer/full_validation.py)
- 키프레임 위치 해시, 각 단계 초기 변수 해시, 후보와 격자, 변수·제약 수, PMI 형식, 두 솔버의 물리 초기 상태와 제어기 설정을 비교했다. 검산기는 실제 사용한 해와 궤적 기록의 해시를 대조한다. 계획은 팔의 제어 기준으로 제공하고 물체의 자세는 접촉 동역학으로 결정했다.

## 수치 개선과 한계

이동 구간의 팔마다 $R_k=M(q_k)^{1/2}$, $B=(R_k+R_{k+1})/2$, $z_k=R_kv_k$, $\bar z=(z_k+z_{k+1})/2$, $w=B^{-1}\bar z$다. 원식은 관성 충격량에 $B\bar z\,a$를 더한다. 이때

$$
s=\bar z^\top\bar z,\qquad
d=U(q_{k+1})-U(q_k)-h\,g(q_m)^\top w,\qquad
a=d/s\quad (s>10^{-12}).
$$

거의 정지한 팔에서는 작은 $s$ 때문에 자세·일 오차가 증폭될 수 있다. 박스 3→4, 조립 3→4, 4→5, 5→6에서는 `bounded` 옵션으로 $a$를 독립 변수로 두고 $100(as-d)=0$과 $|a|\le 0.10$을 적용했다. $s\le10^{-12}$에서는 원래 분기와 같이 $a=0$이다. **계수 상한은 추가 제약으로 가능 영역을 줄인다.** 로봇 제조사의 물리 한계가 아니다. 실제 판정은 상한을 이용해 오차를 자르지 않고 원래 비율과 실제 끝점으로 다시 계산한다. [질량 제곱근 커널](../../../src/contact_transfer/discretization.py)과 [암시적 미분](../../../src/contact_transfer/stage_derivatives.py)에 동일한 출력을 반영했다.

조립의 위 세 구간에서는 독립 좌표 적분 등식에 100을 곱했다. 등식 해 집합은 같다. [스케일 조정 전](data/diagnostics/ci-ddp-merit/guard.json)과 [조정 후](data/assembly/ci-ddp-merit/planning.json) CI-DDP의 검산 운동량 잔차는 3→4에서 $2.56\times10^{-4}$에서 $2.95\times10^{-8}$로, 4→5에서 $6.95\times10^{-5}$에서 $1.03\times10^{-8}$로 감소했다.

5→6에서 `bounded-projection`은 미결정 접촉의 법선 충격량 $p$와 갭 보정 속도를 충격량으로 바꾼 $u=\beta v_n$에 대해 다음을 추가한다. $\beta=1\,\mathrm{kg}$은 [독립 투영 검사](../../../src/contact_transfer/signorini.py)와 같다.

$$
pu\le\delta(p+u),\qquad \delta=4\times10^{-7}\,\mathrm{N\,s}.
$$

비음수인 두 양 중 작은 쪽을 $2\delta$ 이하로 제한하는 보조식이다. 접선 마찰 검산까지 보장하지는 않는다. 최종적으로 완화하지 않은 접촉 투영도 검사했다. 장면 이름에 따라 자동으로 전환하는 규칙은 없다. 각 복구 옵션은 명시적으로 지정하며 기본 식을 유지한다.

### 5→6에서 달라진 판정

이 구간은 2,550변수, 4,262제약이다. 두 방법의 초기 벡터 해시가 같다. NLP 원변수 제약 오차 한계는 $2\times10^{-6}$, 별도 동역학·접촉 검산 한계는 $2\times10^{-5}$다. 아래 관찰은 어느 한쪽 기준만 만족하면 충분하다는 해석을 배제한다.

| 종료 조건 | 솔버 | 반복 | CPU 초 | 결과 |
|---|---|---:|---:|---|
| 기본 설정, 최대 100회 | [CI-DDP](data/diagnostics/ci-ddp-merit/strict.json) | 64 | 123.15 | 내부 수렴 후 투영 오차 3.33×10⁻⁵ N·s로 탈락 |
| 기본 설정, 최대 100회 | [IPOPT](data/diagnostics/ipopt/strict.json) | 100 | 166.50 | 반복 한도 초과 |
| 허용 종료 | [CI-DDP](data/assembly/ci-ddp-merit/interval5.log) | 23 | 47.96 | 목적함수 0.486064, 투영 오차 3.64×10⁻⁶ N·s |
| 허용 종료 | [IPOPT](data/assembly/ipopt/interval5.log) | 61 | 162.79 | 목적함수 0.496240, 투영 오차 6.17×10⁻⁷ N·s |

기본 목표 허용치는 $10^{-6}$이며 IPOPT 고유의 acceptable 종료도 구분한다. 예를 들어 조립 4→5는 IPOPT의 기본 acceptable 종료다. 5→6의 별도 허용 종료에서는 이중 잔차 한계 $10^{-3}$, 목적함수 변화 기준 $10^{-5}$를 설정했다. 두 구현의 내부 스케일과 종료 규칙에는 차이가 있다. 최종 이중 잔차는 각각 $6.41\times10^{-4}$와 $6.60\times10^{-4}$, 원변수 제약 오차는 $6.66\times10^{-9}$와 $9.72\times10^{-10}$이었다. 물리 검산 기준은 그대로다. **원래 최적성 정밀도에서 검증을 완료했다는 주장은 할 수 없다.** 시간 비교는 위 두 허용 종료 해를 대상으로 한다. 기본 설정의 실패는 수치적 민감성과 완화된 접촉 조건의 한계를 보여 준다. 물리적 불가능을 입증하지는 않는다.

이 구간을 새 프로세스에서 총 세 번씩 풀었다. CPU 시간 중앙값은 CI-DDP **52.11초**(47.96–65.14), IPOPT **112.78초**(83.04–162.79)였다. 두 방법의 중앙값 비는 2.16이다. 솔버별 세 번의 결정 배열 해시가 일치했다. [기록](data/repeats.json)에는 키프레임 간격과 모든 임펄스, 그리퍼 개도까지 포함한 수치 배열을 비교했다. 반복 실행을 물리 성공 표본에 추가하지 않았다.

### 하중 이전 구간의 별도 최적화

조립 6→7은 상판과 다리를 유지하고 다리 그리퍼를 무부하로 만드는 64셀 문제다. 접촉 집합이 일정한 연속 정지 셀에 동일한 제약과 비용이 있고 셀 간 힘 변화 비용이 없을 때, 같은 결정을 공유하고 비용에 반복 횟수를 곱할 수 있다. `--policy compact`로 5,225변수를 141변수로 줄였다. 복원한 64셀을 모두 검산했다.

| 솔버 | 기본 CPU 초 | 축소 CPU 초 | 기본 비용 | 축소 비용 |
|---|---:|---:|---:|---:|
| [CI-DDP](data/compact/ci-ddp-merit/planning.json) | 199.56 | 2.66 | 0.108028 | 0.107897 |
| [IPOPT](data/compact/ipopt/planning.json) | 14.48 | 2.14 | 0.107870 | 0.107884 |

위 시간은 해당 구간만 측정했다. 전체 실행과 성공률에는 두 솔버 모두 원래 64셀 해를 사용했다. 다음 비교에서 이 축소를 두 솔버에 공통 적용할 가치가 있다.

## MuJoCo 실행

각 과제의 명목 초기 상태에서 솔버당 한 번씩 실행했다. 두 팔은 2F-85로 파지하고 한 팔은 구형 팁으로 지지한다. 세 팔 모두 `hybrid_feedback`, 반력 피드포워드와 관절 임피던스, `pmi_root_eigen` 중점 토크 예측을 적용했다. MuJoCo 4.0.0이 1 ms 주기로 물체와 접촉을 적분했다. 물체 액추에이터와 물체 고정 등식, 강제 부착, 자세 지정, 외란을 사용하지 않았다. 릴리스 명령 시간은 0.12초다.

| 과제 | CI-DDP | IPOPT |
|---|---|---|
| 20.001초 박스 열기 | [각도 오차 0.0498°](data/box/ci-ddp-merit/replay/result.json) | [각도 오차 0.0469°](data/box/ipopt/replay/result.json) |
| 30.381초 가구 조립 | [삽입 25.001 mm, 횡오차 0.344 mm](data/assembly/ci-ddp-merit/replay/result.json) | [삽입 25.001 mm, 횡오차 0.339 mm](data/assembly/ipopt/replay/result.json) |

네 번 모두 필요한 접촉 유지율은 100%였다. 최소 구동기 여유는 박스에서 약 1.25 N·m, 조립에서 약 1.02 N·m였다. 각 과제에서 두 솔버 모두 성공했지만 명목 조건 한 건씩이므로 성공 확률의 차이를 추정할 수 없다.

박스 몸체는 자유 물체이며 목표 60°의 수동 힌지를 사용한다. 가구는 상판과 다리 두 자유 물체이며 릴리스 후 상판이 다리를 지지하는지 검사한다. 성공은 [공통 평가기](../../../src/contact_transfer/full_assessment.py)의 전체 판정이다. 모든 물체의 최대 위치·각도 오차 8 mm와 0.06 rad 이내, 필요한 접촉 유지율 99% 이상, 구동기 한계·그리퍼·접촉력·과제·샘플 기하 검사를 통과하고 예상 밖 접촉이 없어야 한다. 연속 충돌 회피, 외란 강건성, 다른 로봇과 하드웨어를 보증하지 않는다.

## 재현

Python 3.12.14, CasADi 3.7.2, Pinocchio 4.1.0, NumPy 2.3.5, SciPy 1.17.0, Xeon Platinum 8573C 공유 CPU에서 측정했다. 각 솔버 프로세스는 논리 CPU 하나에 고정했다. [패널 설정](../pmi-implicit-sx/README.md)과 같이 네이티브 중점 제어기 빌드 환경이 필요하다. 저장소 루트에서 다음과 같이 실행한다. 새 폴더를 사용한다.

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
base=(--policy auto --matched-pmi --update contact_pmi_scc_centered --derivatives implicit-sx --budget 420)
run_pmi_intervals() {
    python tools/benchmark_sequence.py "${base[@]}" --task "$1" --backend "$2" --output "$3" "${@:4}"
}
run_pmi_intervals assembly ci-ddp-merit runs/first
run_pmi_intervals assembly ci-ddp-merit runs/moves --indices 3 4 --motion-iterations 100 --work-form bounded --integration-scale 100
run_pmi_intervals assembly ci-ddp-merit runs/insertion --indices 5 --motion-iterations 100 --work-form bounded-projection --integration-scale 100 --acceptable
python tools/collect_pmi_sequence.py --first runs/first --output runs/whole runs/moves runs/insertion
python tools/replay_sequence.py --input runs/whole --output runs/whole/replay --torque-integration pmi_root_eigen --release-duration .12
```

첫 실행에서 실패한 구간이 있으면 종료 코드 1과 각 실패 사유가 저장된다. 위 예시는 이 호스트에서 실패했던 3, 4, 5번을 대상으로 한다. 수집기는 성공한 구간을 덮어쓰거나 일부만 성공한 계획을 실행하지 않는다. 같은 절차에서 `ipopt`와 별도 출력 폴더를 사용하면 두 번째 계획을 얻는다. 엄격한 비교에서는 5번의 `--acceptable`을 뺀다. 박스는 3번에 `--work-form bounded --motion-iterations 100`, 5번 재시도에는 `--motion-iterations 240`을 사용한다. 64셀 정지 구간은 `--policy compact --indices 6`으로 분리한다.

저장한 계획만 재실행할 수도 있다. 개별 해 NPZ와 입력·결과 JSON을 제공한다. 대형 원본 실행 배열은 저장소에 포함하지 않고 해시를 남겼다. 새 실행의 경과 시간과 파일 해시는 달라질 수 있다.

```bash
for task in box assembly; do
    for solver in ci-ddp-merit ipopt; do
        folder="runs/$task/$solver"
        mkdir -p "$folder"
        cp "docs/validation/pmi-tasks/data/$task/$solver"/{planning.json,interval*.npz} "$folder/"
        python tools/replay_sequence.py --input "$folder" --output "$folder/replay" --torque-integration pmi_root_eigen --release-duration .12
    done
    python tools/audit_pmi_tasks.py --task "$task" --ddp "runs/$task/ci-ddp-merit" --ipopt "runs/$task/ipopt" --output "runs/$task/summary.json" --intervals "runs/$task/intervals.csv"
done
```

[검산 코드](../../../tools/audit_pmi_tasks.py)는 실제 MuJoCo 기록에서 계획 ID를 재구성하고 두 솔버의 초기 상태, 제어기, 컴파일된 모델과 모든 구간의 해시를 확인한다. `python -m pytest -q tests/test_pmi_task_records.py`는 저장소에 포함된 결과를 오프라인에서 검사한다. [추가 진단](data/diagnostics)에는 반복 상한 연장, 수치 스케일과 종료 설정의 영향을 분리한 실행을 담았다.
