# 3-Panda 조립 삽입의 엄격 수렴과 세 과제의 정지 구간 축소

[후속 비교](../pmi-ipopt/README.md)에서는 자유 강체 중력 일 보정식을 사용해 IPOPT와 CI-DDP가 각각 기존 65 mm 기록에서 수렴했다. 아래의 공통 초기값 비교는 이전 조건의 기록이다.

[수식과 재현 절차](protocol.md) · [실험 설정](protocol.json) · [CI-DDP와 IPOPT 실행 도구](../../../tools/benchmark_strict_pmi.py) · [이전 결과](../pmi-tasks/README.md)

**조립 5→6에서 두 솔버 모두 최적성 허용치 $10^{-6}$을 유지하고 비평활 접촉 검사도 통과했다.** 초기값은 이 조건을 통과한 CI-DDP 해다. 기존 65 mm 궤적을 바로 주면 IPOPT는 수렴하지 못했다. 이 결과의 범위는 공통 초기값을 제공한 비교다.

패널·박스·가구 조립의 전 구간을 다시 최적화했다. 정지 구간 축소 전후 각각 6건씩, 총 12건의 명목 MuJoCo 실행이 모두 성공했다. 전체 비용이 가장 크게 줄어든 과제는 가구 조립이었다. 세 과제에 같은 솔버를 쓰면 전체 계획 CPU 시간 합은 CI-DDP가 1,040.18초에서 827.63초로 20.43%, IPOPT가 903.50초에서 865.96초로 4.16% 감소했다.

표의 결과는 기존 에너지 차 방식에 해당한다. [추가 미분 검증과 보정식의 결과](#자유-강체의-중력-일-계산)는 별도로 기록했다.

## 전체 키프레임 비교

모든 시간은 **CPU 초**다. 각 방식에 공통 초기값을 만드는 비용을 한 번 포함했다. 표의 성공은 처음부터 끝까지 연결한 하나의 명목 실행에서 과제·추종·접촉·한계·기하 판정을 모두 통과한 경우다.

| 과제 | 솔버 | 구간 | 축소 전 | 축소 후 | 감소 | 목적함수 전 | 목적함수 후 | MuJoCo 전 → 후 |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| [패널](data/panel/summary.json) | CI-DDP | 8 | 170.20 | 168.49 | 1.00% | 2.919201801 | 2.919194014 | 1/1 → 1/1 |
| 패널 | IPOPT | 8 | 191.59 | 188.22 | 1.76% | 2.919194796 | 2.919194796 | 1/1 → 1/1 |
| [박스](data/box/summary.json) | CI-DDP | 7 | 199.32 | 190.81 | 4.27% | 1.911255101 | 1.911190289 | 1/1 → 1/1 |
| 박스 | IPOPT | 7 | 293.81 | 285.08 | 2.97% | 1.911176337 | 1.911176330 | 1/1 → 1/1 |
| [가구](data/assembly/summary.json) | CI-DDP | 9 | 670.66 | 468.33 | 30.17% | 2.967167314 | 2.966987792 | 1/1 → 1/1 |
| 가구 | IPOPT | 9 | 418.09 | 392.66 | 6.08% | 2.966944807 | 2.966952259 | 1/1 → 1/1 |

축소 후 패널과 박스에서는 CI-DDP가, 가구에서는 IPOPT가 짧았다. 동일 전이를 두 번 청구하지 않도록 이동·후퇴 계산을 두 조건이 공유했다. 전후는 공통 입력에 대해 각 조건을 별도로 실행할 때의 합산 추정치다. 표본이 적고 CPU 경합이 있어 작은 시간 차이의 재현성은 추가 검증이 필요하다. 과제 간에 목적함수의 크기를 비교하지 않는다. 축소 전후 절대 변화는 최대 0.000180이었다.

| 구간별 자료 | 정지 셀 → 블록 | 정지 CPU 초 전 → 후, CI-DDP | 정지 CPU 초 전 → 후, IPOPT | 초기값 생성 | 축소 후 구간 CPU 합, CI-DDP / IPOPT |
|---|---:|---:|---:|---:|---:|
| 패널 [전](data/panel/before.csv) · [후](data/panel/after.csv) | 48 → 4 | 4.29 → 2.59 | 4.39 → 1.02 | 30.63 | 137.86 / 157.59 |
| 박스 [전](data/box/before.csv) · [후](data/box/after.csv) | 48 → 3 | 10.48 → 1.97 | 10.34 → 1.61 | 0 | 190.81 / 285.08 |
| 조립 [전](data/assembly/before.csv) · [후](data/assembly/after.csv) | 96 → 4 | 206.02 → 3.69 | 27.97 → 2.53 | 116.17 | 352.15 / 276.49 |

구간 번호는 0부터 센다. 조립 6→7에서는 다리 그리퍼가 하중을 넘긴다. 63셀과 마지막 1셀을 구분해 5,225변수가 141변수로 줄었다. 패널 5→6에서도 15셀과 마지막 1셀을 구분했다. 최적화 후 원래 셀 수와 시간을 모두 복원했다. 움직이는 팔이 있는 후퇴 구간은 축소 대상에서 뺐다.

## CITO와 초기값 의존성

박스는 관절이 있는 물체이며 전이의 접촉 모드가 모두 주어져 있다. 7구간은 고정 모드 최적화다. 다른 두 과제에서 접촉 활성 여부를 최적화하는 구간은 아래 두 곳이다. 같은 행의 두 솔버는 동일한 원변수 벡터로 시작했다. 아래 CPU는 공통 초기값 이후 구간 계산만 포함한다.

| 전이 | 솔버 | 반복 | CPU 초 | 목적함수 | 원변수 잔차 | 쌍대 잔차 | 최대 SCC 투영 오차 N·s |
|---|---|---:|---:|---:|---:|---:|---:|
| 패널 안착 | [CI-DDP](data/panel/after/ci-ddp-merit/planning.json) | 8 | 35.20 | 0.384050162 | 6.10e−11 | 1.25e−7 | 1.29e−6 |
| 패널 안착 | [IPOPT](data/panel/after/ipopt/planning.json) | 22 | 50.08 | 0.384054471 | 5.47e−10 | 2.86e−8 | 1.29e−6 |
| 가구 삽입 | [CI-DDP](data/assembly/after/ci-ddp-merit/planning.json) | 88 | 151.53 | 0.486004465 | 6.99e−8 | 1.62e−7 | 2.86e−7 |
| 가구 삽입 | [IPOPT](data/assembly/after/ipopt/planning.json) | 20 | 38.12 | 0.486004500 | 1.25e−9 | 7.87e−7 | 2.79e−7 |

- 패널은 기존 초기값에서 [CI-DDP](data/diagnostics/panel-ci-ddp-merit-fresh.log)가 240회 상한에 걸렸다. [IPOPT의 엄격 수렴 해](data/panel/predictors/1/planning.json)를 두 솔버에 공통으로 줬다.
- 삽입은 2,550변수·4,262제약, 미결정 접촉 48셀이다. 마찰 일 예산과 속도 평활화를 줄여 [CI-DDP](data/assembly/predictors/2/planning.json)가 기존 초기값에서 68회에 통과했다. [IPOPT](data/diagnostics/assembly-ipopt-work.log)는 120회에서 실패했다. 채택한 CI-DDP 해로 두 솔버를 새로 풀었다. [처음](data/diagnostics/assembly-ci-ddp-merit-work.json)과 [정식 옵션으로 재실행](data/diagnostics/assembly-ci-ddp-merit-predictor.json)의 CPU 시간은 116.17초와 126.70초였다. NPZ 전체의 SHA-256이 같았다. 첫 기록에 사용한 엄격 종료와 일 예산 설정을 표시하고 원본도 보관했다.
- [기각된 진단 실험](data/diagnostics/rejected.json)은 별도 탐색 비용이다. 패널 장벽 조정, 승수 보정, 삽입의 다른 접선식과 초기 장벽 변화 등이 포함된다. 탐색 도중 중단한 실험은 집계하지 않았다. 표에 실린 최종 비교는 프로파일을 정한 뒤 통과한 계산만 사용했다. 따라서 무작위 초기값에서의 성공률이나 전역 최적성은 주장하지 않는다.

## MuJoCo 물리 결과

| 축소 후 실제 실행 | CI-DDP | IPOPT |
|---|---:|---:|
| 패널 최종 위치 오차, 전 공구 분리 | [0.322 mm](data/panel/after/ci-ddp-merit/replay/result.json) | [0.345 mm](data/panel/after/ipopt/replay/result.json) |
| 박스 최종 힌지 각도 오차 | [0.0474°](data/box/after/ci-ddp-merit/replay/result.json) | [0.0469°](data/box/after/ipopt/replay/result.json) |
| 가구 삽입 깊이 / 횡오차, 다리 분리 | [25.001 / 0.365 mm](data/assembly/after/ci-ddp-merit/replay/result.json) | [25.001 / 0.344 mm](data/assembly/after/ipopt/replay/result.json) |

12개 물리 실행에서 하중 접촉 유지율 최솟값은 99.63%였다. 자유 물체에 부착 이벤트나 위치 처방은 없었다. 동일하게 사전 지정한 입력을 사용했고, 외란, 랜덤 초기 자세, 다른 로봇 기종과 실물 하드웨어는 이번 검증 범위에서 제외했다. 판정은 이산 표본 기준이다.

## 자유 강체의 중력 일 계산

위 표의 두 솔버는 모두 기존 에너지 차 방식으로 계산했다. 삽입 초기값에서 전체 CasADi와 구간별 미분을 비교한 결과, 라그랑지안 헤시안과 방향 벡터의 곱에서 2,550개 성분 중 82개가 기존 성분별 비교 기준을 넘었다. 최대 차이는 $1.56\times10^{-3}$, 상대 2-노름 오차는 $3.43\times10^{-8}$이었다. 이 진단은 최적화 종료 시점의 원변수·쌍대 잔차와 별도다. 본 비교의 해에 대해 2차 충분조건이나 전역 최적성은 확인하지 않았다.

[해석적 중력 일 옵션](protocol.md#추가-실험에서-사용한-자유-강체-중력-일)을 추가해 자유 강체에서 거의 같은 에너지를 서로 빼는 연산을 없앴다. 같은 방향에서 헤시안 곱의 최대 차이는 $1.09\times10^{-11}$로 줄었다. 두 방향 모두 기존 기준인 절대 $2\times10^{-8}$, 상대 $2\times10^{-9}$를 통과했다. [기존 식](analytic/diagnostics/energy-difference.txt)과 [보정식](analytic/diagnostics/analytic.txt)의 각 행은 평가점, 비교 대상, 기준 최댓값, 최대 차이, 초과 성분 수, 상대 2-노름 오차 순이다. `seed`는 원래 초기값이고 `nowork`와 `only`는 마찰 일 제약의 승수 기여를 각각 제외하거나 분리한다.

- [CI-DDP](analytic/diagnostics/ci-ddp-merit-analytic.json)는 65 mm 궤적에서 직접 시작해 삽입 57회, 120.82 CPU 초, 목적함수 0.486004480, 쌍대 잔차 $6.71\times10^{-7}$로 수렴했다. [IPOPT](analytic/diagnostics/ipopt-analytic.log)는 동일 초기값에서 240회 한도에 도달했다.
- 보정식의 [CI-DDP 초기값](analytic/diagnostics/seed/interval5.npz)으로 다시 풀면 [CI-DDP](analytic/diagnostics/ci-ddp-merit-precise.json)는 52회에 통과했고 [IPOPT](analytic/diagnostics/ipopt-precise.log)는 계산 단계 오류로 종료했다. [기본 장벽](analytic/diagnostics/ipopt-standardbarrier.log)에서도 100회 한도에 도달했다. 초기값 파일은 옵션 이름을 기록하기 전 생성한 파일로, 메타데이터를 제외한 모든 배열이 정식 옵션으로 재실행한 결과와 같다. `stablewarm`은 본 비교의 초기값을 보정식에 준 추가 진단으로, 초기 메타데이터에는 옵션명이 없다.
- 삽입 계산만 교체한 [축소 후 9구간 CI-DDP 계획](analytic/ci-ddp-merit/planning.json)은 별도 초기값 생성 없이 321.45 CPU 초, 목적함수 2.966987807이었다. [명목 MuJoCo 실행](analytic/ci-ddp-merit/replay/result.json)에서 삽입 깊이 25.001 mm, 횡오차 0.365 mm로 다리 릴리스까지 통과했다. 이 한 건은 위 표의 성공률과 시간 집계에서 제외했다. 초기값 생성 비용과 삽입 반복 횟수가 모두 달라져 보정식 단독의 시간 개선으로 해석할 수 없다.
