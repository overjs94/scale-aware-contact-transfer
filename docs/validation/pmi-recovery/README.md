# 새 목표 키프레임 사이의 PMI 전이 재검증

> [후속 검증](../pmi-continuity/README.md)에서 남은 조립 OFF 구간을 복구하고 무외란 대조군을 추가했다. 아래에는 변경 전 결과를 보존했다.

[수식과 재현 절차](method.md) · [최초 시도 12건](../pmi-target/panda/summary.json) · [재시도 도구](../../../tools/recover_source_transfer.py) · [기록 검증](../../../tests/test_pmi_recovery_records.py)

## 무엇을 다시 풀었나

3-Panda의 패널 안착, 자유 박스 열기, 가구 조립에서 III-B의 마진을 켠 경우와 끈 경우를 비교했다. 기존 54개 목표 키프레임과 65 mm 공구, 접촉 후보, 시간 격자, 제어기와 실행 기준을 유지했다. 패널은 PPP, 박스와 조립은 GPG로 고정했다. III-C의 목표 하중 검증은 양쪽 모두 유지한다. 입력은 합성한 기능별 접촉 그룹이다. 학습과 접촉 유형 선택의 효과는 이번 시험에서 측정하지 않았다.

첫 시도에서 96개 구간 중 79개가 통과했다. 이 중 3개 전체 계획만 실행할 수 있었다. 이번에는 실패한 구간을 동일한 솔버·모드의 기존 성공 구간에 연결했다. 기존 성공 구간도 파일과 끝점 해시, 동역학, 접촉, 일 평형을 다시 검증했다. 이전 키프레임 결과나 다른 솔버의 해를 누락 구간에 삽입하지 않았다.

- **IPOPT 예측 후 보정**은 목적함수의 대각 곡률과 변수가 3개 이하인 부등식의 곡률을 이용해 초기값을 구한다. 최종 보정에는 원래 문제의 헤시안을 쓴다. CI-DDP가 보정한 경우는 혼합으로 분리했다. 예측에서 이미 수렴해 CI-DDP 반복이 0회였던 [별도 시험](diagnostics/zero-sweep.json)은 제외했다.
- **팔 초기화 보정**은 끝 자세 변화에 맞춰 관절 속도와 토크, 손가락 힘을 다시 구한다. 물체와 같은 링크에 접촉한 지지점이 이동하면 해당 링크를 잡고 있는 그리퍼의 초기 모멘트를 바꾼다. 구동 관절에 대한 희소 최소제곱 보정 후 원래 전이 문제를 푼다. 접촉이 미정인 조립 5번 구간은 세 접촉 후보를 16개 셀에서 최적화하는 restricted CITO다. 접촉 일정이 정해진 구간은 기존 고정 모드 최적화를 유지한다.
- **판정**은 엄격한 솔버 종료, 복원한 구간의 독립 KKT 잔차 네 항목 각각 $10^{-6}$ 이하, 비완화 접촉 잔차 $2\times10^{-6}$ 이하, 독립 동역학 검사 $2\times10^{-5}$ 이하를 요구한다. IPOPT의 허용 수준 종료는 실패다. 기록의 `literal`은 스텝 끝 속도로 적분한 별도 비교식이다. 여기서 검증한 적분식은 관성행렬 제곱근을 사용하는 중심형 PMI와 접촉 좌표계다.

## 끝 자세와 초기화 비교

ON 조건에서 같은 참조 궤적을 사용했다. 각 행의 직접 풀이와 예측 후 풀이는 시작 벡터와 끝점 해시가 같다. 두 열은 초기화 외에 장벽의 시작값과 곡률 처리도 다르다. 시간은 구간 CPU 초다.

| 구간 | 끝 자세 | 직접 IPOPT | 예측 30회 후 IPOPT |
|---|---|---:|---:|
| 박스 4 | 이전 | [통과 44.79](endpoint-control/box/reference-direct.json) | [통과 55.50](endpoint-control/box/reference-staged.json) |
| 박스 4 | 새 목표 | [반복 한도 391.57](../pmi-target/panda/box/on/ipopt/attempts.json) | [통과 48.18](endpoint-control/box/current-staged.json) |
| 삽입 5 | 이전 | [통과 71.10](endpoint-control/assembly/reference-direct.json) | [상보성 초과 191.33](endpoint-control/assembly/reference-staged.json) |
| 삽입 5 | 새 목표 | [반복 한도 201.12](../pmi-target/panda/assembly/on/ipopt/attempts.json) | [허용 수준 종료 161.54](endpoint-control/assembly/current-staged.json) |

관절 위치만 새 끝점에 맞춰 변경한 초기 궤적의 독립 운동량 잔차는 [박스](endpoint-control/box/initial.json)에서 $2.70\times10^{-7}$에서 3.26으로, [조립](endpoint-control/assembly/initial.json)에서 $1.16\times10^{-5}$에서 26.44로 증가했다. 관절의 최대 변화는 각각 0.0170 rad와 0.00629 rad였다. 이 값은 최적화 전의 수치다. 이전 삽입 끝점에서도 2단계 방식의 최종 상보성 잔차가 $4.90\times10^{-5}$였다. 초기값 민감도와 해법의 영향을 함께 보여준다.

조립 ON 삽입에 팔 초기화 보정을 적용하면 두 솔버의 시작점이 일치한다. IPOPT는 23회, 65.43 CPU 초, 목적함수 0.486001470으로 수렴했다. CI-DDP는 IPOPT 예측 없이 67회, 123.09 CPU 초, 목적함수 0.486001459로 수렴했다. 최대 KKT 잔차는 각각 $7.29\times10^{-7}$과 $1.59\times10^{-7}$이다. 두 경우 모두 보정에 최대 10회를 배정하고 솔버에 230회를 남겼다.

## 조립 OFF에서 남은 문제

5번 구간에서는 두 그리퍼의 위치는 유지되고 상판 구형 팁의 [접촉점](diagnostics/assembly-support.json)이 2.000 mm 이동했다. 따라서 물체에 작용하는 모멘트도 달라진다. 위치 이동분에 맞춰 모멘트를 보정한 뒤에도 CI-DDP의 [기본 설정](diagnostics/off-k5-ci-ddp-merit-balanced.json)은 선 탐색에 실패했다. 동일한 초기 벡터에서 장벽 시작값과 하한을 낮추자 [58회에 수렴](diagnostics/off-k5-ci-ddp-merit-lowerbarrier.json)했다. 최대 KKT 잔차는 $7.01\times10^{-7}$이다. [공식 옵션으로 반복한 시험](diagnostics/off-k5-ci-ddp-merit-integrated.json)에서 물리 실행에 사용한 위치·속도·토크·충격량·시간 간격·그리퍼 간격을 모두 재현했다.

IPOPT는 [4번](diagnostics/off-k4-accepted.json)을 복구했지만 [5번](diagnostics/off-k5-ipopt-balanced.json)은 허용 수준에서 종료했다. 독립 검산의 원시 제약 잔차는 $8.43\times10^{-10}$이지만 정상성은 $6.40\times10^{-5}$, 상보성은 $2.08\times10^{-3}$이다. IPOPT가 출력하는 내부 슬랙의 상보성과 구분해서, 원래 제약식과 부호가 있는 승수로 다시 계산한 값이다. [낮은 장벽](diagnostics/off-k5-ipopt-lowerbarrier.json), [승수 초기화 변경](diagnostics/off-k5-ipopt-mubased.json), [SPRAL 선형 풀이](diagnostics/off-k5-ipopt-spral.json)도 통과하지 못했다. 같은 끝점에서 CI-DDP가 해를 찾았으므로 이 관측만으로 물리적으로 불가능한 과제라고 볼 수는 없다.

## 전체 시퀀스

[12건 요약](summary.json) · [장벽 설정과 파일 해시](profiles.json)

전이 통과 구간은 **79/96에서 95/96**으로, 완전한 계획은 **3/12에서 11/12**로 늘었다. 최초에 통과한 패널 3건은 기존 물리 기록을 재검산했다. 새로 복구한 8건은 모두 처음부터 MuJoCo에서 다시 실행했다. 조립 OFF의 IPOPT는 계획 실패로 분모에 포함하되 물리 결과는 비워 두었다.

| 작업 | III-B | 최종 솔버·계획 | 채택 구간 CPU 초 | 첫 실패 포함 CPU 초 | 목적함수 | MuJoCo | 최소 접촉 유지율 | 최소 토크 여유 N·m |
|---|---|---|---:|---:|---:|---|---:|---:|
| 패널 | ON | [CI-DDP](../pmi-target/panda/panel/on/ci-ddp-merit/final/planning.json) | 149.62 | 149.62 | 2.9192090 | [통과](../pmi-target/panda/panel/on/ci-ddp-merit/result.json) | 99.65% | 8.950 |
| 패널 | ON | [IPOPT](../pmi-target/panda/panel/on/ipopt/final/planning.json) | 198.44 | 198.44 | 2.9192103 | [통과](../pmi-target/panda/panel/on/ipopt/result.json) | 99.64% | 8.950 |
| 패널 | OFF | [CI-DDP](../pmi-target/panda/panel/off/ci-ddp-merit/final/planning.json) | 202.56 | 202.56 | 2.9190493 | [통과](../pmi-target/panda/panel/off/ci-ddp-merit/result.json) | 99.63% | 8.940 |
| 패널 | OFF | [IPOPT](panel/off/ipopt/final/planning.json) | 213.43 | 375.91 | 2.9190457 | [통과](panel/off/ipopt/result.json) | 99.61% | 8.940 |
| 박스 | ON | [IPOPT → CI-DDP](box/on/ci-ddp-merit/final/planning.json) | 218.14 | 424.31 | 1.9111229 | [통과](box/on/ci-ddp-merit/result.json) | 100.00% | 1.246 |
| 박스 | ON | [IPOPT](box/on/ipopt/final/planning.json) | 157.13 | 733.45 | 1.9111133 | [통과](box/on/ipopt/result.json) | 100.00% | 1.245 |
| 박스 | OFF | [IPOPT → CI-DDP](box/off/ci-ddp-merit/final/planning.json) | 429.48 | 799.72 | 1.9117935 | [통과](box/off/ci-ddp-merit/result.json) | 100.00% | 1.247 |
| 박스 | OFF | [IPOPT](box/off/ipopt/final/planning.json) | 209.98 | 1141.93 | 1.9117934 | [통과](box/off/ipopt/result.json) | 100.00% | 1.246 |
| 조립 | ON | [CI-DDP](assembly/on/ci-ddp-merit/final/planning.json) | 281.60 | 650.62 | 2.9670104 | [통과](assembly/on/ci-ddp-merit/result.json) | 100.00% | 1.021 |
| 조립 | ON | [IPOPT](assembly/on/ipopt/final/planning.json) | 263.56 | 546.47 | 2.9669180 | [통과](assembly/on/ipopt/result.json) | 100.00% | 1.021 |
| 조립 | OFF | [CI-DDP](assembly/off/ci-ddp-merit/final/planning.json) | 308.90 | 643.58 | 2.9664766 | [통과](assembly/off/ci-ddp-merit/result.json) | 100.00% | 1.021 |
| 조립 | OFF | [IPOPT](diagnostics/off-k5-ipopt-balanced.json) | — | 940.03 | — | 미실행 | — | — |

채택 시간에는 미분 함수 생성, 예측과 초기화 보정을 포함한다. 첫 실패 포함 시간은 최초 시도와 표에 연결한 재시도의 합이다. 각 시도에는 별도 반복 한도를 적용했다. 진단용 추가 시험, 키프레임 생성과 물리 실행은 제외했다. 예측 길이와 장벽 설정은 실패를 관찰한 뒤 선택했다. 박스의 IPOPT → CI-DDP 두 행은 일부 구간에서 두 솔버를 이어 쓴 결과다. CI-DDP 단독 성공률에 합산하지 않는다. 48개 CI-DDP 쪽 구간 중 43개는 IPOPT 예측 없이 통과했고, 박스 5개는 혼합 풀이였다. IPOPT 쪽은 47/48개를 통과했다.

두 계산법이 모두 완주한 5개 조건에서 목적함수의 최대 절대 차이는 조립 ON의 $9.23\times10^{-5}$였다. 채택 구간 CPU 시간으로 보면 패널 ON의 CI-DDP가 IPOPT보다 48.82초 빨랐고, 조립 ON은 IPOPT가 18.05초 빨랐다. 박스는 실패 비용 포함 여부에 따라 순서가 바뀌었다.

## 해석 범위

MuJoCo는 1 ms 간격으로 접촉과 자유 물체를 적분한다. 제어기는 `pmi_root_eigen`을 사용한다. 파지를 위한 부착이나 물체 구동은 없다. 각 작업에서 첫 정지 구간에 ON과 OFF의 공통 목표 하중 반경의 절반으로 0.5초 동안 정현 제곱 펄스를 가했다. 각 물체의 로컬 좌표계에서 $(1,-2,1)/\sqrt{6}$ 방향을 사용하고 초기 자세로 월드 좌표계에 변환했다. 조립은 상판과 다리에 각각 80%와 20%의 힘을 동시에 가했다. 외란은 삽입 중에 작용하지 않는다. 반경은 정적 증명 범위를 나타내며 동적 안정성을 보장하지 않는다.

| 작업 | 펄스 최대 힘 | 실행 결과 |
|---|---:|---|
| 패널 | 0.800 N | 4/4 안착 및 릴리스. 가장 낮은 유지율은 99.608%이며 일부 접촉 표본이 빠졌다. |
| 박스 | 9.353 N | 4/4 개방. 유지율 100%, 최종 힌지 오차 0.0224°–0.0458°. |
| 가구 조립 | 상판 2.928 N, 다리 0.732 N | 3/4 계획 및 실행, 실행한 3건은 모두 릴리스까지 통과. 유지율 100%, 삽입 깊이 25.001 mm, 횡오차 0.355–0.389 mm. |

실행한 11건에서 기록된 관절 토크 포화는 0회였다. 실행 기록의 표본별 접촉 렌치 검사는 11건 모두 통과했다. 전체 시도 기준 ON은 6/6, OFF는 5/6이다. OFF의 한 건은 수치 최적화에서 중단됐다. 물리 실행만 세면 ON 6/6과 OFF 5/5이며, 양쪽이 모두 실행된 다섯 쌍에서는 성공 여부가 갈리지 않았다. 이 결과만으로 외란에 대한 마진의 우위를 주장할 수 없다.

### 패널 접촉이 끊긴 시점

[접촉 시계열 검산](pulse-response.json)에서 접촉은 지정된 공구와 물체 사이 힘의 크기가 0.001 N을 넘은 표본이다. 표의 유지율은 [기존 평가 기준](../../../src/contact_transfer/full_assessment.py)에 따라 P의 계획 법선 반력이 0.1 N을 초과하거나 G가 파지하도록 지정된 구간에서 계산했다. P의 무부하 인계까지 포함하는 `geometric_holding_contact_fraction`의 최저값은 오른쪽 지지점에서 85.84%였다. 두 비율 모두 접촉력으로 판정하며 무부하 표본 포함 여부가 다르다.

패널 4회 모두 2.750–3.250초의 펄스 동안 팔마다 500개 표본을 검사했고 누락은 0개였다. 전체에서 처음 빠진 표본은 9.964초였다. 가장 낮은 유지율은 OFF·IPOPT의 모서리 구형 팁에서 관측했다. 22,713개 중 89개가 누락됐고 한 번에 최대 5 ms였다. 가장 긴 연속 누락은 같은 실행의 오른쪽 아래 지지점에서 23 ms였다. 다음 검토는 21.66초 근처의 계획 법선력, 추종 오차와 지그 하중 인계 시점을 함께 대조하는 것이다. 이 시점 차이만으로 이전 외란의 잔류 영향을 배제할 수는 없다.

### 펄스를 가한 동안 물체가 움직인 거리

[원시 실행으로 계산한 응답](pulse-response.json) · [계산 코드](../../../tools/measure_pmi_pulse.py)

펄스 시작 자세를 기준으로 0.5초 동안의 501개 표본에서 최대 병진 변위를 구했다. 단위는 mm다. 조립의 두 값은 상판과 다리 순이다. 박스는 본체 기준이다.

| 작업 | 최종 솔버 | ON | OFF |
|---|---|---:|---:|
| 패널 | CI-DDP | 0.331 | 0.326 |
| 패널 | IPOPT | 0.330 | 0.325 |
| 박스 | IPOPT → CI-DDP | 1.532 | 1.481 |
| 박스 | IPOPT | 1.532 | 1.481 |
| 조립 | CI-DDP | 1.117 / 0.300 | 1.116 / 0.300 |
| 조립 | IPOPT | 1.117 / 0.300 | 미실행 |

박스 두 쌍에서 ON의 최대 변위가 OFF보다 약 0.051 mm 더 컸다. 외란이 없는 실행의 자연 이동량을 빼지 않은 관측값이다. 이 실험은 정적 평형의 하중 여유가 폐루프 위치 강성까지 높인다는 근거를 제공하지 않는다. 다음 비교에는 동일 계획의 무외란 대조군과 정해 둔 여러 외란 방향이 필요하다.

### 검증 한계

검산 중 Clarabel이 등식 문제에서 반환한 실패 벡터의 노름을 계산할 때 오버플로가 발생했다. [파지력 검증](../../../src/contact_transfer/finger_grasp.py)에서 실패 상태와 비유한 벡터를 먼저 거부하도록 수정했다. 기존과 같은 허용치 안에서 대체 해를 구하고 원래 요구 wrench에 대해 잔차를 다시 계산한다. 수정 전후 실행 기록의 재검산 결과가 일치했다.

각 조합당 결정론적 실행은 한 번이다. 성공 횟수는 이 사례에서의 관측값이며 모집단 성공 확률, 마진의 인과 효과 또는 솔버 속도 순위로 일반화할 수 없다. 하드웨어와 전 구간 연속 충돌 안전성은 검증 범위 밖이다.
