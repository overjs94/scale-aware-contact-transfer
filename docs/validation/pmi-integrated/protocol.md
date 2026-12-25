# 재현과 판정 기준

[결과](README.md) · [설정](protocol.json) · [가구 조립 비교 도구](../../../tools/benchmark_pmi_integrated.py) · [혼합 로봇 인계와 외란 도구](../../../tools/benchmark_pmi_handover.py)

## 실행 환경

저장소 루트에서 실행한다. CasADi와 IPOPT, Clarabel, Pinocchio, MuJoCo 및 C++/Eigen 환경이 필요하다. [조립 실행](../pmi-ipopt/method.md)과 [혼합 기종 모델 준비](../realization/protocol.md)에 사용한 Panda, RBY1, RB5 충돌 메시를 먼저 준비한다. 이 기록은 MuJoCo 4.0.0의 1 ms 간격으로 측정했다. 모든 실행에는 새 출력 디렉터리를 사용한다.

~~~bash
export PYTHONPATH="$PWD/src:$PWD/tools"
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
root=$(mktemp -d)
python tools/benchmark_pmi_integrated.py --output "$root/assembly"
for method in ipopt ci-ddp-merit; do
  python tools/run_sequence.py --task mix --backend "$method" --strict-pmi \
    --shared-tool --mode material --lift-config configs/transfer-lift-reserve.json \
    --output "$root/plans/rb5-$method"
done
python tools/benchmark_pmi_handover.py --root "$root/plans" --case mix \
  --output "$root/variations" --workers 4
python tools/benchmark_pmi_handover.py --root "$root/plans" --case mix \
  --output "$root/variations" --audit
python tools/benchmark_pmi_handover.py --root "$root/plans" --case mix \
  --output "$root/shorter" --workers 4 --seconds 0.2
python tools/benchmark_pmi_handover.py --root "$root/plans" --case mix \
  --output "$root/shorter" --seconds 0.2 --audit
python tools/compare_handover_feedback.py --root "$root/plans" --variations "$root/variations" \
  --output "$root/shorter" --audit-only
~~~

0.4초 조건의 명목 실행은 계획을 생성한 `run_sequence.py`의 기록을 사용한다. 0.2초 조건은 명목·외력·초기 위치 오류를 모두 새로 실행한다. 각 조건에서 계산한 `summary.json`은 원시 실행의 해시, 입력 모델, 초기 상태, 관절 포화 표본 수와 판정을 담는다. `feedback.csv`와 `feedback.json`은 −Y 조건의 1 ms 데이터와 극값이다. [그림 생성 코드](plot_feedback.py)는 이 디렉터리의 `handover/feedback.csv`와 NumPy, Matplotlib을 사용한다.

조립 명령은 기본적으로 순차 실행한다. 이번 계측은 [설정](protocol.json)의 두 묶음을 솔버별 독립 프로세스에서 동시에 실행했다. 각 프로세스가 보관 자료를 한 번 읽고, 같은 묶음을 세 번 최적화했다. 첫 묶음은 첫 계산 → 재사용 → 캐시 끔, 두 번째는 첫 계산 → 캐시 끔 → 재사용 순이다. 조립의 실제 실행은 솔버별 첫 계획이 완성된 후 시작했다. 표의 시간은 각 구간에서 측정한 프로세스 CPU 시간의 합이다. 모델 입력 로딩, 저장 후 재검사, MuJoCo와 기각된 탐색 실험은 제외한다. 공유 호스트에서 다른 작업도 함께 실행되어 CPU 시간에도 편차가 있다. 같은 작업을 한 번씩 측정한 비교로, 속도 차이의 통계적 유의성을 평가하지 않았다.

## 조립의 수식과 재사용 범위

재료와 접촉 배치, 키프레임, 초기 운동은 [65 mm 기록](../short-tip/plans/assembly/full)에서 읽는다. 초기 벡터와 끝점을 각 구간에서 대조하고 해를 새로 구한다. 0, 6, 7번 정지 구간은 같은 접촉 조건에 해당하는 셀을 각각 1, 2, 1개로 묶은 뒤 원래 16, 64, 16개 셀로 복원한다. 토크, 시간, 위치, 속도, 임펄스가 묶음 내에서 같아야 한다. 이동 다섯 구간에는 [중심형 PMI의 암시적 미분](../pmi-implicit-sx/README.md)을 사용한다. 정지와 릴리스 후 후퇴는 직접 미분하므로 캐시 적중 수에 포함하지 않는다.

연속 키프레임마다 모든 셀의 부착, 유지, 미끄럼과 접촉 후보를 검사한다. 해제 시점이나 접촉 여부가 남아 있으면 restricted CITO를 사용한다. 4→5는 고정 모드 궤적 최적화, 5→6은 접촉 전환이 있는 삽입이다. 두 구간에서 자유 물체에 대한 중력 일은 [해석식과 두 단계 IPOPT](../pmi-ipopt/method.md)를 따른다. 중력에 의한 일은 질량중심 위치를 사용해 다음과 같이 계산한다.

$$
W_g = m g^\top (p_{C,k+1}-p_{C,k}),\qquad
p_{C,k}=p_k+R_k r_C.
$$

이는 중력 위치에너지의 감소량과 같다. [실제 코드](../../../src/contact_transfer/discretization.py)는 중점 일과의 차만 해석적으로 계산한다. 단위 쿼터니언에서 $K=[h\omega]_\times$, $\theta=\|h\omega\|$, $c=(1-\mathrm{sinc}(\theta/2))/\theta^2$이고 $\mathrm{sinc}(x)=\sin(x)/x$다. $G$는 운동방정식 좌변의 중력 항이다.

$$
\Delta_{\rm work}= h c\,G(q_{1/2})^\top
\begin{bmatrix} -\theta^2 \omega \\ K^2 v_{\rm lin}\end{bmatrix},
\qquad c(0)=1/24.
$$

이는 일정한 물체좌표계 트위스트로 움직이는 자유 강체에 대한 식이다. 쿼터니언 정규화 조건을 벗어나는 탐색 중에도 미분이 맞도록 코드에서는 $1-\|q_{\rm quat}\|^2$에 비례하는 항을 유지한다. 작은 변위에서 두 큰 에너지를 뺄 때 생기는 손실을 줄인다. 팔의 질량행렬 제곱근과 중점 일 보정은 그대로 유지한다. 예측 20회는 IPOPT 총 240회 한도 안에 포함된다. 두 단계 IPOPT에서 원래 문제의 KKT 잔차를 전역 자동미분으로 다시 구한다. 다른 구간에서는 각 솔버의 엄격 종료와 원변수·쌍대 잔차를 검사한다. 솔버 허용치는 $10^{-6}$, 별도의 Pinocchio 기반 동역학·접촉 잔차 상한은 $2\times10^{-5}$이다. 원고의 후단 속도 적분식과 직접 비교한 별도 진단 항목 `literal`은 중점 적분과 일반적으로 다르다. 이 실험은 PMI 변형을 대상으로 한다.

캐시는 정확한 야코비안과 라그랑지안 헤시안 함수만 같은 프로세스 안에서 보관한다. 매번 초기값부터 새 최적화 문제와 솔버를 만들고, 예측용 헤시안도 다시 만든다. [키 구성](../../../src/contact_transfer/stage_cache.py)은 변수 순서 정규화 후 목표·제약식·경계·커널·희소 구조·미분 설정을 포함한다. 입력 수치와 승수, 최적해는 저장하지 않는다. 각 솔버에서 세 번의 결과 파일이 바이트 단위로 일치해야 물리 실행 하나에 연결한다. 반복 계산을 물리 성공 횟수에 더하지 않는다.

## 혼합 로봇과 외란 한계

0–2초는 전 접촉이 유지되는 정지 상태다. 2–6초는 패널을 60 mm 들어 올리는 고정 모드 운동이다. 6–8초는 외부 지지점을 뗄 시점을 모르는 6셀 CITO다. 정지 구간은 네 셀에 대한 힘·토크를 한 묶음으로 최적화한다. 움직이는 구간에서 양쪽 솔버가 같은 분석적 중력 일을 사용한다. 접촉 상태가 미정인 셀을 포함하는 구간에서만 `bounded-projection`, 적분 행 스케일 100, 마찰 일 $10^{-10}$ J, 마찰 속도 평활화 $10^{-9}$ m/s를 사용한다. 법선 간극 곱 제한은 $10^{-8}$ N·s·m를 유지한다. 주행 전 인계 중에는 계획기가 베이스와 몸통이 정지한다고 가정한다. MuJoCo에서는 공통 몸통·바퀴·자유 베이스와 패널을 포함하고 부착 등식을 쓰지 않는다. 팔은 위치 명령을 받으며 구형 팁에는 측정력 기반 어드미턴스 제어를 적용한다. 계획과 실행의 점 접촉 마찰계수는 모두 0.8이다.

외력 크기는 **목표 로봇의 최적 궤적을 고정한 뒤** 측정한다. 작은 모형의 마진을 옮기지 않는다. 공동 운반 8셀의 중점마다 $f_i=P_i/h$를 물체가 로봇에 가한 접촉좌표계 반력으로 두고 점 접촉은 모멘트 성분을 0으로 확장한다. $J_i$는 로봇 속도에서 물체 속도를 뺀 상대속도 야코비안이다. 물체 블록에서 $A_i=-J_{i,o}^\top$, 구동 관절에서 $T_i=B^\top J_i^\top$로 두고, 계획 토크와 반력으로 공칭 하중을 복원한다.

$$
b_k=\sum_i A_i f_i,\qquad
u_k=\tau_k+\sum_i T_i f_i.
$$

모멘트 우선의 월드 좌표계 외란을 패널 원점에 가한다. $E_k$는 그 원점의 월드 정렬 야코비안 전치이고 $D=\operatorname{diag}(0.15,0.15,0.15,1,1,1)$이다. 처음 세 성분은 N·m, 다음 세 성분은 N이다. 각 꼭짓점에는 독립적인 반력 변수가 있다.

$$
\begin{aligned}
\max_{\rho\ge0, f_i^s}\quad &\rho\\
\text{subject to}\quad
&\sum_i A_i f_i^s=b_k+\rho E_k D s,\\
&-\tau_{\max}\le u_k-\sum_i T_i f_i^s\le \tau_{\max},\\
& f_i^s\in\mathcal F_i,\qquad s\in\{-1,1\}^6.
\end{aligned}
$$

[Clarabel 검산](../../../src/contact_transfer/generalized_conic.py)은 점 접촉의 원형 마찰 원뿔과 2–40 N 법선력, 그리퍼의 힘 상자와 0.1 N·m 모멘트 여유, 각 팔의 URDF 토크 제한을 포함한다. 두 방법과 모든 셀의 Y축 한계 중 최솟값의 50%를 사용한다. 3.75–4.25초에 한 번씩 서로 다른 실행에서 부호를 바꿔 월드 Y 방향으로 $F(t)=\pm F_{\rm peak}\sin^2(\pi(t-3.75)/0.5)$를 작용시킨다. 이론적 충격량 크기는 $0.25 F_{\rm peak}$ N·s다. 별도 두 실행은 초기 패널 위치만 월드 Y 방향으로 ±1 mm 옮긴다. 동일한 기준 궤적과 이득을 유지하며 측정이 시작된 이후 물체 자세를 수정하지 않는다.

이 마진은 고정된 동역학 하중에서 반력 재분배가 가능한 범위다. 제어기가 해당 꼭짓점 해를 자동으로 구현한다는 보장은 없다. 손 시연 학습, 무마진 대비 인과 효과, 주행 중 전신 PMI, 하드웨어 검증은 포함하지 않는다.

## 지지점 어드미턴스 비교

[제어 코드](../../../src/contact_transfer/transfer_lift.py)의 두 지지점에서 세계좌표계 공구 반력의 측정값과 기준값 차이를 $e_f$로 둔다. $h=0.001$ s이고 $T_a$가 비교 대상이다.

$$
\delta x_{k+1}=\Pi_{\|x\|\le 0.006}
\frac{\delta x_k+0.003\, h\, e_{f,k}}{1+h/T_a},
\qquad
q_d^+=q_d+J_p^\top(J_pJ_p^\top+0.02^2I)^{-1}\delta x_{k+1}.
$$

도구별 힘 오차는 초기 0.6초, 외부 지지 팔은 이탈 시작 시각 이후에도 0으로 설정한다. $T_a$를 바꾸면 잔류 변위의 감쇠와 일정한 힘 오차에 대한 정상상태 변위가 함께 변한다. 이 실험만으로 두 효과를 분리할 수 없다. 최종 자세, 유지율, 릴리스, 토크, 기울기, 관통 검사와 각 공구별 측정 렌치 한계를 모두 통과해야 성공이다. [실행 검사](../../../tools/replay_lift.py)는 접촉 유지율 95% 초과, 위치 15 mm 미만, 각도 0.08 rad 미만을 요구한다. 그리퍼 모멘트 성분의 물리 한계는 1 N·m이고 측정 초과분은 0.01 N·m 미만이어야 한다.
