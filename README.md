# Scale-aware contact transfer

**[설정 기반 다중 로봇 검증](docs/validation/workcells/README.md)** · 3-Panda와 도킹한 RBY1 + RB5-850E, 패널·박스·가구 조립, [장착·공구·제어 설정](configs/workcells/README.md)

**[PMI 제어 주기와 이동 중 외란 검증](docs/validation/pmi-cycle/README.md)** · 3-Panda 지그 반력, RBY1 직선 주행, [제어 수식 및 재현 절차](docs/validation/pmi-cycle/method.md)

**[공통 마진에서의 ON/OFF 외란 비교](docs/validation/pmi-envelope/README.md)** · 패널 안착과 이탈, 1 ms 그리퍼 검산, [제어 수식·재현법](docs/validation/pmi-envelope/method.md)

**[지그 반력 기반 재분배와 새 외란 검증](docs/validation/pmi-handoff/README.md)** · 3-Panda 세 과제와 RBY1·RB5-850E 인계, [수식 및 재현 절차](docs/validation/pmi-handoff/method.md)

**[패널 외란 대응과 지그 인계 검증](docs/validation/pmi-response/README.md)** · 3-Panda의 동일 계획 4개와 제어 설정 3가지, 1 ms 접촉력 검산 및 [재분배 수식](docs/validation/pmi-response/method.md)

**[PMI 삽입 수렴과 접촉 유지 검증](docs/validation/pmi-continuity/README.md)** · 3-Panda 전이 96구간, 다방향 외란 응답 및 RBY1·RB5-850E 비교

**[PMI 전이 실패 구간 재검증](docs/validation/pmi-recovery/README.md)** · 새 키프레임의 초기화, 엄격한 수렴 판정과 MuJoCo 실행 · [재현 방법](docs/validation/pmi-recovery/method.md)

**[접촉점·관절 자세 동시 최적화와 이동 베이스 PMI](docs/validation/pmi-target/README.md)** · 동일 외란의 원시 접촉 검산과 [수식 및 재현 명령](docs/validation/pmi-target/method.md)

**[고정 제어기 외란 검증과 계획 단계 토크 여유](docs/validation/pmi-heldout/README.md)** · RBY1·RB5의 질량·마찰 변화, 주행과 3-Panda 작업 검증 · [수식 및 재현 절차](docs/validation/pmi-heldout/method.md)

**[관절 포화 방지와 wrench margin 비교](docs/validation/pmi-margin/README.md)** · RBY1·RB5 지지 동작의 제어기 검증과 Sec. III-B 마진 제약 유무에 따른 동일 외란 비교를 담았습니다. [수식과 실행 방법](docs/validation/pmi-margin/method.md)

**[PMI 미분 그래프 재사용과 RBY1·RB5 하중 인계](docs/validation/pmi-integrated/README.md)** · 조립 전 구간의 첫 계산과 반복 계산, 혼합 로봇의 외력 및 초기 위치 변화 실험을 비교했습니다.

**[가구 삽입 IPOPT 독립 수렴 검증](docs/validation/pmi-ipopt/README.md)** · 두 솔버가 동일한 65 mm 기록에서 각각 출발합니다. [수식과 재현 절차](docs/validation/pmi-ipopt/method.md)

**[3-Panda 엄격 수렴과 정지 구간 축소 비교](docs/validation/pmi-strict/README.md)** · 패널 안착과 가구 삽입의 공통 초기값 생성 비용을 포함해 CI-DDP와 IPOPT를 비교했습니다. [검증 절차와 수식](docs/validation/pmi-strict/protocol.md) · [실험 설정](docs/validation/pmi-strict/protocol.json)

**[이전 박스 열기와 가구 조립 전 구간 PMI 비교](docs/validation/pmi-tasks/README.md)** · 3-Panda에서 CI-DDP와 IPOPT의 16개 구간별 시간·목적함수, 실패 내역과 MuJoCo 실행을 비교했습니다. 네 명목 실행은 모두 성공했습니다. 조립의 접촉 전환 한 구간은 최적성 허용치 완화가 필요했습니다.

**[미분 그래프 재사용과 캐시 검증](docs/validation/pmi-reuse/README.md)** · 3-Panda 패널 안착 CITO를 20회 풀었습니다. 캐시를 끈 반복 실행과 비교해 솔버 CPU 시간이 CI-DDP는 45.3%, IPOPT는 50.7% 줄었습니다.

**[관절 PMI 미분 가속과 안착 CITO 검증](docs/validation/pmi-implicit-sx/README.md)** · 3-Panda 패널 안착에서 미분 방식을 바꿔 CI-DDP의 평균 CPU 시간을 110.17초에서 37.60초로 단축했습니다. IPOPT 비교와 MuJoCo 실행 기록도 함께 공개합니다.

**[CI-DDP 수렴 개선과 3-Panda 패널 검증](docs/validation/pmi-riccati/README.md)** · 원변수·승수를 함께 푸는 Riccati 재귀와 선 탐색 수정, 네 구간의 IPOPT 비교, MuJoCo 안착·릴리스 결과를 정리했습니다.

**[PMI 미분 가속과 2F-85 릴리스 검증](docs/validation/pmi-stagewise/README.md)** · 이동·안착 두 구간의 IPOPT 합산 CPU 시간과 [그리퍼 토크·접촉력](docs/validation/pmi-stagewise/data/release/release.svg)을 비교했습니다.

**[대칭형 관절 PMI와 평면 접촉 검증](docs/validation/pmi-centered/README.md)** · 관절 적분 오차, 연산 시간, 패널의 접촉과 안착을 비교했습니다.

**[Lee 등의 T-RO 접촉식과 PMI 검증](docs/validation/pmi-scc/README.md)** · 대표 속도에 맞춘 접촉 조건, 3-Panda 패널의 구간별 검산 및 MuJoCo 비교를 정리했습니다.

**[IJRR 관절 PMI와 Eigen 제어 검증](docs/validation/pmi-native/README.md)** · [관성행렬 제곱근 변환과 중점 제어 수식](docs/validation/pmi-native/protocol.md), 세 팔의 1 kHz 마감 측정, 계획 시간과 MuJoCo 실행을 정리했습니다.

**[PMI 계획과 토크 제어의 MuJoCo 비교](docs/validation/pmi-control/README.md)** · 패널의 같은 9개 키프레임에서 계획 이산화와 토크 예측을 독립적으로 변경합니다. [수식과 재현 절차](docs/validation/pmi-control/protocol.md)에서 두 옵션, 접촉 일, 수렴 한도와 검증 범위를 확인할 수 있습니다.

**[65 mm 패널의 적분법과 PMI 검증](docs/validation/integration-65/README.md)** · 동일한 키프레임 9개로 7가지 적분법을 비교했습니다. [수식과 재현 절차](docs/validation/integration-65/protocol.md)에 원고 식 (17)과의 차이, 접촉이 한 일, MuJoCo 실행 조건을 정리했습니다.

**[65 mm 접촉 실현과 실행 검증](docs/validation/realization/README.md)** · RBY1과 RB5·Panda의 하중 인계, 접촉력 여유, 솔버별 실행 결과와 [전신 운반 수식](docs/validation/realization/protocol.md)을 정리했습니다.

**[전환 솔버 비교와 65 mm 혼합 로봇 검증](docs/validation/transition-65/README.md)** · 패널·조립의 접촉 전환, G/P/P 수치 실패 복구, 외란 시험과 RBY1·RB5 인계를 정리했습니다.

**[65 mm 공통 구형 팁 실험과 솔버 검증](docs/validation/short-tip/README.md)** · 세 과제의 새 계획, MuJoCo 결과, 재현 명령을 제공합니다. 기존 165 mm 실험은 당시 형상으로 보존했습니다.

**[공저자용 보고서·수식 안내](docs/README.md)** ·
[기술 보고서 PDF 6편](docs/reports/README.md) ·
[과제별 실험 데이터](docs/validation/README.md)

논문 결과를 검토할 때는 [전체 시퀀스 비교 PDF](docs/reports/contact-transfer-sequence-cito.pdf)와
[실측 결과 및 실패 조건](docs/sequence-cito.md)을 함께 확인해 주세요.

[최신 프레임워크 코드](https://github.com/overjs94/scale-aware-contact-transfer/tree/main) ·
[시뮬레이션 홈페이지](https://overjs94.github.io/Contact_contraction/) ·
[솔버와 제어기 비교](https://overjs94.github.io/Contact_contraction/evaluation/sequences/)

현재 개발 기준은 `main`입니다. 새 작업은 최신 `main`에서 시작하고 PR의 대상도 `main`으로 지정합니다.

**[Blender Cycles 로컬·서버 실행](docs/local-cycles.md)** ·
[148개 기록 갤러리](https://overjs94.github.io/Contact_contraction/evaluation/gallery/) ·
[오픈소스 솔버 연구와 실측 비교](docs/open-solver-plan.md)

`tools/render_recording.py`는 시뮬레이션의 execution.npz, 뷰어 JSON 또는 동기화된 실험 로그를
읽어 같은 URDF 시각 형상과 스튜디오로 JPEG 및 MP4를 생성합니다. 실험용 예제는
시뮬레이션 기록으로 만들었습니다. 실기와 GPU 검증은 남아 있습니다.

**[네 단계의 수식과 재현 방법](docs/four-stage-evaluation.md)** ·
[접촉 유형과 솔버 비교](https://overjs94.github.io/Contact_contraction/evaluation/four-stages/) ·
[상하부 깊이가 같은 박스 3D 재생](https://overjs94.github.io/Contact_contraction/?model=clamshell)

세 Panda의 물리 실행을 대상으로 G/P 공구와 팔 배정, 자세·힘 최적화, 전이 계획의 결과를 구분합니다.
구형 팁과 그리퍼 조합은 시퀀스 전체에서 유지합니다. DDP·FDDP·CSQP는 전이 초기화 옵션입니다.
기준 패널, 자유 박스, 조립의 비교와 새 박스의 접촉 제거 시험을 [검증 기록](docs/validation/four-stages/)에 보존합니다.

**[Evaluation & Cycles renders](https://overjs94.github.io/Contact_contraction/evaluation/)** · [재현 절차와 검증 범위](docs/evaluation-suite.md) · [그리퍼 물리와 솔버 수식](docs/solver-review.md)

패널·박스·가구 조립의 MuJoCo 측정 상태를 URDF 시각 형상으로 렌더링했습니다.
III-B의 IPOPT 경로에만 CasADi SX 전개를 기본 적용했습니다. 이전 설정은
`--no-source-expand`로 재현할 수 있습니다. IV의 Crocoddyl FDDP는 선택 가능한
경로 시간 초기화 기법이며 최종 접촉 궤적은 기존 동역학 제약과 함께 풉니다.
단계별 계산시간, 미통과 조건, 패널 물리 재실행을 별도로 보고합니다.

URDF 기반 동역학·기구학과 논문의 Sec. III-B–IV를 위한 연구용 Python 패키지입니다.
로봇별 System_Param의 질량·관성·축·링크 길이를 재작성하지 않고 URDF에서 읽습니다.

`0.2.0a3` framework alpha는 원본 코드에 **Apache-2.0**을 적용하고, 공통 알고리즘과
task/solver/controller 설정, schema 2 캐시 provenance를 분리합니다.
[설치·설정·solver 선택·배포 범위](docs/framework-deployment.md)를 확인하십시오.
번들 로봇 모델과 선택적 CRISP/SNOPT의 upstream 조건은 별도로 유지됩니다.
[현재 source·수식 대조·ablation·외란 검증 보고](docs/research-validation-2026-11-24.md)에는
세 과제의 source 검산과 hybrid 제어 MuJoCo 통과 결과를 기록했습니다.
박스/조립은 19개의 물리 P site를 3개 functional group으로 묶은 명시적 source 확장 모델입니다.
기존 대표 P 세 개만의 문제는 infeasibility certificate와 함께 보존합니다.
원고 수식의 문자 그대로의 전체 검증은 아직 성립하지 않으며,
CRISP는 선택적 bridge이고 이 세 과제의 실행 엔진은 MuJoCo입니다.

```bash
pip install 'dist/scale_aware_contact_transfer-0.2.0a3-py3-none-any.whl[full,alternative-solvers]'
contact-transfer doctor
contact-transfer assets
contact-transfer config --task panel
contact-transfer run --task panel --solver ipopt --conic-solver clarabel
```

Wheel은 `python -m build`로 생성합니다. 이 변경은 PyPI registry 공개를 의미하지 않습니다.
이하의 실행 기록은 각각에 명시된 이전 revision과 검증 범위를 유지합니다.

**온라인 반력 재분배:** [구조도·제어 수식·힘 예산·검증 범위](docs/controller-allocation-2026-11-24.md).
측정 상태와 접촉력으로 외란을 추정하고, 공통 P/G cone QP로 팔 사이 힘을 배분합니다.
그리퍼의 hardware 한계와 planning/online 운용 예산을 분리했으며 기본 동작은 보존합니다.
박스의 기존 jaw 목표는 24 N이었습니다(이전 보고의 18 N 표기를 정정).
기존 최적화 계획을 고정한 제어기 replay와 새 최적화 실행은 별도로 표시합니다.

```bash
python tools/run_controller_replay.py --task box --mode allocation --case opposite \
  --root docs/validation/research_2026-11-24/plans --output outputs/my-controller-check
```

이 명령은 저장된 keyframe/CITO 해를 현재 native mechanics로 검산한 뒤 새 물리 실행을
수행합니다. source/target/CITO NLP를 다시 풀었다고 주장하지 않습니다.

**현재 전체 구조·개선·solver 보고:** [코드 구조도와 진행 보고서](docs/system-architecture-and-progress.md).
Source/target/CITO, 저수준 제어, MuJoCo/CRISP, Robotiq 기구·렌더링, 검증 결과와
남은 논문 단계의 범위를 함께 정리했습니다.

[키프레임 사이의 CITO 직접 비교](docs/direct-cito.md)에서 IPOPT, 자체 구현한 제약식 기반 DDP,
MuJoCo 측정 상태로 재계획하는 MPC의 수식·검증 범위·재현 명령을 확인할 수 있습니다.

[전체 키프레임 구간 비교](docs/sequence-cito.md)에는 패널·박스·가구 조립의 24개 구간과
RBY1 + RB5-850E, RBY1 + Panda의 인양·하중 인계 기록을 담았습니다.
`--interval-backend ci-ddp` 또는 `--interval-backend ipopt`로 로봇 모델과 별개로
전이 솔버를 지정합니다. 접촉 유지와 실제 접촉력 한계 검사는 따로 확인할 수 있습니다.

[솔버·제어기별 3D 재생](https://overjs94.github.io/Contact_contraction/evaluation/sequences/)에서
5개 과제의 MuJoCo 실행 18건과 Cycles 대표 장면을 확인할 수 있습니다.
[로컬 실행과 렌더링](docs/sequence-viewer.md) 예시는 다음과 같습니다.

```bash
python tools/run_sequence.py --task mix --backend ci-ddp --mode material --output outputs/mix-ci-ddp-material
```

가구 조립의 첫 전체 G/P/G 계획·MuJoCo 실행이 통과했습니다. [측정 기록](web/data/full_assembly.json)과 [검증 범위](docs/full-scenario-implementation.md)를 확인할 수 있습니다. 패널·박스 전체 과제와 ablation 완료 여부는 이 ledger에 따로 기록합니다.

세 목표 과제의 공통 전체 계획 runner는 `tools/run_full_scenarios.py`입니다.
[통합 범위·실행 ledger](docs/full-scenario-implementation.md)에 동일 구형 팁,
실제 G/P·팔 배정 후보 탐색, 전체 전이·native 실행과 ablation의 구현 및
현재 검증 상태를 정리했습니다. 아래의 기존 공개 기록과 검증 범위는 구분합니다.


## 파지 물리와 솔버 비교

[그리퍼 접촉 대조 시험, III-B·III-C·IV 성능과 한 구간 교체 후 전체 물리 실행](docs/solver-review.md)에서 재현 명령과 개선 순서를 확인할 수 있습니다.

## 자유 articulated object · 3-arm 명목 진단 baseline

**새 기록은 시나리오·동역학 검증용 baseline이며 Sec. III-B–IV 전체 계획 및 hybrid 제어의 완료 결과가 아닙니다.**

[자유 박스 + 뚜껑](https://overjs94.github.io/Contact_contraction/?model=free_box_lid),
[자유 접이식 패널](https://overjs94.github.io/Contact_contraction/?model=free_folding_object),
[자유 수납함 + 서랍](https://overjs94.github.io/Contact_contraction/?model=free_portable_drawer)는
Panda G/P/G 세 팔이 본체 파지·본체 지지·내부 링크 조작을 담당합니다. 물체 본체는 자유 6 DoF,
힌지/레일은 물체 내부 관절이며 world에 고정하지 않습니다. 125개 소형 dense contact를
링크/기능별 대표 접촉 3개로 contraction하고 위치만 4배 전달한 뒤, 실제 target 동역학으로
세 팔의 IK·접촉력/토크 realization을 계산합니다. Group ID와 assignment/path는 synthetic 입력이며
학습 inference는 실행하지 않습니다. 기존 단일 팔 고정 힌지 과제는 component test로 구분합니다.

[5 N 외력 + 화살표](https://overjs94.github.io/Contact_contraction/?model=free_box_push)의
**외력 최대 · 화살표 · 8.5 s**를 누르면 실제 작용점의 화살표와 크기를 확인할 수 있습니다.
[수식·실행 검증·한계](docs/free-articulated-realization.md)에 세 과제와 contact-disabled 대조를 정리했습니다.

## 본 실험: 단일 패널 → 고정 지그

[공개 URDF/mesh 뷰어](https://overjs94.github.io/Contact_contraction/?model=panel_fixture)
에는 단일 패널의 lift → 12° 재배향 → 지그 안착 → 하중 전달 →
전체 공구 릴리스 과제를 구성했습니다. 기존 상판·다리 조립은 보조 데모입니다.

기본 30초 / 8 keyframe / Panda G·P·P 실행은 작은 synthetic contracted 접촉점의
위치 refinement를 실제 수행한 뒤, 위치만 4배 전달하고 2 kg target 패널의
힘·토크를 다시 계산합니다. 네트워크 추론이나 손 시연 학습 결과는 아닙니다.
[실험 비교 및 로봇별 저수준 제어 수식](docs/panel-experiments-and-control.md)에
검증 범위와 G1 이동형 듀얼암의 미구현 조건을 정리했습니다.

추가한 [RBY1 + Panda 작업영역 확장 시나리오](https://overjs94.github.io/Contact_contraction/?model=mobile_panel)는
36초·9 keyframe입니다. 고정 Panda가 지지를 넘기고 물러난 뒤, RBY1-A의 바퀴를
구동해 1.4 m 이동하고 고정 베이스로는 닿지 않는 지그에 패널을 안착·해제합니다.
베이스와 패널은 모두 자유 강체이며 실행 중 위치를 강제하지 않습니다. 공식
URDF·mesh·라이선스를 보존하고, 바퀴 토크 한계와 수동 caster의 skid 근사는
시뮬레이션 가정으로 구분합니다. 직선 경로·초기 파지·모드와 torso 자세는 주어집니다.

~~~bash
python tools/fetch_panda_meshes.py
python examples/panel_fixture.py
python tools/fetch_rby1_assets.py
python examples/mobile_panel.py
# 선택한 RB5-850E의 독립 위치제어 검증 (패널 운반 시험과 구별)
python tools/fetch_rb5_meshes.py
python examples/rb5_position_servo.py
~~~

Python 서버는 새 최적화·MuJoCo 실행을 수행하는 로컬 계산 백엔드입니다.
GitHub Pages는 무료 정적 기록 재생이며 Python 서버를 실행하지 않습니다.
`npm --prefix web run build` 후 `.venv/bin/python web/server.py --port 8010`으로
로컬 UI에서 contracted source JSON을 입력·업로드하고 같은 과제를 재계산하며
source refinement on/off를 비교할 수 있습니다.

## 수동 관절 물체 · 외력 시험 · 렌더링

[문 열기](https://overjs94.github.io/Contact_contraction/?model=hinged_door),
[접이식 상판](https://overjs94.github.io/Contact_contraction/?model=folding_panel),
[서랍 당기기](https://overjs94.github.io/Contact_contraction/?model=drawer)를 각각 14초/5 keyframe으로
추가했습니다. 물체 actuator 없이 실제 로봇 접촉으로 수동 hinge/rail을 움직이며, 접촉을 끈
대조 실행은 세 과제 모두 실패합니다. 주어진 contact/관절 경로의 일반화된 힘·토크 최적화이며
articulated contraction 학습이나 일반 다관절 CITO를 수행한 것은 아닙니다.

Studio PBR/그림자와 Analysis/collision 표시를 선택할 수 있습니다.
[2 N](https://overjs94.github.io/Contact_contraction/?model=mobile_push_2),
[8 N](https://overjs94.github.io/Contact_contraction/?model=mobile_push_8),
[25 N](https://overjs94.github.io/Contact_contraction/?model=mobile_push_25) 외력 실행 기록은
같은 mobile 계획·제어 이득을 사용합니다. 25 N은 위치 회복 후에도 계획 접촉 허용영역을 벗어나
전체 FAIL로 보존했습니다. [물리 검증·제어 수식·오픈 데이터셋 및 조건](docs/contact-validation-and-datasets.md)을
함께 확인하세요. 가정된 joint/contact 물성은 실물에서 보정하지 않았습니다.

## 설치

검증은 Python 3.12, Linux에서 수행했습니다. Windows에서는 WSL2 사용을
추천하며 dev container 설정도 제공합니다. WSL2와 Docker 실행 자체는 이번
환경에서 별도로 검증하지 않았습니다.

~~~bash
python -m venv .venv
source .venv/bin/activate
python -m pip install -e ".[dev,simulation,conic]"
python -m pytest -q
contact-transfer models
contact-transfer demo-refinement
contact-transfer demo-control franka_panda
~~~

Windows PowerShell에서 가상환경 활성화는 .venv\Scripts\Activate.ps1입니다.
Windows native의 전체 조합은 이 버전에서 검증하지 않았습니다.
ROS 설치와 압축파일에 포함된 과거 third_party 빌드는 필요하지 않습니다.

## URDF → 수치 함수와 최적화 함수

~~~python
import numpy as np
from contact_transfer import Robot
from contact_transfer.embodiments import load

robot = load("franka_panda")
# 또는 Robot("/path/to/expanded_robot.urdf", locked_joints={"finger_joint": 0.0})
q = robot.neutral()
v = np.zeros(robot.nv)

M = robot.mass(q)
C = robot.coriolis(q, v)
G = robot.gravity(q)
T = robot.fk(q, "panda_link8")
J = robot.jacobian(q, "panda_link8")  # [omega_body; pdot_world]

symbolic = robot.symbolic()
# CasADi SX/MX 입력도 허용하므로 NLP에 직접 포함할 수 있습니다.
symbolic.export("outputs/panda_functions", frames=["panda_link8"])
~~~

~~~bash
contact-transfer inspect rb3
contact-transfer inspect unitree_g1
contact-transfer export rb5 --frame link6 --output outputs/rb5
~~~

고정/회전/연속회전/직선 관절, 고정 링크의 관성, inertial-origin 회전,
branched tree, mimic 및 locked joint를 처리합니다. Floating base는 별도로 선택합니다.
닫힌 기구 루프는 URDF tree 밖의 제약으로 지정해야 합니다.
Xacro는 먼저 일반 URDF로 확장합니다.

## 포함된 8종

| ID | 모델 | 기본 base | 기본 tool frame |
|---|---|---|---|
| kuka_iiwa7 | KUKA LBR iiwa 7 | Fixed | iiwa_link_ee |
| franka_panda | Franka Panda, fingers locked | Fixed | panda_link8 |
| ur5e | Universal Robots UR5e | Fixed | tool0 |
| kinova_gen3 | Kinova Gen3 7 DoF | Fixed | end_effector_link |
| xarm7 | UFACTORY xArm7 | Fixed | link_eef |
| unitree_g1 | Unitree G1 29 DoF | Floating | right_wrist_yaw_link |
| rb3 | Rainbow RB3-730ES U | Fixed | link6 |
| rb5 | Rainbow RB5-850E | Fixed | link6 |

각 모델의 model.json에 upstream repository, commit, source path와 변경 내용이 있습니다.
모델마다 원래 라이선스를 함께 보관합니다.
이 URDF들은 **동역학·기구학 계산용 subset**입니다. Mesh와 충돌 형상,
vendor controller 태그를 제거했으며 질량·관성·관절 기하는 유지했습니다.
이 파일만으로 실제 로봇의 full-geometry collision clearance를 인증하지 않습니다.
자세한 정보는 [docs/models.md](docs/models.md)를 참조하세요.

## 최적화

- refinement.py: III-B의 surface patch, friction cone, box vertex별 force,
  dimensionless robustness margin.
- realization.py: III-C의 URDF arm posture, contact coincidence, normal
  alignment, point/gripper capability, vertex별 torque limit.
- sequence.py: 공통 arm-level contact type과 injective assignment 후보를
  전부 평가하고 keyframe/transition이 모두 성공한 후보를 비교.
- trajectory.py: IV의 semi-implicit momentum balance, body SE(3) integration,
  normal complementarity continuation, Coulomb maximum dissipation,
  configured gripper attachment/release, torque/velocity/time bounds.

각 NLP의 primal residual을 확인하고 CITO는 unrelaxed contact residual을 별도로 검사합니다.
솔버는 **CasADi + IPOPT**입니다. Pinocchio는 빠른 수치 계산과 독립 검증에 사용합니다.
PyPI의 Pinocchio에 CasADi 바인딩이 없어도 symbolic Newton–Euler graph를 생성합니다.

~~~bash
python examples/dual_arm_keyframe.py
~~~

현재 지원 범위와 아직 일반화하지 않은 부분은
[docs/implementation_status.md](docs/implementation_status.md)에 구분했습니다.
전체 mesh에 대한 STOCS oracle, III-D의 shared-variable joint NLP,
실제 로봇의 통신/주기 보장, G1의 whole-body support controller는 완성된 것으로
표시하지 않습니다.

## 제어와 시뮬레이션

- control.ComputedTorque: URDF inverse dynamics + joint feedback.
- control.CartesianAdmittance: mixed-frame pose/wrench admittance.
- control.position_servo_step: bounded differential IK → position command.
- simulation.MujocoRobot: 동일 URDF 관성의 MJCF 생성과 headless 제어 검증.

MuJoCo exporter의 sphere는 시각화 marker이고 충돌은 꺼져 있습니다.
실제 접촉 실행 검증에는 검증된 물체/로봇 collision geometry가 있는 scene을 사용해야 합니다.
G1의 floating-base 모델을 제공하지만 고정식 팔용 computed-torque controller를 G1에
그대로 적용하지 않습니다.

RB3/RB5는 position/admittance 경로를 기본으로 선택했습니다. 확인한 최신 공식
rbpodo_ros2 소스에는 position, velocity, effort 및 move_servo_t 경로가
존재합니다. 실제 사용 가능 범위와 compensation mode는 장비/펌웨어에서 확인해야 합니다.
이 패키지는 로봇에 자동 접속하거나 물리 명령을 전송하지 않습니다.

## 좌표계와 검증

[omega_tool_body; pdot_world]와 그 power-dual wrench
[moment_tool_body; force_world]를 사용합니다. 순서, 기준점, 부호는
[docs/conventions.md](docs/conventions.md)에 정의했습니다.

검증은 8종 모델의 Pinocchio–CasADi 비교, finite-difference Jacobian/Jdot,
fixed-base Coriolis energy identity, mimic reduction, analytic robustness,
target torque balance, CITO impulse balance, MuJoCo 제어 추종을 포함합니다.

## 개발 환경과 GitHub

.devcontainer 또는 Dockerfile로 같은 Linux 환경을 구성할 수 있습니다.
GitHub Actions는 설치·테스트·CLI 예제를 실행합니다.

[공개 소스 저장소](https://github.com/overjs94/scale-aware-contact-transfer/tree/main)에서 코드와 실험 설정을 받을 수 있습니다.

~~~bash
git clone --branch main https://github.com/overjs94/scale-aware-contact-transfer.git
cd scale-aware-contact-transfer
~~~

GitHub의 Code → Codespaces에서 컨테이너를 생성해 같은 환경을 구성할 수 있습니다.
원본 reference와 대용량 third_party/build 결과물은 저장소에 포함하지 않습니다.

## 브라우저에서 보기

[무료 공개 웹 뷰어 열기](https://overjs94.github.io/Contact_contraction/)
(계산 결과 재생용, GitHub Pages).

실험 라이브러리는 목적에 따라 나눕니다.

- **논문 목표:** 단일 패널 → 지그를 핵심으로, 모바일 협력·자유 articulated
  물체를 확장 과제, 두 부품 조립을 보조 과제로 표시합니다. 현재 기록은
  기준 동작이며 Sec. III-B–IV 전체 최적화 완료를 뜻하지 않습니다.
- **단일 embodiment:** 7종 로봇팔의 관절 추종과 G1 기구학 미리보기입니다.
- **요소·강건성:** 외력 시험, 접촉 도구·제한 CITO, 고정 힌지/레일 단일 팔
  시험입니다. 외란 시험에서 발생한 허용영역 위반도 그대로 표시합니다.

각 화면은 목적·검증 범위를 표시하며, 실험 설정은 선택한 시나리오와 함께
전환됩니다. 단일 로봇 화면에는 협력 조작 설정을 표시하지 않습니다.

web/에는 3D 결과 뷰어와 Python 계산 서버가 있습니다.

~~~bash
npm --prefix web ci
npm --prefix web run build
python web/server.py --host 127.0.0.1 --port 8000
~~~

브라우저에서 http://127.0.0.1:8000 을 열면 녹화 결과를 확인하고,
진폭·시간을 바꾸어 새 MuJoCo 시뮬레이션을 계산할 수 있습니다.
Codespaces에서는 같은 서버의 8000번 포트를 전달해 브라우저로 사용합니다.
단순 GitHub 저장소 페이지가 Python을 실행하는 것은 아닙니다.

별도로 배포한 정적 웹 링크는 **사전에 계산한 결과의 3D 재생용**입니다.
Python 서버가 연결되지 않은 화면에서는 새 계산 버튼이 비활성화됩니다.
7종 fixed-base arm은 실제 MuJoCo 폐루프 시뮬레이션 결과입니다.
G1 화면은 기구학 미리보기이며 동적 보행/균형 제어 시뮬레이션으로 표시하지 않습니다.
CITO 화면은 두 Cartesian arm의 3 cm 물체 이동 제한 모델입니다.
8종 로봇은 원본 URDF의 visual mesh를 로드하고 기록된 관절 자세로 재생합니다.
표시 형상에서 URDF visual, URDF collision, 링크 좌표를 선택할 수 있습니다.
URDF origin·mesh scale·material과 floating-base pose를 적용하며, mesh 로딩 실패를
화면에 표시합니다. Mesh는 모델과 동일한 upstream commit의 HTTPS 경로에서
불러오므로 네트워크 연결이 필요합니다. WebGL이 없는 브라우저는 명시적으로
표시한 CPU 링크 좌표 미리보기를 사용합니다. 원본 형상을 보여도 기존 추종
시뮬레이션의 충돌이 켜지는 것은 아니며, CITO 제한 모델은 좌표 재생을 유지합니다.
표시용 URDF·라이선스·재생성 절차는 [docs/models.md](docs/models.md)에 있습니다.

## 최신 draft 대조

첨부된 `Contact_contraction_MS_TRO (2).pdf`의 Sec. III-B–IV 대조와 현재 실행
경계는 [docs/manuscript-equation-audit.md](docs/manuscript-equation-audit.md)에
있습니다. 이 원고의 수치 절차는 CasADi + IPOPT입니다. 이전 v12 대조 문서는
과거 기록으로 유지합니다. SNOPT 비교 경로는 제공하지만 plugin/설치/라이선스가
있는 환경에서의 실행 검증은 아직 수행하지 않았습니다.

당시 검토한 커밋 [`4446273`](https://github.com/overjs94/scale-aware-contact-transfer/commit/4446273)의 공통 프레임워크·시나리오 제한·solver 구성과 재현 검토는
[2026-11-23 framework/solver review](docs/framework-solver-review-2026-11-23.md)에 정리했습니다.
이 문서는 수정 전 검토입니다. Source 입력 누락 cache의 schema 2 수정과 후속 구조 변경은
[framework 배포 문서](docs/framework-deployment.md)에 설명합니다.

## 계획과 접촉 실행 검증

기본 계획기는 CasADi + IPOPT로 유지합니다. 같은 CITO 문제를 SNOPT와 비교하는
도구는 동일한 초기화·접촉 후보·continuation·residual 기준을 사용하며,
통과한 실행의 시간만 집계합니다. SNOPT가 없으면 `unavailable`로 기록합니다.

~~~bash
python examples/fixed_wrench_margin.py
python tools/benchmark_cito_solvers.py --backends ipopt snopt --repeats 3
~~~

`conic.fixed_wrench_margin`은 고정 접촉 위치·법선의 wrench margin을 Clarabel의
SOCP로 독립 계산합니다. 고정 arm 자세와 assignment를 함께 주면 III-C의
중력·관절 토크 제한도 검사합니다. 접촉 형상·자세·모드 탐색은 기존 NLP에 둡니다.

`contact_simulation.MujocoContactScene`은 별도 MJCF scene의 충돌 형상과 자유 물체를
사용합니다. CITO 관절 궤적은 `trajectory_reference`로 제어기 reference에 연결하고,
물체 자세는 MuJoCo 동역학으로 계산합니다. 접촉 위치·법선·signed gap·wrench와
엔진 버전·시간 간격·접촉 설정을 `execution.ExecutionTrace`에 기록합니다.
`simulation.MujocoRobot`의 기존 marker 모델은 관절 추종 검증용으로 유지합니다.

CRISP C++ 실행기는 아직 연결하지 않았습니다. 같은 부품·fixture·제어 reference의
실행 결과를 공통 trace 형식으로 옮겨 비교하는 경계와, 실제 dual-arm 패널 운반 및
정밀 삽입 실험의 완료 조건은 [docs/contact_execution.md](docs/contact_execution.md)에
정리했습니다. 현재의 합성 접촉 테스트가 실제 가구 조립 성공을 의미하지는 않습니다.

## Contracted contact에서 세 팔 실행까지

네트워크가 준 contact group을 가정한 3-keyframe·3-arm 예제를 실행할 수 있습니다.
URDF Cartesian arm 세 개에 구형 point tool, 두 손가락 gripper, 흡착 cup을 붙이고,
keyframe 최적화와 두 CITO 전이를 거쳐 자유 패널의 실제 MuJoCo 동역학을 실행합니다.
세 keyframe 뒤에는 손가락을 열고 흡착을 vent하며 도구를 물립니다.

~~~bash
contact-transfer demo-three-arm --output outputs/three_arm --viewer web
npm --prefix web run build
python web/server.py --host 127.0.0.1 --port 8000
~~~

뷰어에서 **Three-arm contracted contacts**를 선택하면 실제 도구·물체 상태를
재생하고 keyframe와 release 시점으로 이동할 수 있습니다. 입력 JSON, 도구 모델,
힘 한계 및 검증 범위는 [docs/three_arm_experiment.md](docs/three_arm_experiment.md)에
있습니다. 현재 팔은 접촉 검증용 Cartesian 모델이며 실제 vendor arm 실험은 아닙니다.

Three real Panda arms and the experiment web UI are available:

```sh
python tools/fetch_panda_meshes.py
contact-transfer demo-three-arm --scenario franka --output outputs/three_franka --viewer web
npm --prefix web ci && npm --prefix web run build
.venv/bin/python web/server.py
```

Open `http://localhost:8000` to edit three keyframes, panel mass and contracted
contact JSON, run optimization and MuJoCo, cancel a job, and inspect measured
results using actual URDF/mesh playback. The Panda baseline optimizes forces and
torques on an IK-prescribed path; the original Cartesian example uses CITO.
See [experiment scope and validation](docs/three_arm_experiment.md).

The free public viewer is live at
[Contact Transfer Lab](https://overjs94.github.io/Contact_contraction/), published
from [overjs94/Contact_contraction](https://github.com/overjs94/Contact_contraction).
The [framework on main](https://github.com/overjs94/scale-aware-contact-transfer/tree/main)
contains the Python backend and viewer sources. The Pages repository serves
the built UI, recordings, URDF manifests and licenses. To rebuild the static site, run

```sh
npm --prefix web run build
python tools/export_public_viewer.py /path/to/Contact_contraction
```

The source workflow packages a `public-viewer` artifact without requiring Pages
permissions here. The public repository verifies file hashes and deploys its
`site/` directory using GitHub Pages. Initial activation may require an owner to
select **Settings → Pages → Source → GitHub Actions** in the public repository;
the integration token cannot create a Pages site. Static hosting replays recorded
runs; new CasADi/IPOPT and MuJoCo computations require the Python backend.

The viewer opens the free box/lid three-arm baseline. The
[30-second tabletop/leg assembly](docs/table_assembly.md) is an auxiliary
multi-body demonstration under the paper-task category: three real Panda arms,
two native grippers and one spherical support, tabletop reorientation,
peg/socket insertion, and leg-hand release.

```sh
contact-transfer demo-table-assembly --output outputs/table_assembly --viewer web
npm --prefix web run build
.venv/bin/python web/server.py --port 8010
```

For new computations, open the Python-served UI and choose **책상 조립 · G / P / G**.
The existing backend now implements this scenario, duration retiming, isolated
jobs, progress and cancellation. See [what the Python server does](docs/python_server.md).
GitHub Pages continues to serve the measured recording without a compute backend.

The coupled Panda lift now has an optional CRISP execution backend and explicit
hybrid-feedback versus pose/force-feedforward controller comparisons. See
[the reproducible commands and PMI scope](docs/crisp-and-midpoint.md).
The CRISP SDK is installed separately under its academic/non-commercial license;
it is not bundled with this package or the public viewer.
