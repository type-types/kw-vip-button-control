# PiPER 로봇 팔은 엘리베이터 버튼을 어떻게 누를까?

“4층 버튼 눌러줘”라고 입력하면 휠체어에 장착된 PiPER 팔이 4층 버튼에 접근합니다. 이 저장소의 제어기는 손가락이 목표 버튼에 닿은 동안 10 mm 이상 눌렸는지, 옆 버튼은 움직이지 않았는지, 팔이 패널을 침범하지 않고 물러났는지 확인합니다.

이 저장소에는 3층, 4층, 5층을 지원하는 MuJoCo 시뮬레이션과 두 동료 프로젝트의 분석을 담았습니다. 분석 과제는 각 구현에서 한국어 입력 하나를 따라가며 목표 선택, 관절 제어, 물리 판정, 실패 처리까지 추적하고 실행 기록으로 확인하는 것입니다.

![세 구현이 한국어 명령을 받아 목표 버튼을 선택하고 누름을 판정하는 과정](docs/images/comparison.png)

| 구현 / 핵심 키워드 | 목표를 찾는 단서 | 가장 중요한 판단 | 강점과 적용 범위 |
| --- | --- | --- | --- |
| 이 저장소 / 접촉 감시 | 층별 버튼의 모델 좌표와 누름 축 | 손가락 접촉 중 10 mm, 다른 버튼 최대 0.01 mm, 패널 여유 | 옆 버튼 오작동과 팔의 패널 침범을 검출합니다. 층별 버튼의 이름과 형상이 정의된 장면이 필요합니다. |
| PHJ / 권한 상태와 재시도 | 권한 버튼과 6개 층 버튼의 모델 좌표 | 각각 5 mm 이상 눌러야 권한 획득과 층 선택이 성공 | 권한과 재시도를 포함한 작업 순서를 검증합니다. 장면에 정의한 버튼과 한국어 표현을 사용합니다. |
| junsy / 숫자 인식과 광선 교차 | 카메라 숫자와 광선 교차점 또는 층별 모델 좌표 | 숫자와 표면을 확인한 뒤 유지 후 목표 변위 10 mm 이상 | 같은 제어기로 좌표 입력과 영상 입력을 시험할 수 있습니다. 영상 경로도 장면 형상과 카메라 자세를 사용합니다. |

## 이 저장소 | 손가락 접촉과 주변 버튼을 함께 확인

![규칙 기반 명령 해석부터 접촉 검사와 후퇴까지 이어지는 자체 제어 흐름](docs/images/local.png)

1. 명령을 고릅니다. 한국어 문장 전체를 규칙과 대조해 층 하나를 추출합니다. “오층 버튼 눌러줘”는 5층을 선택하고, “5층 버튼 누르지 마”는 대기합니다. 두 층을 함께 말하거나 장면에 없는 층을 요청하면 팔을 구동하기 전에 거절합니다. [명령 해석 코드](commands.py)
2. 관절 각도를 구합니다. MuJoCo에서 해당 버튼 중심과 슬라이드 축을 읽습니다. 역기구학(IK)은 원하는 손끝 위치에서 거꾸로 관절 각도를 구하는 계산입니다. 여기서는 여섯 관절의 한계 안에서 손가락 패드의 위치와 방향, 팔 전체의 패널 여유를 함께 고려해 접근 자세와 누름 자세를 구합니다. [자세 계산](press_control.py#L54-L102)
3. 접근하고 눌러 봅니다. 두 자세 사이에서 관절 목표를 부드럽게 바꾸며 2 ms마다 물리를 진행합니다. 손가락 패드가 목표 버튼에 닿아 있고 변위가 10 mm에 이르면 누름을 끝내고 접근 자세로 물러납니다. 팔과 패널 또는 버튼 사이에서 허용하는 접촉은 손가락 패드와 목표 버튼 사이뿐입니다. 그 밖의 접촉, 패널 전면 침범, 시간 초과가 발생하면 즉시 정지합니다. [제어 루프](press_control.py#L122-L164)
4. 결과를 판정합니다. 제한 시간 안에 후퇴까지 끝내고 접촉 중 최대 변위가 10 mm 이상이어야 합니다. 다른 버튼의 최대 절대 변위가 0.01 mm를 넘으면 실패입니다. 출력에는 가장 가까웠던 패널 간격과 금지 접촉 부품 쌍도 남습니다. [결과 판정](run_simulation.py#L40-L69)

두 목표 자세는 명령이 시작될 때 계산합니다. 움직이는 동안 접촉을 확인해 누름을 끝내거나 정지할 수 있습니다. 실행 중 새 영상을 보고 버튼을 다시 찾는 기능은 구현 범위 밖입니다.

기본 조건에서는 팔의 시작 각도를 바꾸고, 변화 조건에서는 패널의 좌우와 높이도 각각 15~40 mm 옮겼습니다. 세 층을 조건별로 10회씩 재실행한 결과 기본 30/30회, 변화 30/30회 성공했습니다. 최소 패널 여유는 31.05 mm, 다른 버튼의 최대 변위는 0 mm였습니다. 별도 명령 점검은 9/9건 통과했고, 제한 시간을 2.8초로 줄인 진단은 접촉 전에 시간 초과로 끝났습니다. [재실행 기록](docs/evidence/local.json) / [기존 60회 상세 기록](outputs/multi/evaluation.json)

같은 시작 자세와 3층 버튼 위치에서 단일 버튼 버전은 성공을 보고했지만, 팔 링크가 패널 안으로 51.80 mm 들어갔습니다. 개선판에서는 팔과 패널 사이에 최소 31.68 mm가 남았습니다. 이 비교에는 패널 형상과 제어 방식의 변경이 함께 반영됩니다. [전후 측정값](outputs/comparison.json) / [비교 영상](outputs/before_after.mp4)

## PHJ | 권한 버튼을 먼저 눌러야 층 선택 가능

![권한 확인과 잠금 해제, 층 선택 실패 시 재시도를 보여주는 PHJ 흐름](docs/images/phj.png)

1. 권한과 층 선택을 분리합니다. 시작 상태는 잠금입니다. 먼저 층을 요청하면 빨간 LED를 유지하고 팔을 구동하지 않습니다. “권한 버튼 눌러줘”라는 별도 명령으로 권한 버튼을 실제로 눌러야 초록 LED가 켜집니다. 권한은 해당 실행 세션이 기억하는 참거짓 값입니다. [명령과 권한 상태](https://github.com/hyunjoonpark77-collab/PHJ-repo/blob/0f7aa1a13cfb75b4db901b78ecb6781558026a2a/git-vla/run_elevator_v2.py#L216-L253)
2. 잠금이 풀리면 B2, B1, 로비, 1층, 2층, 3층 중 요청한 버튼의 위치와 축을 읽습니다. 제어기는 목표에 접근할 도구 기울기를 최대 세 가지까지 시험하면서 여섯 관절 각도를 계산합니다. 공 모양의 누름 팁이 목표 버튼과 접촉한 동안 5 mm 이상 누르고 다른 버튼은 모두 5 mm 미만이어야 합니다. [자세 계산](https://github.com/hyunjoonpark77-collab/PHJ-repo/blob/0f7aa1a13cfb75b4db901b78ecb6781558026a2a/git-vla/button_controller.py#L67-L90) / [물리 판정](https://github.com/hyunjoonpark77-collab/PHJ-repo/blob/0f7aa1a13cfb75b4db901b78ecb6781558026a2a/git-vla/run_elevator_v2.py#L148-L214)
3. 층 버튼 누름에 실패하면 노란 LED를 켜고, 기본 설정에서는 한 번 더 시도합니다. 재실행에서 3층 버튼을 의도적으로 약하게 누른 첫 시도는 3.649 mm, 두 번째 정상 시도는 8.481 mm였습니다. 권한 버튼은 실패하면 잠금 상태를 유지합니다. [재시도 분기](https://github.com/hyunjoonpark77-collab/PHJ-repo/blob/0f7aa1a13cfb75b4db901b78ecb6781558026a2a/git-vla/run_elevator_v2.py#L236-L253) / [재실행 기록](docs/evidence/phj.json)

시드 0에서 권한을 얻은 뒤 여섯 층을 각각 한 번 시험해 모두 성공했습니다. 이 결과는 같은 시작 조건에서 여섯 버튼을 구동할 수 있는지 확인한 것입니다. 버튼 라벨은 화면에 표시하고, 제어기는 장면에 등록된 이름으로 좌표를 읽습니다.

## junsy | 카메라가 읽은 숫자를 누를 좌표로 변환

![언어 모델 또는 규칙으로 층을 고르고 영상이나 모델 좌표로 제어하는 junsy 흐름](docs/images/junsy.png)

1. 기본 설정은 로컬 언어 모델 EXAONE 4.0 1.2B로 명령을 분류하고 규칙으로 결과를 보정합니다. 모델이 누르기를 제안해도 대기 또는 거절 규칙이 적용되면 동작을 차단합니다. 규칙에서 목표 층 하나를 찾으면 그 층을 우선합니다. 규칙만 사용하는 실행 경로도 있습니다. 이번 분석에서 물리 동작과 명령 점검은 규칙 모드로 실행했고, Windows용 EXAONE 호출 경로는 소스로 확인했습니다. [분류와 규칙 보정](https://github.com/junsy0901/2026-KWVIP/blob/9762368552e3415cc98e516a68a41ba79615d174/button_task/nlu_llm.py#L112-L148)
2. 영상 모드는 머리 카메라에서 밝고 둥근 후보를 찾습니다. 장면에 광선을 쏴 얻은 표면과 카메라 자세로 숫자를 읽을 영역을 정하고, 일곱 개 획의 조합으로 1~5를 구분합니다. 요청 숫자의 픽셀에서 다시 광선을 쏴 누를 3차원 점을 정합니다. 상태 모드는 모델에 표시된 해당 층의 목표 좌표를 바로 읽습니다. [영상 판독과 광선 검사](https://github.com/junsy0901/2026-KWVIP/blob/9762368552e3415cc98e516a68a41ba79615d174/button_task/perceive.py#L194-L294)
3. 두 모드 모두 손끝 위치 오차를 줄이는 감쇠 최소제곱 역기구학으로 접근 자세와 누름 자세를 계산합니다. 누름 자세 오차가 8 mm를 넘으면 중단합니다. 끝에 붙인 공 모양의 누름 팁으로 목표 버튼을 10 mm까지 누른 후 0.45초 유지하고, 그때의 목표 버튼 변위가 10 mm 이상이면 성공으로 판정해 물러납니다. [관절 제어와 판정](https://github.com/junsy0901/2026-KWVIP/blob/9762368552e3415cc98e516a68a41ba79615d174/button_task/task.py#L134-L172)

원 저장소의 3층 평가 기록은 두 모드 모두 기본 10/10회, 변화 10/10회입니다. 이번 재실행에서 상태 모드는 기본 10/10회와 변화 10/10회, 영상 모드는 기본 10/10회와 변화 9/10회였습니다. 변화 시험 2번(패널 위치 난수 시드 2002)에서 영상이 읽은 숫자는 3이었지만 광선은 5층의 숫자 형상에 닿아 팔 구동 전에 중단했습니다. 규칙 모드 명령 점검은 5/5건 통과했습니다. [원 저장소의 측정값](https://github.com/junsy0901/2026-KWVIP/blob/9762368552e3415cc98e516a68a41ba79615d174/results/button_eval.json) / [이번 재실행 기록](docs/evidence/junsy.json)

세 프로젝트는 누름 기준(5 mm 또는 10 mm), 시험 층, 초기 자세와 패널 변화 조건이 다릅니다. 위 수치는 각 구현이 어떤 조건에서 결정을 내렸고 어디서 멈췄는지 보여줍니다. 모든 결과는 MuJoCo 시뮬레이션에서 측정했습니다.

<details>
<summary>동료 프로젝트의 대표 시험 재현하기</summary>

아래 명령은 Python 3.11, MuJoCo 4.0.1과 NumPy 2.4.6이 설치된 환경에서 실행합니다. 두 프로젝트는 분석에 사용한 버전으로 고정합니다.

```sh
git clone https://github.com/hyunjoonpark77-collab/PHJ-repo.git
git -C PHJ-repo checkout --detach 0f7aa1a13cfb75b4db901b78ecb6781558026a2a
python PHJ-repo/git-vla/run_elevator_v2.py --floor 3 --scenario floor-low --seed 0
```

```sh
git clone https://github.com/junsy0901/2026-KWVIP.git
git -C 2026-KWVIP checkout --detach 9762368552e3415cc98e516a68a41ba79615d174
cd 2026-KWVIP
python run_button_task.py --nlu rules --mode vision "3층 버튼을 눌러줘"
python - <<'PYTHON'
from button_task.evaluate import check_language, evaluate
check_language()
evaluate()
PYTHON
```

마지막 명령은 상태와 영상 모드를 같은 조건으로 평가하고 터미널에 시험별 결과를 표시합니다. 영상 모드는 Pillow 및 MuJoCo 렌더링을 지원하는 환경이 필요합니다.

</details>

## 이 저장소 실행하기

macOS에서 Python 3.11.9와 MuJoCo 4.0.1로 확인했습니다. 저장소를 내려받은 뒤 가상환경에 의존성을 설치합니다.

```sh
git clone https://github.com/type-types/kw-vip-button-control.git
cd kw-vip-button-control
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

화면 없이 각각 실행하면 결과 JSON을 바로 확인할 수 있습니다. 아래 두 명령의 예상 결과는 차례로 `pressed`와 `wait`입니다.

```sh
python run_simulation.py --headless --command "4층 버튼 눌러줘"
python run_simulation.py --headless --command "5층 버튼 누르지 마"
```

macOS에서 창으로 보려면 다음 명령을 실행합니다. 터미널에 한 줄씩 명령을 넣고, 시연을 마칠 때 `종료`를 입력합니다.

```sh
python .venv/bin/mjpython run_simulation.py
```

전체 평가 결과를 별도 파일로 보관하거나, 기존 단일 버튼 버전에서 3층 명령을 실행할 수도 있습니다.

```sh
python evaluate.py --output outputs/recheck/evaluation.json
python before/run_simulation.py --headless --command "3층 버튼 눌러줘"
```

| 저장소에서 볼 곳 | 내용 |
| --- | --- |
| [장면 모델](wheelchair_piper_multi.xml) | 휠체어, 로봇 팔, 3개 버튼과 각각의 슬라이드 관절 |
| [평가 코드](evaluate.py) | 60회 물리 시험과 별도 명령 및 시간 초과 점검 |
| [성공 영상](outputs/multi/success.mp4) / [시간 초과 영상](outputs/multi/failure.mp4) | 개선판에서 실제 접촉으로 누름이 확인된 경우와 접촉 전에 멈춘 경우 |
| [개선 전 버전](before/) | 한 개 버튼에서 시작한 제어기와 장면 |

장면의 PiPER 관절 구조와 구동 범위는 RosenYin의 MuJoCo Menagerie 모델을 바탕으로 합니다. 이 저장소는 교육용 단순 형상을 사용합니다. [원 모델](https://github.com/google-deepmind/mujoco_menagerie/tree/79a68d43c43bf2a2b281495be4c0fe7759506db2/agilex_piper) / [원 모델 MIT 라이선스](docs/licenses/agilex-piper-LICENSE.txt)
