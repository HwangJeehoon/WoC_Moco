## WoC_Moco

# Overview
WoC에서 나온 최적 토크를 OpenSim Moco에 쏴서 보행 데이터를 얻는 Pipeline을 Matlab에서 구현함

# Structure
- src/        : core MATLAB functions
- script/     : Pipeline을 돌리는데 사용되는 코드(main_loop, plotting 등)
- models/     : OpenSim models (.osim), PredSim external function과 근육 geometry fit (`models/predsim_<subject>/`)
- inputs/     : initial guess(.sto) 등등 코드가 돌아가는데 필요한 input들
- plugins/    : Moco용 C++ 플러그인 소스 (빌드 결과 `build/`는 저장소에 없음)
- PredSim/    : PredSim v1.2.0 (git submodule)
- woc_analysis/ : 결과 탐색용 Streamlit 앱 (Python)

# 설치 (처음 받는 사람)
## 1. 필요한 프로그램
- **Windows 10/11 64-bit**: 함께 들어 있는 CasADi, PredSim external function DLL, Moco 플러그인이 Windows용이다.
- **MATLAB R2020a 이상** (R2024b에서 확인) + Signal Processing Toolbox + Statistics and Machine Learning Toolbox. `.m` 파일에 UTF-8 한글이 있어 R2020a보다 오래된 MATLAB에서는 메시지가 깨진다.
- **OpenSim 4.5.2** (Windows 배포판)과 MATLAB 연동: `<OpenSim 설치 폴더>\Resources\Code\Matlab\configureOpenSim.m`을 실행하고 MATLAB을 다시 시작한다. Moco 플러그인은 MATLAB이 쓰는 OpenSim 설치본의 SDK로 빌드되므로 버전이 같아야 한다.
- **Visual Studio 2022 C++ (필수)**: Visual Studio 2022 또는 Build Tools for Visual Studio 2022를 **"C++를 사용한 데스크톱 개발"** 워크로드와 함께 **기본 위치**(`C:\Program Files\Microsoft Visual Studio\2022\...` 또는 `C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools`)에 설치한다.
  - PredSim은 external function DLL이 이미 있어도 실행할 때마다 Visual Studio를 찾고, 없으면 멈춘다 (`src/predsim/predsim_setup.m`이 시작할 때 미리 검사한다).
  - Moco 플러그인 빌드와 external function 재생성에도 쓴다.
- **CMake 3.x**, `PATH`에 등록 (명령 프롬프트에서 `cmake --version`이 되어야 함). Moco 플러그인 빌드와 external function 재생성에 쓴다.
- (선택) Python 3: `woc_analysis/`만 쓸 때, `pip install -r woc_analysis/requirements.txt`.

## 2. 받기
```
git config --global core.longpaths true
git clone --recurse-submodules <repo>
```
- 저장소 안에서 가장 긴 경로가 약 140자다. 저장소 폴더 경로가 길면 Windows 경로 길이 제한(260자)에 걸리므로 `core.longpaths`를 켜고, 되도록 짧은 폴더(예: `C:\work\Moco_git`)에 받는다. PredSim 스크립트는 결과 폴더 경로가 200자를 넘는 case를 풀지 않고 에러로 남긴다.
- 이미 받았다면 `git submodule update --init --recursive`.

## 3. Moco 플러그인
- `osimFixedEffortPropulsion`(EffortPropulsionIntegrator, MocoCoordinateAverageSpeedGoal, 4항 목적함수)은 처음 쓸 때 `moco_WoC_loadFixedEffortPropulsionPlugin`이 자동으로 빌드한다. 소스가 빌드보다 새로우면 다시 빌드한다.
- 직접 빌드: MATLAB에서 `run('plugins/osimFixedEffortPropulsion/build_osimFixedEffortPropulsion.m')`. OpenSim 위치는 MATLAB javaclasspath에서 찾는다.

# PredSim (MATLAB)
- CasADi 3.6.7 for MATLAB이 `script/casadi-3.6.7-windows64-matlab2018b/`에 들어 있다. 다른 CasADi가 MATLAB path에 있으면 `predsim_setup`이 멈춘다.
- 실행: `script/gen_guess_gait2392_stateFixed_predSim.m` (Case 40 guess), `script/run_stateFixed_gait2392_predSim.m` (속도 고정 + J range). 경로 설정은 스크립트가 `src/predsim/predsim_setup.m`으로 자동으로 한다.
- 관절 범위: `inputs/predsim_joint_ranges.csv`
  - `lower`, `upper`: 근육 geometry 다항식의 피팅 범위.
  - `ocp_lower`, `ocp_upper`: OCP 위치 경계. 비우면 Case 40 값을 쓴다.
  - OCP 경계가 피팅 범위를 벗어나면 실행 전에 멈춘다. 무릎 피팅 상한은 모델의 무릎 범위(+10°)를 넘기지 않는다 (넘기면 완전 신전 부근에서 피팅이 나빠진다).
- 근육 geometry fit: 파일 이름 끝의 `_fit<8자리>`는 피팅 범위, RMSE 기준(2 mm), 샘플 수의 해시다. 설정을 바꾸면 이름이 바뀌어 새로 피팅한다 (약 1분). 샘플링 seed가 고정되어 있어 같은 설정·같은 MATLAB 버전이면 어느 PC에서나 같은 fit이 나온다.
- 새로 만든 external function과 fit은 `models/predsim_Falisse_et_al_2022/`에 복사된다. **커밋해 두면** 다른 사람은 그 단계를 건너뛴다.
- external function을 새로 만들 때 opensimAD는 `%TEMP%\predsim_oad\`의 사본에서 돈다 (repo 안의 긴 경로에서는 MSBuild가 MSB6003으로 실패한다). `%TEMP%` 경로가 길면 멈추고 안내한다.

# 알려진 제약
- `script/WoC_moco_run_queue.m`의 기본 queue 파일(`queue/simulation_queue_example_prop.xlsx`)은 저장소에 없다. `QUEUE_XLSX`를 자신의 queue 파일로 바꿔서 쓴다.
- `script/WoC_moco_main_loop.m`의 일부 예제 section이 쓰는 모델(`2D_gait_AFO_pc_off.osim` 등)은 저장소에 없다.
