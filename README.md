## WoC_Moco

# Overview
WoC에서 나온 최적 토크를 OpenSim Moco에 쏴서 보행 데이터를 얻는 Pipeline을 Matlab에서 구현함

# Structure
- src/        : core MATLAB functions
- scripts/    : Pipeline을 돌리는데 사용되는 코드(main_loop, plotting 등)
- models/     : OpenSim models (.osim)
- inputs/     : initial guess(.sto) 등등 코드가 돌아가는데 필요한 input들

# PredSim (MATLAB)
- 받기: `git clone --recurse-submodules <repo>` (이미 받았다면 `git submodule update --init --recursive`). PredSim v1.2.0이 `PredSim/`에, CasADi 3.6.7 for MATLAB이 `script/casadi-3.6.7-windows64-matlab2018b/`에 들어 있다.
- 필요: Windows, MATLAB + Signal Processing Toolbox + Statistics and Machine Learning Toolbox, OpenSim 4.3 이상 MATLAB API. 첫 실행에서 external function을 만들 때만 Visual Studio (C++)와 CMake가 필요하다. 이때 opensimAD는 `%TEMP%\predsim_oad\`의 사본에서 돈다 (repo 안의 긴 경로에서는 MSBuild가 MSB6003으로 실패한다).
- 실행: `script/gen_guess_gait2354_stateFixed_predSim.m` (Case 40 guess), `script/run_stateFixed_gait2354_predSim.m` (속도 고정 + J range). 경로 설정은 스크립트가 `src/predsim/predsim_setup.m`으로 자동으로 한다.
- 첫 실행이 만든 external function과 근육 geometry fit은 `models/predsim_Falisse_et_al_2022/`에 복사된다. 커밋해 두면 다른 사람은 그 단계를 건너뛴다.