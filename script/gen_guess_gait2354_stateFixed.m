% gen_guess_gait2354_stateFixed.m
%
% run_stateFixed_gait2354.m (minEnergySpeedFixed)의 initial guess 후보를 main 문제와 같은 4항
% 목적함수로 풀어 results 폴더에 저장한다. inputs에는 쓰지 않는다: 결과 중 하나를 골라
% inputs/guess_init_gait2354_stateFixed_passive.sto (와 GRF_init_..._passive.sto)로 직접 옮긴다.
% 모델 파일 (passive joint torque 13개 포함), 근육 변환, GaitObjectiveTerms component,
% MocoGaitObjectiveGoal은 main 문제와 같은 moco_WoC_gaitObjective 정의를 쓴다:
%
%   minimize   J = (1/d_pelvis) int [ w_met sum_m Edot_m^2 / (N mass) + w_act mean a^2
%                                   + w_acc mean (qdd/s)^2 + w_pass mean tau_pass^2 ] dt
%   subject to pelvis 평균속도 (pelvis_tx(tf) - pelvis_tx(t0)) / (tf - t0) = guessSpeed
%                (MocoCoordinateAverageSpeedGoal endpoint constraint 'pelvis_speed_constraint')
%              한 보행주기 주기성: pelvis_tx를 뺀 모든 상태 (G run modeAsym과 같다)
%              profile 좌표 bound (moco_WoC_modelProfile 'gait2354'), pelvis_tx 초기값 0,
%              시간 [0, tf], tf in phaseTimeBounds
%
% case 조합: meshTolerance의 각 행 [mesh 구간 수, tolerance] x objectiveWeights의 각 행
%   [w_met w_act w_acc w_pass]의 모든 조합을 차례로 푼다 (2행 x 2행 = 4 case; mesh/tolerance가 바깥
%   loop). tolerance는 IPOPT convergence와 constraint tolerance에 같은 값으로 쓴다. 모든 case가 같은
%   모델과 warm start에서 시작하고, case 하나가 오류로 멈춰도 다음 case를 계속 푼다.
% warm start: warmStartPath (기본: gen_guess_gait2354_stateFixed_track.m의 MocoTrack 해, full26의
%   좌표·GRF 추종 + control effort). 추종과 effort는 그 warm start 단계에서만 쓰며 이 문제의
%   cost는 4항 목적함수 하나뿐이다. warm start의 상태/control 이름과 순서는 모델 상태
%   (system order)와 optimization control (PrescribedController AFO 제외)과 같아야 하고, 시작
%   시간과 pelvis_tx를 0으로 옮겨 초기 guess로 쓴다.
% 저장: case마다 새 폴더
%   <resultsDir>/<resultIndex><번호>_gait2354_guess_passive_<실행 시각>_m<mesh>_t<tol>_w<met>-<act>-<acc>-<pass>/
%   result_1/moco_result/ 에 WoC_moco 결과와 같은 이름으로 쓴다 (번호는 같은 접두어의 최대 번호
%   다음, 기존 폴더는 덮어쓰지 않는다):
%     moco_WoC_Solution_iter01_parameters.csv     사용한 설정 (solve 전에 저장)
%     moco_WoC_Solution_iter01_kinematics.sto     해 (MocoTrajectory; guess로 옮길 파일)
%     moco_WoC_Solution_iter01_GRF.sto            발별 GRF (moco_WoC_getResult)
%     moco_WoC_Solution_iter01_metabolic.sto      Bhargava2004 대사 (moco_WoC_getResult)
%     moco_WoC_Solution_iter01_objectiveTerms.csv 항별 적분·cost, objective, CoT, solver 상태
%   수렴하지 않으면 마지막 iterate를 unseal해 같은 파일들을 _iter01_unseal_ 이름으로 쓴다
%   (WoC_moco_main과 같다; guess로 쓰지 않는다).
%   case 요약: <resultsDir>/<resultIndex>_gait2354_guess_passive_summary/<실행 시각>/summary.csv
%   (case마다 갱신: mesh, tolerance, weight, 결과 폴더, solver 상태, objective, CoT, 오류 메시지)
% 보고: case마다 사용한 weight, 항별 weighted cost, 총 objective (solver objective와 비교), pelvis
%   변위·평균속도, 보고용 CoT (근육 대사율 합 + basal 1.2*mass W, moco_WoC_gaitObjective), 기존 지표
%   (v_COM, P_gate, effort, OpenSim CoT, 관절 중심 거리). 마지막에 case 요약표와 수렴한 case마다
%   guess로 옮기는 copyfile 명령.
% 플러그인 C++ 소스가 바뀌었으면 먼저 빌드하고 MATLAB을 새로 시작한다:
%   run(fullfile('..', 'plugins', 'osimFixedEffortPropulsion', 'build_osimFixedEffortPropulsion.m'))
% IPOPT 로그는 프로세스 표준 출력이므로 남기려면:
%   matlab -batch "gen_guess_gait2354_stateFixed" | Tee-Object gen_guess_passive.log

clc; clear;
import org.opensim.modeling.*
thisScriptDir = fileparts(mfilename('fullpath'));
addpath(genpath(fullfile(thisScriptDir, '..', 'src')));
Logger.setLevelString('error');

%% ===== 사용자 입력 ===== %%
% 실행 case = meshTolerance의 행 x objectiveWeights의 행 (모든 조합, 아래 값은 2 x 2 = 4 case).
% mesh/tolerance: 한 행 = [mesh 구간 수 (한 보행주기), tolerance]. tolerance는 convergence와
%   constraint tolerance에 같은 값으로 쓴다. G run 격자는 [50 1e-4].
meshTolerance = [50 1e-4; 100 1e-4; 50 1e-5;];
% 4항 목적함수 weight: 한 행 = [metabolicRate activation jointAcceleration passiveTorque]
%   (run_stateFixed_gait2354.m과 같은 정의, 기본값은 predictsim_mtp settings.py의 [500 2000 50000 1000])
%   metabolicRate     : sum Edot^2 / (N_muscle * mass)
%   activation        : mean a^2
%   jointAcceleration : mean (qdd / scale)^2, 19 좌표
%   passiveTorque     : mean tau_pass^2, passive torque 13개
objectiveWeights = [500 2000 0 1000; 500 2000 50000 1000];
guessSpeed = 1.33;              % pelvis 평균속도 [m/s] (predictsim_mtp 논문 값)
phaseTimeBounds = [0.5, 1.6];   % 한 보행주기 시간 bound [s] (run_stateFixed S1 timeBound [0.25 0.8] x2)
warmStartPath = fullfile(thisScriptDir, '..', 'inputs', 'guess_init_gait2354_stateFixed_track.sto');
maxIterations = 3000;
resultsDir = fullfile(thisScriptDir, '..', 'results');   % 결과 루트
resultIndex = 'P';             % 결과 폴더 접두어

modelFile = 'gait2354_afo_extraContact.osim';
modelPath = fullfile(thisScriptDir, '..', 'models', modelFile);
% run_stateFixed_gait2354.m이 읽는 guess와 GRF. 이 스크립트는 쓰지 않고 마지막에 옮기는 명령만 출력한다.
guessTargetPath = char(java.io.File(fullfile(thisScriptDir, '..', 'inputs', ...
    'guess_init_gait2354_stateFixed_passive.sto')).getCanonicalPath());
grfTargetPath = char(java.io.File(fullfile(thisScriptDir, '..', 'inputs', ...
    'GRF_init_gait2354_stateFixed_passive.sto')).getCanonicalPath());
if ~ischar(resultIndex) || isempty(regexp(resultIndex, '^[A-Za-z]+$', 'once'))
    error('gen_guess_gait2354_stateFixed:Index', 'resultIndex는 영문자로 된 접두어여야 합니다.');
end
if ~isnumeric(meshTolerance) || ~ismatrix(meshTolerance) || isempty(meshTolerance) || ...
        size(meshTolerance, 2) ~= 2 || any(~isfinite(meshTolerance(:))) || any(meshTolerance(:, 1) < 1) || ...
        any(meshTolerance(:, 1) ~= round(meshTolerance(:, 1))) || any(meshTolerance(:, 2) <= 0)
    error('gen_guess_gait2354_stateFixed:MeshTolerance', ['meshTolerance는 [mesh 구간 수, tolerance] 행을 ', ...
        '쌓은 n x 2 행렬이어야 합니다 (mesh: 양의 정수, tolerance: 양의 유한값).']);
end
S = moco_WoC_gaitObjective('spec');
if ~isnumeric(objectiveWeights) || ~ismatrix(objectiveWeights) || isempty(objectiveWeights) || ...
        size(objectiveWeights, 2) ~= numel(S.weightNames)
    error('gen_guess_gait2354_stateFixed:Weights', 'objectiveWeights는 [%s] 행을 쌓은 n x %d 행렬이어야 합니다.', ...
        strjoin(S.weightNames, ' '), numel(S.weightNames));
end
weightSets = cell(size(objectiveWeights, 1), 1);   % 행마다 weight struct (0 이상 유한값 검사)
for i = 1:numel(weightSets)
    weightSets{i} = moco_WoC_gaitObjective('weights', ...
        cell2struct(num2cell(double(objectiveWeights(i, :))), S.weightNames, 2));
end
if ~isnumeric(guessSpeed) || ~isscalar(guessSpeed) || ~isfinite(guessSpeed) || guessSpeed <= 0
    error('gen_guess_gait2354_stateFixed:Speed', 'guessSpeed는 양의 유한 scalar [m/s]여야 합니다.');
end
if ~isnumeric(phaseTimeBounds) || numel(phaseTimeBounds) ~= 2 || any(~isfinite(phaseTimeBounds)) || ...
        phaseTimeBounds(1) <= 0 || phaseTimeBounds(1) >= phaseTimeBounds(2)
    error('gen_guess_gait2354_stateFixed:TimeBounds', 'phaseTimeBounds는 [lower, upper] (0 < lower < upper) [s]여야 합니다.');
end
% case k: mesh/tolerance 행 caseMesh(k) (바깥 loop) x weight 행 caseWeight(k) (안쪽 loop)
nCases = size(meshTolerance, 1) * numel(weightSets);
caseMesh = repelem((1:size(meshTolerance, 1))', numel(weightSets));
caseWeight = repmat((1:numel(weightSets))', size(meshTolerance, 1), 1);
fprintf('gen_guess cases: %d mesh/tolerance x %d weight sets = %d\n', size(meshTolerance, 1), ...
    numel(weightSets), nCases);
for k = 1:nCases
    w = weightSets{caseWeight(k)};
    fprintf('  case %d: mesh %d, tolerance %s, weights met %g, act %g, acc %g, pass %g\n', k, ...
        meshTolerance(caseMesh(k), 1), formatTolerance(meshTolerance(caseMesh(k), 2)), ...
        w.metabolicRate, w.activation, w.jointAcceleration, w.passiveTorque);
end

%% 모델: main 문제와 같은 근육 변환 + GaitObjectiveTerms (상태 없음)
profile = moco_WoC_modelProfile(modelFile);
[~, model] = moco_WoC_modelProcessor(modelPath, profile);
moco_WoC_loadFixedEffortPropulsionPlugin();
moco_WoC_gaitObjective('addTerms', model, profile);
model.initSystem();
txName = [profile.pelvisCoordinatePath '/value'];

% warm start 이름 대조 (상태: system order, control: optimization control의 모델 순서)
toCell = @(v) arrayfun(@(k) char(v.get(k)), 0:v.size()-1, 'UniformOutput', false)';
expectedStates = toCell(opensimSimulation.createStateVariableNamesInSystemOrder(model));
modelControls = toCell(opensimSimulation.createControlNamesFromModel(model));
prescribed = {};
controllers = model.getControllerSet();
for k = 0:controllers.getSize()-1
    socket = controllers.get(k).getSocket('actuators');
    for i = 0:socket.getNumConnectees()-1
        prescribed{end+1} = char(Component.safeDownCast(socket.getConnecteeAsObject(i)).getAbsolutePathString()); %#ok<SAGROW>
    end
end
expectedControls = modelControls(~ismember(modelControls, prescribed));
guess = MocoTrajectory(warmStartPath);
warmStates = toCell(guess.getStateNames());
warmControls = toCell(guess.getControlNames());
if ~isequal(warmStates, expectedStates) || ~isequal(warmControls, expectedControls)
    % Moco 4.5는 guess 열을 위치로 대응시키므로 순서까지 같아야 한다.
    error('gen_guess_gait2354_stateFixed:Mismatch', ['warm start %s 의 상태/control이 모델과 다릅니다: ', ...
        'states missing {%s}, extra {%s}; controls missing {%s}, extra {%s}; same sets but different order %d'], ...
        warmStartPath, strjoin(setdiff(expectedStates, warmStates), ', '), strjoin(setdiff(warmStates, expectedStates), ', '), ...
        strjoin(setdiff(expectedControls, warmControls), ', '), strjoin(setdiff(warmControls, expectedControls), ', '), ...
        isempty(setxor(warmStates, expectedStates)) && isempty(setxor(warmControls, expectedControls)));
end

% 시작 시간과 pelvis_tx를 0으로 (문제의 초기 bound)
t = guess.getTimeMat();
guess.setTime(Vector.createFromMat(t - t(1)));
tx = guess.getStateMat(txName);
guess.setState(txName, Vector.createFromMat(tx - tx(1)));
warmDuration = t(end) - t(1);
fprintf(['warm start %s: %d states, %d controls, duration %.6f s, pelvis_tx stride %.6f m, ', ...
         'pelvis average speed %.6f m/s\n'], warmStartPath, numel(warmStates), numel(warmControls), ...
    warmDuration, tx(end) - tx(1), (tx(end) - tx(1)) / warmDuration);
if warmDuration < phaseTimeBounds(1) || warmDuration > phaseTimeBounds(2)
    warning('gen_guess_gait2354_stateFixed:WarmStartTime', ...
        'warm start 시간 %.4f s가 phaseTimeBounds %s 밖에 있습니다 (IPOPT가 bound 안으로 옮긴다).', ...
        warmDuration, mat2str(phaseTimeBounds));
end

%% case loop: 조합마다 문제를 새로 만들어 풀고 결과 폴더를 따로 저장, 요약은 case마다 갱신
resultsRoot = char(java.io.File(resultsDir).getCanonicalPath());
batchTime = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
summaryDir = fullfile(resultsRoot, sprintf('%s_gait2354_guess_passive_summary', resultIndex), batchTime);
if isfolder(summaryDir)
    error('gen_guess_gait2354_stateFixed:Exists', '요약 폴더가 이미 있습니다 (덮어쓰지 않음): %s', summaryDir);
end
mkdir(summaryDir);
summaryPath = fullfile(summaryDir, 'summary.csv');
% case마다 같은 모델·warm start·문제 설정을 쓰고 mesh, tolerance, weight만 바꾼다.
C = struct('modelFile', modelFile, 'modelPath', modelPath, 'profile', profile, 'model', model, ...
    'guess', guess, 'expectedStates', {expectedStates}, 'txName', txName, 'guessSpeed', guessSpeed, ...
    'phaseTimeBounds', phaseTimeBounds, 'maxIterations', maxIterations, 'warmStartPath', warmStartPath, ...
    'warmDuration', warmDuration, 'resultsRoot', resultsRoot, 'resultIndex', resultIndex, ...
    'batchTime', batchTime, 'nCases', nCases, 'summaryPath', summaryPath, ...
    'grid', sprintf('meshTolerance %s x objectiveWeights %s = %d cases', mat2str(meshTolerance), ...
        mat2str(objectiveWeights), nCases));
rows = cell(nCases, 1);
for k = 1:nCases
    rows{k} = runGuessCase(C, k, meshTolerance(caseMesh(k), 1), meshTolerance(caseMesh(k), 2), ...
        weightSets{caseWeight(k)});
    summary = struct2table([rows{1:k}], 'AsArray', true);
    writetable(summary, summaryPath);
end

%% 요약과 guess로 옮기는 명령
fprintf('\n===== gen_guess summary (%s) =====\n', summaryPath);
disp(summary(:, {'Case', 'MeshIntervals', 'Tolerance', 'W_metabolicRate', 'W_activation', ...
    'W_jointAcceleration', 'W_passiveTorque', 'SolverStatus', 'Success', 'NumIterations', 'Objective', ...
    'CoT', 'PelvisSpeed', 'Duration_s'}));
okCases = find(summary.Success)';
if isempty(okCases)
    fprintf('수렴한 case가 없으므로 guess로 옮길 결과가 없다.\n');
else
    % copyfile은 덮어쓰므로 inputs의 기존 guess를 확인한 뒤 하나만 골라 실행한다.
    fprintf(['\nguess 후보 (수렴한 case %d개). run_stateFixed_gait2354.m의 guess로 쓰려면 하나를 골라 옮긴다 ', ...
             '(inputs의 기존 파일을 덮어쓰므로 먼저 확인):\n'], numel(okCases));
    for k = okCases
        fprintf('  case %d: %s\n    copyfile(''%s'', ''%s'')\n    copyfile(''%s'', ''%s'')\n', k, ...
            summary.ResultFolder(k), summary.KinematicsFile(k), guessTargetPath, summary.GRFFile(k), grfTargetPath);
    end
end
failedCases = find(strlength(summary.Message) > 0)';
if ~isempty(failedCases)
    warning('gen_guess_gait2354_stateFixed:CasesFailed', '오류로 멈춘 case: %s (Message 열: %s)', ...
        mat2str(failedCases), summaryPath);
end


function row = runGuessCase(C, k, meshIntervals, tolerance, weights)
% case 하나: 문제 구성, warm start 평가, 결과 폴더와 parameter 저장, solve, 결과·지표 저장.
% 오류는 잡아서 row.Message에 남기고 (다음 case를 계속 푼다) 그때까지 채운 값을 돌려준다.
    import org.opensim.modeling.*
    row = struct('Case', k, 'MeshIntervals', meshIntervals, 'Tolerance', tolerance, ...
        'W_metabolicRate', weights.metabolicRate, 'W_activation', weights.activation, ...
        'W_jointAcceleration', weights.jointAcceleration, 'W_passiveTorque', weights.passiveTorque, ...
        'ResultFolder', "", 'SolverStatus', "", 'Success', false, 'NumIterations', NaN, ...
        'SolverObjective', NaN, 'Objective', NaN, 'WarmStartObjective', NaN, 'CoT', NaN, ...
        'PelvisSpeed', NaN, 'Duration_s', NaN, 'SolverDuration_s', NaN, ...
        'KinematicsFile', "", 'GRFFile', "", 'Message', "");
    S = moco_WoC_gaitObjective('spec');
    weightValues = cellfun(@(n) weights.(n), S.weightNames);
    caseTag = sprintf('m%d_t%s_w%s', meshIntervals, formatTolerance(tolerance), ...
        strjoin(arrayfun(@(v) sprintf('%g', v), weightValues, 'UniformOutput', false), '-'));
    fprintf('\n===== case %d/%d: mesh %d, tolerance %s (convergence = constraint), weights %s =====\n', ...
        k, C.nCases, meshIntervals, formatTolerance(tolerance), mat2str(weightValues));
    try
        toCell = @(v) arrayfun(@(i) char(v.get(i)), 0:v.size()-1, 'UniformOutput', false)';
        model = C.model;
        profile = C.profile;

        %% 문제: 4항 목적함수 + pelvis 평균속도 + 주기성 + profile bound
        study = MocoStudy();
        study.setName('gait2354_stateFixed_passive_guess');
        problem = study.updProblem();
        problem.setModelProcessor(ModelProcessor(model));
        moco_WoC_gaitObjective('addGoal', problem, weights, profile);

        speedGoal = MocoGoal.safeDownCast(OpenSimObject.newInstanceOfType('MocoCoordinateAverageSpeedGoal'));
        speedGoal.setName('pelvis_speed_constraint');
        PropertyHelper.setValueString(profile.pelvisCoordinatePath, speedGoal.updPropertyByName('coordinate_path'));
        speedGoal.setMode('endpoint_constraint');
        speedBounds = StdVectorMocoBounds();
        speedBounds.add(MocoBounds(C.guessSpeed));
        speedGoal.setEndpointConstraintBounds(speedBounds);
        problem.addGoal(speedGoal);

        periodicGoal = MocoPeriodicityGoal('periodicGoal');
        problem.addGoal(periodicGoal);
        for i = 1:numel(C.expectedStates)
            if ~strcmp(C.expectedStates{i}, C.txName)
                periodicGoal.addStatePair(MocoPeriodicityGoalPair(C.expectedStates{i}));
            end
        end

        problem.setTimeBounds(0, C.phaseTimeBounds);
        boundNames = applyProfileBounds(problem, model, profile);
        problem.setStateInfo(C.txName, [0, 3], 0);

        solver = study.initCasADiSolver();
        solver.set_num_mesh_intervals(meshIntervals);
        solver.set_verbosity(2);
        solver.set_optim_solver('ipopt');
        solver.set_optim_convergence_tolerance(tolerance);
        solver.set_optim_constraint_tolerance(tolerance);
        solver.set_optim_max_iterations(C.maxIterations);
        solver.setGuess(C.guess);

        % Moco가 푸는 문제의 구성: cost는 gait_objective 하나, endpoint constraint는 속도와 주기성.
        rep = problem.createRep();
        costs = toCell(rep.createCostNames());
        constraints = toCell(rep.createEndpointConstraintNames());
        fprintf('Moco costs: %s | endpoint constraints: %s\n', strjoin(costs, ', '), strjoin(constraints, ', '));
        if ~isequal(costs, {'gait_objective'}) || ~isempty(setxor(constraints, {'pelvis_speed_constraint', 'periodicGoal'}))
            error('gen_guess_gait2354_stateFixed:Goals', 'cost/endpoint constraint 구성이 예상과 다릅니다.');
        end
        moco_WoC_gaitObjective('check', rep, weights, profile);
        fprintf(['guess problem: time [0, %s] s, pelvis average speed %.6g m/s, mesh %d, tol %g/%g, max %d iterations\n', ...
                 '  periodicity: %d states (all but pelvis_tx); profile bounds: %d coordinates; pelvis_tx [0, 3] m, initial 0\n'], ...
            mat2str(C.phaseTimeBounds), C.guessSpeed, meshIntervals, tolerance, tolerance, C.maxIterations, ...
            numel(C.expectedStates) - 1, numel(boundNames));
        warmEval = moco_WoC_gaitObjective('evaluate', study, model, C.guess, weights, profile, 'warm start');
        row.WarmStartObjective = warmEval.objective;

        %% 결과 폴더와 사용한 parameter (solve가 실패해도 남도록 solve 전에 저장)
        resultName = sprintf('%s%03d_gait2354_guess_passive_%s_%s', C.resultIndex, ...
            nextResultNumber(C.resultsRoot, C.resultIndex), C.batchTime, caseTag);
        resultDir = fullfile(C.resultsRoot, resultName);
        if isfolder(resultDir)
            error('gen_guess_gait2354_stateFixed:Exists', '결과 폴더가 이미 있습니다 (덮어쓰지 않음): %s', resultDir);
        end
        mocoResultDir = fullfile(resultDir, 'result_1', 'moco_result');
        prefix = 'moco_WoC_Solution_iter01';
        longestPath = fullfile(mocoResultDir, [prefix '_unseal_objectiveTerms.csv']);
        if numel(longestPath) >= 260
            % Windows MAX_PATH를 넘는 .sto/.csv는 쓰기가 조용히 실패할 수 있다.
            error('gen_guess_gait2354_stateFixed:PathLength', ['결과 파일 경로가 %d자로 Windows MAX_PATH ', ...
                '(260)를 넘습니다: %s (resultsDir를 더 짧은 경로로 바꾼다)'], numel(longestPath), longestPath);
        end
        mkdir(mocoResultDir);
        row.ResultFolder = string(resultDir);
        params = {'result_name', resultName; 'script', [mfilename '.m']; 'model', C.modelFile; ...
                  'opensim_version', char(opensimCommon.GetVersion()); 'model_profile', profile.name; ...
                  'muscle_model', profile.muscleOpsText; 'objective_definition', S.definition; ...
                  'batch_case', sprintf('%d/%d', k, C.nCases); 'batch_grid', C.grid; ...
                  'batch_summary', C.summaryPath};
        for n = S.weightNames
            params(end+1, :) = {['objective_weight_' n{1}], weights.(n{1})}; %#ok<AGROW>
        end
        params = [params; {
            'guess_speed_mps', C.guessSpeed
            'speed_constraint', sprintf(['MocoCoordinateAverageSpeedGoal pelvis_speed_constraint: ', ...
                '(pelvis_tx(tf) - pelvis_tx(t0)) / (tf - t0) = %.10g m/s, endpoint_constraint'], C.guessSpeed)
            'phase_time_bounds_s', C.phaseTimeBounds
            'periodicity', sprintf('%d states (all but %s)', numel(C.expectedStates) - 1, C.txName)
            'coordinate_bounds', sprintf('profile %s, %d coordinates; pelvis_tx [0 3] m, initial 0', ...
                profile.name, numel(boundNames))
            'mocoMeshIntervals', meshIntervals
            'mocoConvergenceTolerance', tolerance
            'mocoConstraintTolerance', tolerance
            'mocoMaxIterations', C.maxIterations
            'warm_start_sto', char(java.io.File(C.warmStartPath).getCanonicalPath())
            'warm_start_duration_s', C.warmDuration
            'warm_start_objective', warmEval.objective
            'saved_at', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'))}];
        WoC_moco_saveParameters(fullfile(mocoResultDir, [prefix '_parameters.csv']), params);
        fprintf('result folder: %s\n', resultDir);

        %% solve, 저장, 보고
        solution = study.solve();
        status = char(solution.getStatus());
        converged = solution.success();
        row.SolverStatus = string(status);
        row.Success = logical(converged);
        if ~converged
            warning('gen_guess_gait2354_stateFixed:NotConverged', ['case %d/%d: 4항 목적함수 guess가 수렴하지 ', ...
                '않았습니다 (%s). 마지막 iterate를 %s_unseal_* 로 저장합니다 (guess로 쓰지 않음).'], ...
                k, C.nCases, status, prefix);
            solution.unseal();
            prefix = [prefix '_unseal'];
        end
        row.SolverDuration_s = solution.getSolverDuration();   % sealed 해는 unseal 뒤에만 읽을 수 있다
        % kinematics (해 그대로), 발별 GRF, metabolic: WoC_moco_main과 같은 moco_WoC_getResult (한 보행주기)
        moco_WoC_getResult(solution, mocoResultDir, struct('modelPath', C.modelPath, 'prefix', prefix, ...
            'gaitMode', 'modeAsym'));
        kinPath = fullfile(mocoResultDir, [prefix '_kinematics.sto']);
        grfPath = fullfile(mocoResultDir, [prefix '_GRF.sto']);
        row.KinematicsFile = string(kinPath);
        row.GRFFile = string(grfPath);
        header = fileread(kinPath);
        numIterations = regexp(header, 'num_iterations=(\d+)', 'tokens', 'once');
        row.NumIterations = str2double(numIterations{1});
        fprintf('written: %s\n  solver status %s (success %d), %s iterations, solver %.0f s\n', kinPath, status, ...
            converged, numIterations{1}, solution.getSolverDuration());

        r = moco_WoC_gaitObjective('evaluate', study, model, solution, weights, profile, 'solution');
        solverObjective = solution.getObjective();
        row.SolverObjective = solverObjective;
        row.Objective = r.objective;
        row.CoT = r.CoT;
        row.PelvisSpeed = r.pelvisDisplacement / r.duration;
        row.Duration_s = r.duration;
        WoC_moco_saveParameters(fullfile(mocoResultDir, [prefix '_objectiveTerms.csv']), [r.table; {
            'solver_objective', solverObjective; 'solver_status', status; 'solver_success', converged; ...
            'num_iterations', row.NumIterations; 'solver_duration_s', solution.getSolverDuration()}]);
        fprintf('  solver objective %.8g, recomputed %.8g (relative difference %.2g)\n', solverObjective, ...
            r.objective, abs(r.objective - solverObjective) / max(abs(solverObjective), eps));
        fprintf('  pelvis average speed %.6g m/s (target %.6g), duration %.6g s\n', ...
            r.pelvisDisplacement / r.duration, C.guessSpeed, r.duration);
        m = moco_WoC_evalGaitMetrics(C.modelPath, kinPath, 1, 1.0, 5.0);
        fprintf(['guess metrics: v_COM %.4f m/s, v_avg(pelvis) %.4f m/s, P_gate %.4f N*s (R %.3f, L %.3f), ', ...
                 'mean propulsive force %.4f N, effort %.5g, OpenSim CoT %.4f J/kg/m (basal incl.)\n'], ...
            m.com_displacement / m.duration, m.v_avg, m.P_gate_simpson, m.P_gate_foot_simpson(1), ...
            m.P_gate_foot_simpson(2), m.mean_propulsive_force, m.E_simpson, m.CoT_simpson);
        fprintf('  min horizontal joint center distance: %s\n', strjoin(cellfun(@(n, d) sprintf('%s %.4f m', n, d), ...
            m.joint_distance.labels, num2cell(m.joint_distance.min), 'UniformOutput', false), ', '));
    catch err
        row.Message = string(regexprep(err.message, '\s+', ' '));
        warning('gen_guess_gait2354_stateFixed:CaseFailed', 'case %d/%d 오류, 다음 case로 넘어갑니다:\n%s', ...
            k, C.nCases, getReport(err, 'extended', 'hyperlinks', 'off'));
    end
end


function s = formatTolerance(tol)
% 1e-04, 1.5e-05 형태 (폴더 이름과 출력에 같이 쓴다)
    s = regexprep(sprintf('%.6e', tol), '\.?0+e', 'e');
end


function n = nextResultNumber(resultsRoot, prefix)
% 결과 루트의 <prefix><번호>_ 폴더 중 최대 번호 + 1 (WoC_moco_runStateFixedCases와 같이 빠진 번호를
% 재사용하지 않는다).
    n = 1;
    if ~isfolder(resultsRoot), return; end
    entries = dir(resultsRoot);
    names = {entries([entries.isdir]).name};
    tokens = regexpi(names, ['^' regexptranslate('escape', prefix) '(\d+)_'], 'tokens', 'once');
    tokens = tokens(~cellfun(@isempty, tokens));
    if ~isempty(tokens)
        n = max(cellfun(@(t) str2double(t{1}), tokens)) + 1;
    end
end


function names = applyProfileBounds(problem, model, profile)
% moco_WoC_loop의 applyProfileBounds와 같은 bound: 회전 [deg -> rad], 이동 [m]. 이름에 _r/_l이
% 없으면 그 좌표 또는 <이름>_r, <이름>_l. 전진 좌표를 뺀 모든 좌표가 bound를 받아야 한다.
    cs = model.getCoordinateSet();
    rows = [cellfun(@(b) b * pi / 180, profile.coordinateBoundsDeg(:, 2), 'UniformOutput', false), ...
            profile.coordinateBoundsDeg(:, 1); profile.translationBounds(:, [2 1])];
    names = {};
    for r = 1:size(rows, 1)
        name = rows{r, 2};
        if cs.contains(name), targets = {name}; else, targets = {[name '_r'], [name '_l']}; end
        for k = 1:numel(targets)
            path = [char(cs.get(targets{k}).getAbsolutePathString()) '/value'];
            problem.setStateInfo(path, rows{r, 1});
            names{end+1} = path; %#ok<AGROW>
        end
    end
    for k = 0:cs.getSize()-1
        path = [char(cs.get(k).getAbsolutePathString()) '/value'];
        if ~ismember(path, [names, {[profile.pelvisCoordinatePath '/value']}])
            error('gen_guess_gait2354_stateFixed:Bounds', '좌표 %s 의 profile bound가 없습니다.', path);
        end
    end
end
