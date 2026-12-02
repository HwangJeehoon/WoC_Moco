% gen_guess_gait2354_stateFixed.m
%
% run_stateFixed_gait2354.m (minEnergySpeedFixed)의 initial guess
% inputs/guess_init_gait2354_stateFixed_passive.sto를 main 문제와 같은 4항 목적함수로 만든다.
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
% warm start: warmStartPath (기본: gen_guess_gait2354_stateFixed_track.m의 MocoTrack 해, full26의
%   좌표·GRF 추종 + control effort). 추종과 effort는 그 warm start 단계에서만 쓰며 이 문제의
%   cost는 4항 목적함수 하나뿐이다. warm start의 상태/control 이름과 순서는 모델 상태
%   (system order)와 optimization control (PrescribedController AFO 제외)과 같아야 하고, 시작
%   시간과 pelvis_tx를 0으로 옮겨 초기 guess로 쓴다.
% 저장: 수렴하면 outPath와 발별 GRF (grfOutPath, moco_WoC_writeGRF). 수렴하지 않으면 마지막
%   iterate를 unseal해 failPath (_failed_<실행 시각>)에 저장하고 solver status를 출력한다 (파일
%   header의 status/success에도 남는다). run_stateFixed_gait2354.m은 _failed 파일을 읽지 않는다.
% 보고: 사용한 weight, 항별 weighted cost, 총 objective (solver objective와 비교), pelvis 변위·
%   평균속도, 보고용 CoT (근육 대사율 합 + basal 1.2*mass W, moco_WoC_gaitObjective), 기존 지표
%   (v_COM, P_gate, effort, OpenSim CoT, 관절 중심 거리).
% 수렴 결과 파일 (outPath, grfOutPath)이 이미 있으면 solve 전에 멈춘다 (이전 _failed 파일은 막지
% 않는다). 플러그인 C++ 소스가 바뀌었으면 먼저 빌드하고 MATLAB을
% 새로 시작한다:
%   run(fullfile('..', 'plugins', 'osimFixedEffortPropulsion', 'build_osimFixedEffortPropulsion.m'))
% IPOPT 로그는 프로세스 표준 출력이므로 남기려면:
%   matlab -batch "gen_guess_gait2354_stateFixed" | Tee-Object gen_guess_passive.log

clc; clear;
import org.opensim.modeling.*
thisScriptDir = fileparts(mfilename('fullpath'));
addpath(genpath(fullfile(thisScriptDir, '..', 'src')));
Logger.setLevelString('error');

%% ===== 사용자 입력 ===== %%
% 4항 목적함수 weight (run_stateFixed_gait2354.m과 같은 정의, 기본값은 predictsim_mtp settings.py)
objectiveWeights.metabolicRate     = 500;     % sum Edot^2 / (N_muscle * mass)
objectiveWeights.activation        = 2000;    % mean a^2
objectiveWeights.jointAcceleration = 50000;   % mean (qdd / scale)^2, 19 좌표
objectiveWeights.passiveTorque     = 1000;    % mean tau_pass^2, passive torque 13개
guessSpeed = 1.33;              % pelvis 평균속도 [m/s] (predictsim_mtp 논문 값)
phaseTimeBounds = [0.5, 1.6];   % 한 보행주기 시간 bound [s] (run_stateFixed S1 timeBound [0.25 0.8] x2)
warmStartPath = fullfile(thisScriptDir, '..', 'inputs', 'guess_init_gait2354_stateFixed_track.sto');
meshIntervals = 50;             % G run과 같은 격자 (한 보행주기 50구간)
convergenceTolerance = 1e-4;
constraintTolerance = 1e-4;
maxIterations = 3000;

modelFile = 'gait2354_afo_extraContact.osim';
modelPath = fullfile(thisScriptDir, '..', 'models', modelFile);
outPath = fullfile(thisScriptDir, '..', 'inputs', 'guess_init_gait2354_stateFixed_passive.sto');
grfOutPath = fullfile(thisScriptDir, '..', 'inputs', 'GRF_init_gait2354_stateFixed_passive.sto');
% 실패 궤적은 실행 시각을 붙여 따로 남긴다 (이전 실패 기록은 보관하고 바로 다시 실행할 수 있다).
failPath = fullfile(thisScriptDir, '..', 'inputs', sprintf('guess_init_gait2354_stateFixed_passive_failed_%s.sto', ...
    char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'))));
for existing = {outPath, grfOutPath}
    if isfile(existing{1})
        error('gen_guess_gait2354_stateFixed:Exists', '이미 있습니다 (덮어쓰지 않음): %s', existing{1});
    end
end
weights = moco_WoC_gaitObjective('weights', objectiveWeights);
if ~isnumeric(guessSpeed) || ~isscalar(guessSpeed) || ~isfinite(guessSpeed) || guessSpeed <= 0
    error('gen_guess_gait2354_stateFixed:Speed', 'guessSpeed는 양의 유한 scalar [m/s]여야 합니다.');
end
if ~isnumeric(phaseTimeBounds) || numel(phaseTimeBounds) ~= 2 || any(~isfinite(phaseTimeBounds)) || ...
        phaseTimeBounds(1) <= 0 || phaseTimeBounds(1) >= phaseTimeBounds(2)
    error('gen_guess_gait2354_stateFixed:TimeBounds', 'phaseTimeBounds는 [lower, upper] (0 < lower < upper) [s]여야 합니다.');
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
speedBounds.add(MocoBounds(guessSpeed));
speedGoal.setEndpointConstraintBounds(speedBounds);
problem.addGoal(speedGoal);

periodicGoal = MocoPeriodicityGoal('periodicGoal');
problem.addGoal(periodicGoal);
for k = 1:numel(expectedStates)
    if ~strcmp(expectedStates{k}, txName)
        periodicGoal.addStatePair(MocoPeriodicityGoalPair(expectedStates{k}));
    end
end

problem.setTimeBounds(0, phaseTimeBounds);
boundNames = applyProfileBounds(problem, model, profile);
problem.setStateInfo(txName, [0, 3], 0);

solver = study.initCasADiSolver();
solver.set_num_mesh_intervals(meshIntervals);
solver.set_verbosity(2);
solver.set_optim_solver('ipopt');
solver.set_optim_convergence_tolerance(convergenceTolerance);
solver.set_optim_constraint_tolerance(constraintTolerance);
solver.set_optim_max_iterations(maxIterations);
solver.setGuess(guess);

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
    mat2str(phaseTimeBounds), guessSpeed, meshIntervals, convergenceTolerance, constraintTolerance, maxIterations, ...
    numel(expectedStates) - 1, numel(boundNames));
moco_WoC_gaitObjective('evaluate', study, model, guess, weights, profile, 'warm start');

%% solve, 저장, 보고
solution = study.solve();
status = char(solution.getStatus());
converged = solution.success();
if converged
    savePath = outPath;
else
    warning('gen_guess_gait2354_stateFixed:NotConverged', ['4항 목적함수 guess가 수렴하지 않았습니다 (%s). ', ...
        '마지막 iterate를 %s 에 저장합니다 (run_stateFixed_gait2354.m의 guess로 쓰지 않음).'], status, failPath);
    solution.unseal();
    savePath = failPath;
end
solution.write(savePath);
header = fileread(savePath);
numIterations = regexp(header, 'num_iterations=(\d+)', 'tokens', 'once');
fprintf('written: %s\n  solver status %s (success %d), %s iterations, solver %.0f s\n', savePath, status, ...
    converged, numIterations{1}, solution.getSolverDuration());
if converged
    moco_WoC_writeGRF(outPath, modelPath, grfOutPath);
end

r = moco_WoC_gaitObjective('evaluate', study, model, solution, weights, profile, 'solution');
solverObjective = solution.getObjective();
fprintf('  solver objective %.8g, recomputed %.8g (relative difference %.2g)\n', solverObjective, ...
    r.objective, abs(r.objective - solverObjective) / max(abs(solverObjective), eps));
fprintf('  pelvis average speed %.6g m/s (target %.6g), duration %.6g s\n', ...
    r.pelvisDisplacement / r.duration, guessSpeed, r.duration);
m = moco_WoC_evalGaitMetrics(modelPath, savePath, 1, 1.0, 5.0);
fprintf(['guess metrics: v_COM %.4f m/s, v_avg(pelvis) %.4f m/s, P_gate %.4f N*s (R %.3f, L %.3f), ', ...
         'mean propulsive force %.4f N, effort %.5g, OpenSim CoT %.4f J/kg/m (basal incl.)\n'], ...
    m.com_displacement / m.duration, m.v_avg, m.P_gate_simpson, m.P_gate_foot_simpson(1), ...
    m.P_gate_foot_simpson(2), m.mean_propulsive_force, m.E_simpson, m.CoT_simpson);
fprintf('  min horizontal joint center distance: %s\n', strjoin(cellfun(@(n, d) sprintf('%s %.4f m', n, d), ...
    m.joint_distance.labels, num2cell(m.joint_distance.min), 'UniformOutput', false), ', '));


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
