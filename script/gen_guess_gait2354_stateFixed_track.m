% gen_guess_gait2354_stateFixed_track.m
%
% gen_guess_gait2354_stateFixed.m (4항 목적함수 guess)의 warm start
% (inputs/guess_init_gait2354_stateFixed_track.sto)를 Moco/moco_gait2354/result/success/
% gait2354_solution_full26.sto를 새 모델에서 추종하는 MocoTrack 해로 만든다 (좌표·GRF 추종과
% control effort는 이 warm start 단계에서만 쓴다). 모델 파일에 저장된 passive joint torque
% 13개도 이 문제의 모델에 포함된다 (이전 _track.sto는 passive torque 추가 전에 만든 해).
%
% full26은 같은 19좌표 weld gait2354 (gait2354_afo_weld.osim, heel/front 접촉력 2개/발,
% stiffness 3067776)를 같은 근육 변환 (moco_WoC_modelProfile 'gait2354'의 muscleOps)으로 푼
% 한 보행주기 해다. gait2354_afo_extraContact.osim은 stiffness는 같지만 (3067776) 접촉
% 배치(발당 6개, r = 0.032 m)가 다르므로 이 해는 새 모델에서 수렴한 해가 아니다.
% 이 파일의 이전 버전은 full26을 그대로 옮기고 pelvis_ty 전체에 같은 offset을 더해
% inputs/guess_init_gait2354_stateFixed_k3067776.sto를 만들었다. 새 sphere에서는 push-off의 toes
% sphere가 heel strike의 calcn sphere보다 약 50 mm 깊이 들어가므로, 평균 수직 GRF를 체중에
% 맞추면 calcn sphere가 바닥에 닿지 않는 toe-only 궤적(체공 39%, 양발 지지 없음)이 되고, 그
% guess에서 푼 G008은 toe walking 국소해로 수렴했다. 그래서 관절각도 새 접촉에 맞게 바꾸는
% 추종 문제를 푼다:
%   1. 상태/control: 새 모델(근육 변환 후)의 상태(system order)와 optimization control
%      (PrescribedController AFO 제외)에 이름으로 대조한다. 빠지거나 남는 이름이 있으면 멈춘다
%      (AFO_r/AFO_l은 AFO_controller가 정하며 모델 파일의 값은 0, modeOff와 같다).
%   2. 시간: t - t(1) (시작 시간 0)
%   3. pelvis_tx: x - x(t0) (문제의 초기 bound 0)
%   4. pelvis_ty offset: 한 보행주기 평균 수직 GRF = 체중이 되도록 pelvis_ty 전체에 같은 offset을
%      더한다. 이 궤적은 아래 MocoTrack의 초기 guess로만 쓴다.
%   5. MocoTrack (G run과 같은 모델, 근육 변환, reserve 없음):
%      - 좌표 값 추종: full26 (2-3 정규화)의 좌표 값 18개, pelvis_ty는 reference에서 빼서 자유.
%        속도는 추종하지 않는다. weight는 전체 stateTrackingWeight, 좌표별 1.
%      - GRF 추종: MocoContactTrackingGoal, 발마다 sphere s1-s6 합 vs full26 GRF
%        (gait2354_solution_GRF_full26.sto, 3성분, 정규화 없음, 1/(mg) 적분).
%      - control effort: MocoTrack 기본 control_effort (근육 excitation 54개, AFO 제외).
%      - 주기성: pelvis_tx를 뺀 모든 상태 (G run modeAsym과 같다).
%      - bound: moco_WoC_modelProfile 'gait2354'의 좌표/이동 bound (G run과 같다), pelvis_tx는
%        초기값 0. 시간은 full26 한 보행주기로 고정.
%      - solver: CasADi, mesh meshIntervals (G run과 같은 격자), IPOPT 허용오차 1e-4.
%   6. solve 후 저장 (수렴하지 못하면 경고 후 unseal한 마지막 iterate를 저장)하고, 발별 GRF를
%      inputs/GRF_init_gait2354_stateFixed_track.sto (moco_WoC_writeGRF, G run의 _GRF.sto와 같은 형식)로 저장한다. 추종 오차,
%      접촉 패턴 (calcn/toes sphere 하중 비율, 접지 구간), 지표 (v_COM, P_gate, effort, CoT, 관절
%      중심 거리)를 출력한다.
% 결과 파일 (해 또는 GRF)이 이미 있으면 solve 전에 덮어쓰지 않고 멈춘다. IPOPT 로그는 MATLAB 출력이 아니라
% 프로세스 표준 출력이므로 남기려면 다음처럼 실행한다:
%   matlab -batch "gen_guess_gait2354_stateFixed_track" | Tee-Object gen_guess_track.log

clc; clear;
import org.opensim.modeling.*
thisScriptDir = fileparts(mfilename('fullpath'));
addpath(genpath(fullfile(thisScriptDir, '..', 'src')));
Logger.setLevelString('error');

% MocoTrack 설정. 시작 크기 기준 (full26 주기 0.967 s, 체중 mg 약 736 N): 좌표 18개 RMS 3 deg
% 오차의 추종 항 약 0.47, full26 control의 effort 항 약 0.46, 발마다 RMS 100 N 오차의 GRF 항 약 0.53.
meshIntervals = 50;             % G run과 같은 격자 (한 보행주기 50구간)
stateTrackingWeight = 10;       % 좌표 값 추종 전체 weight (좌표별 1)
controlEffortWeight = 1;        % MocoTrack control_effort weight
grfTrackingWeight = 0.02;       % MocoContactTrackingGoal weight
convergenceTolerance = 1e-4;
constraintTolerance = 1e-4;
maxIterations = 3000;

sourceDir = fullfile(thisScriptDir, '..', '..', 'Moco', 'moco_gait2354', 'result', 'success');
sourcePath = fullfile(sourceDir, 'gait2354_solution_full26.sto');
grfPath = fullfile(sourceDir, 'gait2354_solution_GRF_full26.sto');
modelFile = 'gait2354_afo_extraContact.osim';
modelPath = fullfile(thisScriptDir, '..', 'models', modelFile);
outPath = fullfile(thisScriptDir, '..', 'inputs', 'guess_init_gait2354_stateFixed_track.sto');
grfOutPath = fullfile(thisScriptDir, '..', 'inputs', 'GRF_init_gait2354_stateFixed_track.sto');
for existing = {outPath, grfOutPath}
    if isfile(existing{1})
        error('gen_guess_gait2354_stateFixed_track:Exists', '이미 있습니다 (덮어쓰지 않음): %s', existing{1});
    end
end

profile = moco_WoC_modelProfile(modelFile);
[modelProcessor, model] = moco_WoC_modelProcessor(modelPath, profile);
state = model.initSystem();
txName = [profile.pelvisCoordinatePath '/value'];
tyName = strrep(txName, 'pelvis_tx', 'pelvis_ty');

% 1. 이름 대조 (상태: system order, control: optimization control의 모델 순서)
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

source = MocoTrajectory(sourcePath);
% MocoTrajectory의 MATLAB binding에는 slack 이름 조회가 없어 header의 num_slacks를 읽는다.
numSlacks = str2double(regexp(fileread(sourcePath), 'num_slacks=(\d+)', 'tokens', 'once'));
sourceStates = toCell(source.getStateNames());
sourceControls = toCell(source.getControlNames());
fprintf('source %s: %d states, %d controls, %d multipliers, %d slacks, %d parameters, %d times [%.6f, %.6f] s\n', ...
    sourcePath, numel(sourceStates), numel(sourceControls), source.getNumMultipliers(), ...
    numSlacks, source.getNumParameters(), source.getNumTimes(), ...
    source.getInitialTime(), source.getFinalTime());
fprintf('model (%s): %d states, %d optimization controls; prescribed by controllers: %s\n', ...
    profile.muscleOpsText, numel(expectedStates), numel(expectedControls), strjoin(prescribed, ', '));
report = {
    'states missing in source', setdiff(expectedStates, sourceStates)
    'source states not in model', setdiff(sourceStates, expectedStates)
    'controls missing in source', setdiff(expectedControls, sourceControls)
    'source controls not optimized', setdiff(sourceControls, expectedControls)};
for k = 1:size(report, 1)
    fprintf('  %s: %d {%s}\n', report{k, 1}, numel(report{k, 2}), strjoin(report{k, 2}, ', '));
end
if any(cellfun(@numel, report(:, 2)) > 0) || source.getNumMultipliers() > 0 || ...
        ~(numSlacks == 0) || source.getNumParameters() > 0
    error('gen_guess_gait2354_stateFixed_track:Mismatch', 'source와 모델 변수가 맞지 않습니다 (위 목록).');
end
if ~isequal(sourceStates, expectedStates) || ~isequal(sourceControls, expectedControls)
    % Moco 4.5는 guess 열을 위치로 대응시키므로 순서까지 같아야 한다.
    error('gen_guess_gait2354_stateFixed_track:Order', 'source의 상태/control 순서가 모델 순서와 다릅니다.');
end

% 2-3. 시작 시간과 pelvis_tx 정규화, 주기성 확인 (pelvis_tx 제외)
guess = MocoTrajectory(sourcePath);
t = source.getTimeMat();
guess.setTime(Vector.createFromMat(t - t(1)));
tx = source.getStateMat(txName);
guess.setState(txName, Vector.createFromMat(tx - tx(1)));
X = source.getStatesTrajectoryMat();
U = source.getControlsTrajectoryMat();
gap = abs(X(end, :) - X(1, :));
gap(strcmp(sourceStates, txName)) = 0;
[maxGap, iGap] = max(gap);
fprintf(['time %.6f -> 0 s, duration %.6f s; pelvis_tx %.6f -> 0 m (stride %.6f m); ', ...
         'max |x(tf) - x(t0)| without pelvis_tx %.3g (%s); max |u(tf) - u(t0)| %.3g\n'], ...
    t(1), t(end) - t(1), tx(1), tx(end) - tx(1), maxGap, sourceStates{iGap}, max(abs(U(end, :) - U(1, :))));

% 4. pelvis_ty offset: 한 보행주기 평균 수직 GRF (양발, 발당 6개 합) = 체중. MocoTrack 초기 guess 전용.
ty0 = source.getStateMat(tyName);
BW = model.getTotalMass(state) * 9.80665;
duration = t(end) - t(1);
meanFy = @(dy) meanVerticalForce(model, guess, tyName, ty0 + dy, profile, t) / BW;
fprintf('raw full26 kinematics on the new contact model: mean vertical GRF %.4f BW\n', meanFy(0));
dy = fzero(@(d) meanFy(d) - 1, [0, 0.08], optimset('TolX', 1e-7));
guess.setState(tyName, Vector.createFromMat(ty0 + dy));
fprintf('initial guess for tracking: pelvis_ty offset %+.6f m (pelvis_ty %.4f-%.4f -> %.4f-%.4f m), mean vertical GRF %.6f BW\n', ...
    dy, min(ty0), max(ty0), min(ty0) + dy, max(ty0) + dy, meanFy(dy));

%% 5. MocoTrack 문제
% 좌표 값 reference: 2-3을 적용한 full26의 좌표 값 열 (pelvis_ty 제외, 속도/activation 제외).
coordinateValues = sourceStates(endsWith(sourceStates, '/value'));
trackedNames = coordinateValues(~strcmp(coordinateValues, tyName));
reference = guess.exportToStatesTable();
labels = toCell(reference.getColumnLabels());
for k = 1:numel(labels)
    if ~ismember(labels{k}, trackedNames)
        reference.removeColumn(labels{k});
    end
end
if ~isequal(sort(toCell(reference.getColumnLabels())), sort(trackedNames))
    error('gen_guess_gait2354_stateFixed_track:Reference', '추종 reference 열이 좌표 값 %d개와 다릅니다.', numel(trackedNames));
end

track = MocoTrack();
track.setName('gait2354_full26_tracking');
track.setModel(modelProcessor);
track.setStatesReference(TableProcessor(reference));
track.set_states_global_tracking_weight(stateTrackingWeight);
track.set_control_effort_weight(controlEffortWeight);
track.set_initial_time(0);
track.set_final_time(duration);
track.set_mesh_interval(duration / meshIntervals);
study = track.initialize();
problem = study.updProblem();

% 주기성: pelvis_tx를 뺀 모든 상태 (좌표 값/속도, activation)
periodicGoal = MocoPeriodicityGoal('periodicGoal');
problem.addGoal(periodicGoal);
for k = 1:numel(expectedStates)
    if ~strcmp(expectedStates{k}, txName)
        periodicGoal.addStatePair(MocoPeriodicityGoalPair(expectedStates{k}));
    end
end

% GRF 추종: full26 GRF (같은 시간 축, 0부터)를 발마다 sphere 6개 합과 비교한다. s1-s4는 calcn,
% s5-s6은 toes에 붙어 있으므로 ExternalForce의 applied_to_body는 calcn, toes는 alternative frame.
grfTable = TimeSeriesTable(grfPath);
grfTime = grfTable.getIndependentColumn();
grfSpan = [double(grfTime.get(0)), double(grfTime.get(grfTime.size()-1))];
if abs(t(1)) > 1e-12 || any(abs(grfSpan - [t(1), t(end)]) > 1e-9)
    error('gen_guess_gait2354_stateFixed_track:GrfTime', 'GRF 시간 [%.6f, %.6f] s가 full26 시간 [%.6f, %.6f] s와 다릅니다.', ...
        grfSpan(1), grfSpan(2), t(1), t(end));
end
extLoads = ExternalLoads();
extLoads.setDataFileName(grfPath);
contactTracking = MocoContactTrackingGoal('grf_tracking', grfTrackingWeight);
sides = {'r', 'l'};
for k = 1:numel(sides)
    sd = sides{k};
    ef = ExternalForce();
    ef.setName(['GRF_' sd]);
    ef.set_applied_to_body(['calcn_' sd]);
    ef.set_force_expressed_in_body('ground');
    ef.set_point_expressed_in_body('ground');
    ef.set_force_identifier(['ground_force_' sd '_v']);
    ef.set_point_identifier(['ground_force_' sd '_p']);
    ef.set_torque_identifier(['ground_torque_' sd '_']);
    extLoads.cloneAndAppend(ef);
    forcePaths = StdVectorString();
    for c = 1:numel(profile.contactPaths.(sd))
        forcePaths.add(profile.contactPaths.(sd){c});
    end
    altFrames = StdVectorString();
    altFrames.add(['/bodyset/toes_' sd]);
    contactTracking.addContactGroup(MocoContactTrackingGoalGroup(forcePaths, ['GRF_' sd], altFrames));
end
contactTracking.setExternalLoads(extLoads);
problem.addGoal(contactTracking);

% bound: G run과 같은 profile bound, pelvis_tx는 초기값 0 (끝은 추종이 정한다)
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
fprintf(['MocoTrack: time [0, %.6f] s fixed, mesh %d, tol %g/%g, max %d iterations\n', ...
         '  state tracking: %d coordinate values (global weight %g, 1 each; pelvis_ty free, speeds not tracked)\n', ...
         '  control effort weight %g; GRF tracking weight %g (GRF_r/GRF_l = %s, %s)\n', ...
         '  periodicity: %d states (all but pelvis_tx); profile bounds: %d coordinates; pelvis_tx [0, 3] m, initial 0\n'], ...
    duration, meshIntervals, convergenceTolerance, constraintTolerance, maxIterations, numel(trackedNames), ...
    stateTrackingWeight, controlEffortWeight, grfTrackingWeight, profile.contactDescription, grfPath, ...
    numel(expectedStates) - 1, numel(boundNames));

%% 6. solve, 저장, 보고
solution = study.solve();
if ~solution.success()
    warning('gen_guess_gait2354_stateFixed_track:NotConverged', ['MocoTrack이 수렴하지 않았습니다 (%s). ', ...
        '마지막 iterate를 저장합니다. guess로 쓰기 전에 아래 추종 오차와 접촉 패턴을 확인하세요.'], ...
        char(solution.getStatus()));
    solution.unseal();
end
solution.write(outPath);
header = fileread(outPath);
numIterations = regexp(header, 'num_iterations=(\d+)', 'tokens', 'once');
fprintf('written: %s\n  status %s, %s iterations, solver %.0f s\n', outPath, char(solution.getStatus()), ...
    numIterations{1}, solution.getSolverDuration());
moco_WoC_writeGRF(outPath, modelPath, grfOutPath);
objective = regexp(header, '(?m)^objective=([^\r\n]+)', 'tokens', 'once');
terms = regexp(header, 'objective_(\w+)=([^\r\n]+)', 'tokens');
fprintf('  objective %s = %s\n', objective{1}, ...
    strjoin(cellfun(@(c) sprintf('%s %s', c{1}, c{2}), terms, 'UniformOutput', false), ' + '));

% 추종 오차 (reference = 2-3 정규화한 full26, 해의 시간에서 보간)
ts = solution.getTimeMat();
fprintf('  tracking RMS / max |error| (deg, translations mm):\n');
for k = 1:numel(trackedNames)
    err = solution.getStateMat(trackedNames{k}) - interp1(t - t(1), guess.getStateMat(trackedNames{k}), ts);
    name = regexprep(trackedNames{k}, '^.*/([^/]+)/value$', '$1');
    scale = 180 / pi;
    if ismember(name, {'pelvis_tx', 'pelvis_ty', 'pelvis_tz'}), scale = 1000; end
    fprintf('    %-18s %7.2f %7.2f\n', name, scale * sqrt(mean(err.^2)), scale * max(abs(err)));
end
ty = solution.getStateMat(tyName);
fprintf('  pelvis_ty %.4f-%.4f m (full26 %.4f-%.4f m)\n', min(ty), max(ty), min(ty0), max(ty0));
reportContacts(model, solution, profile, BW);
m = moco_WoC_evalGaitMetrics(modelPath, outPath, 1, 1.0, 5.0);
fprintf(['guess metrics (new model): v_COM %.4f m/s, v_avg(pelvis) %.4f m/s, P_gate %.4f N*s ', ...
         '(R %.3f, L %.3f), P_physical %.4f N*s, mean propulsive force %.4f N, effort %.5g, CoT %.4f J/kg/m\n'], ...
    m.com_displacement / m.duration, m.v_avg, m.P_gate_simpson, m.P_gate_foot_simpson(1), ...
    m.P_gate_foot_simpson(2), m.P_physical_trapz, m.mean_propulsive_force, m.E_simpson, m.CoT_simpson);
fprintf('  min horizontal joint center distance: %s\n', strjoin(cellfun(@(n, d) sprintf('%s %.4f m', n, d), ...
    m.joint_distance.labels, num2cell(m.joint_distance.min), 'UniformOutput', false), ', '));


function value = meanVerticalForce(model, guess, tyName, ty, profile, t)
% 양발 접촉력(profile.contactPaths, 발마다 6개)의 수직 성분 합의 시간 평균 [N]
    import org.opensim.modeling.*
    guess.setState(tyName, Vector.createFromMat(ty));
    states = StatesTrajectory.createFromStatesTable(model, guess.exportToStatesTable(), false, true);
    paths = [profile.contactPaths.r, profile.contactPaths.l];
    forces = cellfun(@(p) SmoothSphereHalfSpaceForce.safeDownCast(model.getComponent(p)), paths, ...
        'UniformOutput', false);
    fy = zeros(states.getSize(), 1);
    for k = 0:states.getSize()-1
        s = states.get(k);
        model.realizeVelocity(s);
        for j = 1:numel(forces)
            fy(k+1) = fy(k+1) + forces{j}.getSphereForce(s).get(1).get(1);
        end
    end
    value = trapz(t, fy) / (t(end) - t(1));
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
            error('gen_guess_gait2354_stateFixed_track:Bounds', '좌표 %s 의 profile bound가 없습니다.', path);
        end
    end
end


function reportContacts(model, solution, profile, BW)
% 발마다 sphere별 수직 impulse 비율 (s1-s4 calcn, s5-s6 toes), 평균 수직 GRF, 접지 구간 (Fy > 20 N)
    import org.opensim.modeling.*
    states = StatesTrajectory.createFromStatesTable(model, solution.exportToStatesTable(), false, true);
    t = solution.getTimeMat();
    sides = {'r', 'l'};
    ankle = model.getCoordinateSet();
    for k = 1:numel(sides)
        paths = profile.contactPaths.(sides{k});
        forces = cellfun(@(p) SmoothSphereHalfSpaceForce.safeDownCast(model.getComponent(p)), paths, ...
            'UniformOutput', false);
        fy = zeros(numel(t), numel(paths));
        q = zeros(numel(t), 1);
        for i = 0:states.getSize()-1
            s = states.get(i);
            model.realizeVelocity(s);
            for j = 1:numel(forces)
                fy(i+1, j) = forces{j}.getSphereForce(s).get(1).get(1);
            end
            q(i+1) = ankle.get(['ankle_angle_' sides{k}]).getValue(s);
        end
        impulse = trapz(t, fy);
        on = sum(fy, 2) > 20;
        edges = diff([false; on; false]);
        starts = t(edges(1:end-1) == 1);
        stops = t(edges(2:end) == -1);
        fprintf(['  %s foot: mean vertical GRF %.3f BW, peak %.2f BW, vertical impulse share s1..s6 %s %%, ', ...
                 'stance %.2f of stride, contact intervals %s, ankle %.1f to %.1f deg\n'], upper(sides{k}), ...
            trapz(t, sum(fy, 2)) / (t(end) - t(1)) / BW, max(sum(fy, 2)) / BW, ...
            mat2str(round(100 * impulse / sum(impulse))), mean(on), ...
            strjoin(arrayfun(@(a, b) sprintf('%.3f-%.3f s', a, b), starts, stops, 'UniformOutput', false), ', '), ...
            rad2deg(min(q)), rad2deg(max(q)));
    end
end
