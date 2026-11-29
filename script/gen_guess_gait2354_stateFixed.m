% gen_guess_gait2354_stateFixed.m
%
% run_stateFixed_gait2354.m의 initial guess (inputs/guess_init_gait2354_stateFixed_k3067776.sto)를
% Moco/moco_gait2354/result/success/gait2354_solution_full26.sto에서 명시적으로 만든다.
%
% full26은 같은 19좌표 weld gait2354 (gait2354_afo_weld.osim, heel/front 접촉력 2개/발,
% stiffness 3067776)를 같은 근육 변환 (moco_WoC_modelProfile 'gait2354'의 muscleOps)으로 푼
% 한 보행주기 해다. gait2354_afo_extraContact.osim은 stiffness는 같지만 (3067776) 접촉
% 배치(발당 6개, r = 0.032 m)가 다르므로 이 해는 새 모델에서 수렴한 해가 아니다.
% (inputs/guess_init_gait2354_stateFixed.sto는 이전 stiffness 1e6 기준 offset으로 만든 파일이다.)
% 다음만 바꾼다:
%   1. 상태/control: 새 모델(근육 변환 후)의 상태(system order)와 optimization control
%      (PrescribedController AFO 제외)에 이름으로 대조한다. 빠지거나 남는 이름이 있으면 멈춘다
%      (AFO_r/AFO_l은 AFO_controller가 정하므로 guess에 넣지 않는다).
%   2. 시간: t - t(1) (시작 시간 0)
%   3. pelvis_tx: x - x(t0) (문제의 초기 bound 0, 끝 bound는 거리 bound)
%   4. pelvis_ty: 새 접촉 sphere가 기존 heel보다 약 17 mm 낮아 full26 kinematics 그대로는
%      한 보행주기 평균 수직 GRF가 체중의 약 18배다 (offset +0.0595 m로 1 BW; 이전 stiffness
%      1e6에서는 약 6배, offset +0.0419 m). 주기 해의 필요조건(평균 수직 GRF = 체중)을
%      만족하도록 pelvis_ty 전체에 같은 offset을 더한다 (관절각, 속도, activation, control은 그대로).
% 다른 상태와 control 값은 바꾸지 않는다. 결과 파일이 이미 있으면 덮어쓰지 않고 멈춘다.

clc; clear;
import org.opensim.modeling.*
thisScriptDir = fileparts(mfilename('fullpath'));
addpath(genpath(fullfile(thisScriptDir, '..', 'src')));
Logger.setLevelString('error');

sourcePath = fullfile(thisScriptDir, '..', '..', 'Moco', 'moco_gait2354', 'result', 'success', ...
    'gait2354_solution_full26.sto');
modelFile = 'gait2354_afo_extraContact.osim';
modelPath = fullfile(thisScriptDir, '..', 'models', modelFile);
outPath = fullfile(thisScriptDir, '..', 'inputs', 'guess_init_gait2354_stateFixed_k3067776.sto');
if isfile(outPath)
    error('gen_guess_gait2354_stateFixed:Exists', '이미 있습니다 (덮어쓰지 않음): %s', outPath);
end

profile = moco_WoC_modelProfile(modelFile);
[~, model] = moco_WoC_modelProcessor(modelPath, profile);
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
    error('gen_guess_gait2354_stateFixed:Mismatch', 'source와 모델 변수가 맞지 않습니다 (위 목록).');
end
if ~isequal(sourceStates, expectedStates) || ~isequal(sourceControls, expectedControls)
    % Moco 4.5는 guess 열을 위치로 대응시키므로 순서까지 같아야 한다.
    error('gen_guess_gait2354_stateFixed:Order', 'source의 상태/control 순서가 모델 순서와 다릅니다.');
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

% 4. pelvis_ty offset: 한 보행주기 평균 수직 GRF (양발, 발당 6개 합) = 체중
ty0 = source.getStateMat(tyName);
BW = model.getTotalMass(state) * 9.80665;
duration = t(end) - t(1);
meanFy = @(dy) meanVerticalForce(model, guess, tyName, ty0 + dy, profile, t) / BW;
fprintf('raw full26 kinematics on the new contact model: mean vertical GRF %.4f BW\n', meanFy(0));
dy = fzero(@(d) meanFy(d) - 1, [0, 0.08], optimset('TolX', 1e-7));
guess.setState(tyName, Vector.createFromMat(ty0 + dy));
fprintf('pelvis_ty offset %+.6f m (pelvis_ty %.4f-%.4f -> %.4f-%.4f m): mean vertical GRF %.6f BW\n', ...
    dy, min(ty0), max(ty0), min(ty0) + dy, max(ty0) + dy, meanFy(dy));

guess.write(outPath);
fprintf('written: %s (duration %.6f s)\n', outPath, duration);

% 새 모델 기준 guess 지표 (한 보행주기, impulse scale 1, gate sigma 1 N, F0 5 N)
m = moco_WoC_evalGaitMetrics(modelPath, outPath, 1, 1.0, 5.0);
fprintf(['guess metrics (new model): v_COM %.4f m/s, v_avg(pelvis) %.4f m/s, P_gate %.4f N*s ', ...
         '(R %.3f, L %.3f), P_physical %.4f N*s, mean propulsive force %.4f N, effort %.5g, CoT %.4f J/kg/m\n'], ...
    m.com_displacement / m.duration, m.v_avg, m.P_gate_simpson, m.P_gate_foot_simpson(1), ...
    m.P_gate_foot_simpson(2), m.P_physical_trapz, m.mean_propulsive_force, m.E_simpson, m.CoT_simpson);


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
