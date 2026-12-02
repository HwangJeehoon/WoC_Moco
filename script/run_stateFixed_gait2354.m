% run_stateFixed_gait2354.m
%
% run_stateFixed.m의 gait2354_afo_extraContact.osim 버전. 문제 정의, 모드, 결과 구조, 판정은
% run_stateFixed.m과 같다 (minEnergySpeedFixed / min,maxSpeedStateFixed, effort / metabolicCoT,
% impulse / meanForce, equality / range). 모델별 차이는 moco_WoC_modelProfile 'gait2354'이 정한다:
%   - 3D 19좌표 (subtalar, mtp weld), ground_pelvis/pelvis_tx 전진 좌표, 좌표 bound는 profile 값
%   - Thelen2003 근육 54개 -> DeGrooteFregly2016 (ModOpIgnoreTendonCompliance,
%     ModOpReplaceMusclesWithDeGrooteFregly2016, ModOpIgnorePassiveFiberForcesDGF,
%     ModOpScaleActiveFiberForceCurveWidthDGF(1.5)); 최적화, guess 평가, GRF, CoT 재계산에 같은 변환
%   - 발당 SmoothSphereHalfSpaceForce 6개 (s1-s6)를 먼저 합산한 뒤 발별 propulsion gate
%     (적분기, GRF 추출, 지표 계산이 같은 목록을 쓴다)
%   - effort E = 근육 excitation 54개 (AFO 제외, lumbar 토크 구동기 없음 -> lumbarControlBound 없음)
%   - modeAsym (한 보행주기, 주기성: pelvis_tx 외 모든 상태)만 지원. modeSym (반주기 좌우 대칭)은
%     3D 반사 부호를 검증하지 않아 막혀 있다. optMode는 modeOff만.
%   - 좌우 무릎/발목 관절 중심의 수평면 거리 하한 (cfg.jointDistanceMin, MocoFrameDistanceConstraint
%     path constraint, mesh 구간 중간점에서도 검사). summary에 KneeDistMin_m, AnkleDistMin_m 열.
%   - 모델 파일에 passive joint torque 13개 (ExpressionBasedCoordinateForce passive_<좌표>,
%     predictsim_mtp 계수; hip 3자유도/knee/ankle 좌우, lumbar 3자유도). guess, 최적화, 후처리가 같은
%     모델을 쓰며 ID (id_with/withoutAssist)는 이 힘을 빼고 net joint moment로 계산한다.
%   - minEnergySpeedFixed의 cost는 4항 목적함수 하나 (objectiveWeights, moco_WoC_gaitObjective):
%       J = [w_met ΣEdot²/(N·mass) + w_act mean(a²) + w_acc mean((qdd/scale)²) + w_pass mean(τ_pass²)]의
%           한 보행주기 적분 / pelvis_tx 변위
%     E (cfg.energyMetric)는 최소화하지 않고 요약 지표로만 남는다. summary에 W_*, Cost_*, Objective,
%     ObjectiveRecomputed, CoT_gaitObjective (근육 대사율 + basal 1.2·mass, 한 번만) 열.
%     min/maxSpeedStateFixed는 기존 정의 그대로다.
% initial guess: inputs/guess_init_gait2354_stateFixed_passive.sto (gen_guess_gait2354_stateFixed.m이
%   추종 해 _track.sto (gen_guess_gait2354_stateFixed_track.m)에서 warm start해 같은 4항 목적함수,
%   pelvis 평균속도 1.33 m/s, 주기성, profile bound로 푼 해). gen_guess는 results/<resultIndex><번호>_.../에
%   저장만 하므로 고른 해의 kinematics/GRF를 이 이름으로 직접 옮긴다. 이전 guess (_k3067776.sto, full26 +
%   pelvis_ty offset)는 toe-only 궤적이었고 G008이 toe walking 국소해로 수렴했다.
%   guess의 J/CoT는 target 선택에 쓰지 않는다.
% 결과: run_stateFixed.m과 같은 구조 (<resultsDir>/<Index><번호>_<baseTag>_..._asym_J<k>/ 등).
%   Index를 2D 결과(H)와 다르게 두어 번호가 섞이지 않게 한다. 기존 결과 폴더는 덮어쓰지 않는다.
% 플러그인이 없거나 C++ 소스가 바뀌었으면 먼저 빌드 (빌드 후 MATLAB을 새로 시작):
%   run(fullfile('..', 'plugins', 'osimFixedEffortPropulsion', 'build_osimFixedEffortPropulsion.m'))
clc; clear; close all;
thisScriptDir = fileparts(mfilename('fullpath'));
addpath(genpath(fullfile(thisScriptDir, '..', 'src')));

%% ===== 사용자 입력 ===== %%
% 4항 목적함수 weight (minEnergySpeedFixed 전용; gen_guess_gait2354_stateFixed.m과 같은 정의).
% 기본값 500 / 2000 / 50000 / 1000 (predictsim_mtp). 0이면 그 항을 뺀다.
objectiveWeights.metabolicRate = 500;        % w_met  : ΣEdot²/(N·mass) (smooth Bhargava, excitation = activation)
objectiveWeights.activation = 2000;          % w_act  : mean(a²) (근육 54개)
objectiveWeights.jointAcceleration = 50000;  % w_acc  : mean((qdd/scale)²) (좌표 19개)
objectiveWeights.passiveTorque = 1000;       % w_pass : mean(τ_pass²) (passive torque 13개)

Index = 'G';                   % 결과 폴더 접두어 (gait2354). 같은 Index의 마지막 번호 다음부터 이어간다

% 목적함수 설정 (run_stateFixed.m과 같다)
%   에너지 고정 모드 : 'minSpeedStateFixed' | 'maxSpeedStateFixed' : E = E0 (E0_effort/E0_CoT), J 제약에서 평균속도 최소/최대화
%   속도 고정 모드 : 'minEnergySpeedFixed' : v_COM = v0 (v0_list), J 제약에서 4항 목적함수 (objectiveWeights) 최소화
%                    (E0는 쓰지 않음, cfg.energyMetric은 요약 지표)
cfg.objectiveMode = 'minEnergySpeedFixed';

% 에너지 항 설정 (Effort / CoT). target 값은 gait2354 실험 값으로 직접 넣는다.
cfg.energyMetric = 'effort';  % 'effort' | 'metabolicCoT' (minEnergySpeedFixed에서는 요약 지표 E)
E0_effort = [];                     % effort target들 (weight 곱하기 전 effort metric, 무차원; 근육 54개 기준)
E0_CoT = [];                        % metabolic CoT target들 [J/kg/m]

% Speed Fixed 설정 (minEnergySpeedFixed 전용)
v0_list = [1.2, 1.4];           % 평균속도 target들 [m/s] (guess: v_COM 1.43 m/s)
cfg.speedTol = 1e-4;            % |v_COM - v0| 검증 허용오차 [m/s] (SpeedPass)

% State(Target J) Fixed 설정 (J = 한 보행주기 양발 gated propulsive impulse, 발당 접촉력 6개 합)
cfg.propulsionMetric = 'impulse'; % 'impulse' | 'meanForce'
cfg.propulsionConstraintMode = 'range'; % 'equality' | 'range'
% cfg.J_targets = [35, 45];     % equality 전용
cfg.J_bounds = [30 50; 50 70];  % range 전용 n x 2

% Bound 및 Initial guess 설정 (반 걸음 기준 값이며 modeAsym은 WoC_moco_main/moco_WoC_loop이 x2)
if strcmp(cfg.objectiveMode, 'maxSpeedStateFixed')
    boundSets = struct( ...
        'name',      {'X3'}, ...
        'timeBound', {[0.25, 0.8]}, ...   % 한 보행주기 0.5-1.6 s
        'distBound', {[0.4, 1.5]});
elseif strcmp(cfg.objectiveMode, 'minEnergySpeedFixed')
    boundSets = struct( ...
        'name',      {'S1'}, ...
        'timeBound', {[0.25, 0.8]}, ...   % v0 가능 범위 0.25-6.00 m/s (한 보행주기 0.5-1.6 s, 0.4-3.0 m)
        'distBound', {[0.2, 1.5]});
else
    boundSets = struct( ...
        'name',      {'B3'}, ...
        'timeBound', {[0.4, 1.5]}, ...
        'distBound', {[0.20, 1.0]});
end
stateFixedGuess = fullfile(thisScriptDir, '..', 'inputs', 'guess_init_gait2354_stateFixed_passive.sto');
if ~isfile(stateFixedGuess)
    error('run_stateFixed_gait2354:NoGuess', ['%s 가 없습니다. gen_guess_gait2354_stateFixed.m 결과 ', ...
        '(results/<resultIndex><번호>_.../result_1/moco_result/*_kinematics.sto) 중 하나를 골라 이 이름으로 옮기세요.'], ...
        stateFixedGuess);
end
propCases = WoC_moco_propulsionCases(cfg);
guessFor = @(target, setName) repmat({stateFixedGuess}, 1, numel(propCases));   % target: E0 또는 v0

% 기타 설정
cfg.speedWeight = 1;            % 평균속도 cost weight 크기 w_v (방향은 objectiveMode)
cfg.gateSigma = 1.0;            % propulsion gate 폭 sigma [N]
cfg.gateThreshold = 5.0;        % propulsion gate 중심 F0 [N]
cfg.model = 'gait2354_afo_extraContact.osim';
cfg.optMode = 'modeOff';        % gait2354 profile은 modeOff만 지원
cfg.gaitMode = 'modeAsym';      % gait2354 profile은 modeAsym (한 보행주기)만 지원
cfg.meshIntervals = 50;         % 한 보행주기 전체를 50구간으로 나눔 (301점 guess는 이 격자로 보간)
cfg.convergenceTolerance = 1e-4;
cfg.constraintTolerance = 1e-4;
cfg.maxIterations = 5000;
% 좌우 관절 중심 수평면 거리 하한 [m]: [무릎 (tibia_r-tibia_l 원점), 발목 (talus_r-talus_l 원점)].
% 다리가 서로 관통하지 않게 하는 충돌 하한이며 목표 보폭 폭이 아니다. []이면 제약 없음.
cfg.jointDistanceMin = [0.10, 0.08];
cfg.propulsionTol = 1e-2;       % propulsion 위반량 검증 허용오차 [N*s]
if strcmp(cfg.propulsionMetric, 'meanForce'), cfg.propulsionTol = 0.1; end
cfg.propulsionBoundTol = cfg.propulsionTol;
if strcmp(cfg.energyMetric, 'metabolicCoT')
    E0_list = E0_CoT;
    cfg.energyTol = 1e-5;       % |CoT - E0| 검증 허용오차 [J/kg/m]
    % lumbarControlBound 없음: 몸통은 근육(ercspn, intobl, extobl)이 움직이며 CoT에 포함된다.
else
    E0_list = E0_effort;
    cfg.energyTol = 1e-3;
end
isSpeedFixed = strcmp(cfg.objectiveMode, 'minEnergySpeedFixed');
if isSpeedFixed
    cfg.objectiveWeights = objectiveWeights;   % runStateFixedCases -> WoC_moco_main -> moco_WoC_loop
    targetList = v0_list;
else
    targetList = E0_list;
end
cfg.resultsDir = fullfile(thisScriptDir, '..', 'results');
cfg.Index = Index;
cfg.continuation = false;
cfg.runOptimizations = true;
cfg.targetSource = 'experiment (user input)';

%% ===== 공통 initial guess의 지표 (새 모델, 같은 대사 모델·근육 변환) =====
% 한 보행주기 guess이므로 impulse scale 1. guess는 새 접촉 모델에서 동역학적으로 맞지 않는다.
guessMetrics = moco_WoC_evalGaitMetrics(fullfile(thisScriptDir, '..', 'models', cfg.model), ...
    stateFixedGuess, 1, cfg.gateSigma, cfg.gateThreshold);
fprintf(['\n공통 initial guess (%s): effort E = %.6g, metabolic CoT = %.6g J/kg/m, P_gate = %.4g N*s ', ...
         '(mass %.4g kg, d_COM %.4g m, v_COM %.4g m/s, basal %.4g W)\n'], ...
    stateFixedGuess, guessMetrics.E_simpson, guessMetrics.CoT_simpson, guessMetrics.P_gate_simpson, ...
    guessMetrics.mass_kg, guessMetrics.com_displacement, guessMetrics.com_displacement / guessMetrics.duration, ...
    guessMetrics.basal_rate_W);
fprintf('  guess 관절 중심 최소 수평 거리: %s (하한 %s m)\n', strjoin(cellfun(@(n, d) sprintf('%s %.4f m', n, d), ...
    guessMetrics.joint_distance.labels, num2cell(guessMetrics.joint_distance.min), 'UniformOutput', false), ', '), ...
    mat2str(cfg.jointDistanceMin));
if isSpeedFixed
    if isempty(targetList)
        error('run_stateFixed_gait2354:NoSpeedTarget', 'v0_list에 평균속도 target [m/s]을 입력하세요.');
    end
    for b = 1:numel(boundSets)
        vFloor = boundSets(b).distBound(1) / boundSets(b).timeBound(2);
        vCeil = boundSets(b).distBound(2) / boundSets(b).timeBound(1);
        if any(~isfinite(targetList) | targetList < vFloor | targetList > vCeil)
            error('run_stateFixed_gait2354:SpeedTargetOutOfBounds', ['v0_list %s 중 bound 세트 %s로 ', ...
                '만들 수 없는 값이 있습니다 (가능 범위 %.4g-%.4g m/s).'], mat2str(targetList), ...
                boundSets(b).name, vFloor, vCeil);
        end
    end
elseif isempty(E0_list)
    error('run_stateFixed_gait2354:NoEnergyTarget', ['cfg.energyMetric = ''%s'' 의 E0 target이 비어 있습니다. ', ...
        'gait2354 기준 값을 E0_effort / E0_CoT에 직접 입력하세요 (guess 값: effort %.4g, CoT %.4g J/kg/m, ', ...
        '새 접촉 모델에서 동역학적으로 맞지 않는 궤적의 값).'], cfg.energyMetric, guessMetrics.E_simpson, ...
        guessMetrics.CoT_simpson);
elseif strcmp(cfg.energyMetric, 'metabolicCoT')
    for b = 1:numel(boundSets)
        vCeil = boundSets(b).distBound(2) / boundSets(b).timeBound(1);
        cotFloor = guessMetrics.basal_rate_W / (guessMetrics.mass_kg * vCeil);
        if any(E0_list <= cotFloor)
            error('run_stateFixed_gait2354:CoTTargetTooLow', ['E0_CoT %s 중 bound 세트 %s의 basal-only CoT ', ...
                '하한 %.4g J/kg/m (v <= %.3g m/s) 이하인 값이 있습니다.'], mat2str(E0_list), ...
                boundSets(b).name, cotFloor, vCeil);
        end
    end
end

%% ===== target (E0 또는 v0) x bound 세트별 실행 =====
metricTag = '';
if strcmp(cfg.propulsionMetric, 'meanForce'), metricTag = '_mpf'; end
if strcmp(propCases(1).mode, 'range'), metricTag = [metricTag '_jrange']; end
energyTag = '';
if strcmp(cfg.energyMetric, 'metabolicCoT'), energyTag = '_cot'; end
if isSpeedFixed, energyTag = '_obj4'; end   % 4항 목적함수 (E는 요약 지표)
runTime = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
if isSpeedFixed
    baseTag = sprintf('gait2354_speedFixed_min%s%s_%s', metricTag, energyTag, runTime);
else
    baseTag = sprintf('gait2354_stateFixed_%s%s%s_%s', erase(cfg.objectiveMode, 'SpeedStateFixed'), ...
        metricTag, energyTag, runTime);
end
summaries = cell(numel(targetList), numel(boundSets));
for e = 1:numel(targetList)
    if isSpeedFixed
        cfg.speedTarget = targetList(e);
        targetTag = ['V' strrep(sprintf('%g', cfg.speedTarget), '.', 'p')];
        targetText = sprintf('v0 = %g m/s (minimize 4-term objective, w = %g/%g/%g/%g)', cfg.speedTarget, ...
            objectiveWeights.metabolicRate, objectiveWeights.activation, ...
            objectiveWeights.jointAcceleration, objectiveWeights.passiveTorque);
    else
        cfg.E0 = targetList(e);
        targetTag = ['E' strrep(sprintf('%g', cfg.E0), '.', 'p')];
        targetText = sprintf('E0 = %g (%s)', cfg.E0, cfg.energyMetric);
    end
    for b = 1:numel(boundSets)
        cfg.timeBound = boundSets(b).timeBound;
        cfg.distBound = boundSets(b).distBound;
        cfg.guessSto = guessFor(targetList(e), boundSets(b).name);
        cfg.runTag = sprintf('%s_%s_%s', baseTag, targetTag, boundSets(b).name);
        vFloor = cfg.distBound(1) / cfg.timeBound(2);
        vCeil = cfg.distBound(2) / cfg.timeBound(1);
        fprintf('\n##### %s %s, bound set %s: time %s s, dist %s m (half step; x2 in modeAsym, v range %.3f-%.3f m/s) #####\n', ...
            cfg.objectiveMode, targetText, boundSets(b).name, mat2str(cfg.timeBound), ...
            mat2str(cfg.distBound), vFloor, vCeil);
        try
            s = WoC_moco_runStateFixedCases(cfg);
            s.BoundSet = repmat(string(boundSets(b).name), height(s), 1);
            s.VFloor_mps = repmat(vFloor, height(s), 1);
            s.VCeil_mps = repmat(vCeil, height(s), 1);
            summaries{e, b} = s;
        catch ME
            warning('run_stateFixed_gait2354:BoundSetFailed', '%s, bound set %s failed: %s', ...
                targetText, boundSets(b).name, ME.message);
        end
    end
end

summaries = summaries(~cellfun(@isempty, summaries));
if isempty(summaries)
    warning('run_stateFixed_gait2354:NoSummary', '요약할 bound 세트 결과가 없습니다.');
else
    allSummary = vertcat(summaries{:});
    writetable(allSummary, fullfile(cfg.resultsDir, [baseTag '_bounds_summary.csv']));
    if isSpeedFixed
        targetColumns = {'SpeedTarget_mps', 'SpeedCOM_mps', 'SpeedPass', 'Objective', ...
            'ObjectiveRecomputed', 'CoT_gaitObjective', 'EnergyMetric', 'E_actual'};
    else
        targetColumns = {'EnergyMetric', 'E_target', 'E_actual'};
    end
    disp(allSummary(:, [targetColumns, {'BoundSet', 'Case', 'Verdict', ...
        'PropulsionConstraintMode', 'PropulsionLower', 'PropulsionUpper', 'PropulsionActual', ...
        'PropulsionPass', 'PropulsionBoundHits', 'P_gate_actual', 'MeanPropulsiveForce_N', ...
        'v_avg_mps', 'VFloor_mps', 'VCeil_mps', 'PhaseDuration_s', 'PhaseDistance_m', 'BoundHits'}]));
end
