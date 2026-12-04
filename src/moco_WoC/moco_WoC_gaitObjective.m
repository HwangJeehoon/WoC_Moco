function varargout = moco_WoC_gaitObjective(action, varargin)
% moco_WoC_gaitObjective
%
%   gait2354 4항 목적함수 (predictsim_mtp commit 302f006 main.py의 J에서 팔 항과 control 항을 뺀
%   형태)의 정의를 한 곳에 둔다. gen_guess_gait2354_stateFixed.m (guess)과 moco_WoC_loop
%   (minEnergySpeedFixed, opts.mocoObjectiveWeights)이 같은 component, goal, 평가를 쓴다.
%
%     J = (1/d) int [ w_met * sum_m Edot_m^2 / (N_muscle * mass)
%                   + w_act * mean_m a_m^2
%                   + w_acc * mean_c (qdd_c / s_c)^2
%                   + w_pass * mean_f tau_f^2 ] dt
%     d = pelvis_tx(tf) - pelvis_tx(t0)  (한 번만 나눈다; main.py: sum(J) / distTraveled)
%
%     Edot_m : 근육별 smooth Bhargava2004 대사율 [W] (basal 없음). 원본처럼 activation을
%              excitation 인자로 넘긴다 (plugin GaitObjectiveTerms 설명 참고).
%     a_m    : 근육 activation (54개, AFO 제외)
%     qdd_c  : 19개 가동 좌표 가속도 (pelvis 6개 포함, explicit mode의 forward dynamics 값)
%     s_c    : bounds.py getBoundsAcceleration의 scale (아래 accelerationScales)
%     tau_f  : 모델에 저장된 ExpressionBasedCoordinateForce 13개의 force_magnitude [N*m]
%              tau = k0 exp(k1 (q - theta_upper)) + k2 exp(k3 (q - theta_lower)) - 0.1 qdot
%
%   보고용 CoT = (int sum_m Edot_m dt + 1.2 * mass * T) / (mass * d)  [J/kg/m]
%   (basal 1.2*mass^1 W를 한 번만 더한다. 기존 CoT_simpson 등은 OpenSim total_metabolic_rate가
%   basal을 포함하므로 그대로 둔다.)
%
%   사용법:
%     S = moco_WoC_gaitObjective('spec')
%         계수표, scale, 근육 파라미터, 기본 weight, component/goal 이름
%     w = moco_WoC_gaitObjective('weights', w)
%         weight struct 검사 (필드 metabolicRate, activation, jointAcceleration, passiveTorque;
%         유한한 0 이상 scalar). 필드 순서를 정규화해 돌려준다.
%     info = moco_WoC_gaitObjective('addTerms', model, profile)
%         처리된 모델(근육 변환 후)에 GaitObjectiveTerms를 추가한다 (플러그인 로드 필요).
%         모델의 passive force 13개 (좌표 대응 포함), 근육 파라미터 대응, 좌표 scale을 검사한다.
%     goal = moco_WoC_gaitObjective('addGoal', problem, w, profile)
%         MocoGaitObjectiveGoal 'gait_objective' (cost, weight 1)를 추가한다.
%     checks = moco_WoC_gaitObjective('check', rep, w, profile)
%         MocoProblemRep의 cost가 요청한 goal (종류, weight, 경로, mode)인지 검사한다.
%     r = moco_WoC_gaitObjective('evaluate', study, model, traj, w, profile, label)
%         궤적에서 항별 적분, weighted cost, 총 objective, pelvis 변위, 보고용 CoT를 계산하고
%         출력한다 (MocoStudy.analyze, Hermite-Simpson 격자의 Simpson 적분 = Moco 적분 규칙).
%         model: 문제의 ModelProcessor에 넣은 처리된 모델 (rep.getModelBase()가 아님).
%         r.table은 WoC_moco_saveParameters로 저장할 수 있는 N x 2 cell이다.

    switch action
        case 'spec'
            varargout{1} = spec();
        case 'weights'
            varargout{1} = checkWeights(varargin{1});
        case 'addTerms'
            varargout{1} = addTerms(varargin{:});
        case 'addGoal'
            varargout{1} = addGoal(varargin{:});
        case 'check'
            varargout{1} = checkGoal(varargin{:});
        case 'evaluate'
            varargout{1} = evaluate(varargin{:});
        otherwise
            error('moco_WoC_gaitObjective: 알 수 없는 action ''%s''.', action);
    end
end


function S = spec()
    S.weightNames = {'metabolicRate', 'activation', 'jointAcceleration', 'passiveTorque'};
    % predictsim_mtp settings.py 기본값 (metabolicEnergyRateTerm, activationTerm,
    % jointAccelerationTerm, passiveTorqueTerm)
    S.defaultWeights = struct('metabolicRate', 500, 'activation', 2000, ...
        'jointAcceleration', 50000, 'passiveTorque', 1000);
    S.goalProperties = {'metabolic_rate_weight', 'activation_weight', ...
        'joint_acceleration_weight', 'passive_torque_weight'};
    S.termOutputs = {'metabolic_term', 'activation_term', 'joint_acceleration_term', ...
        'passive_torque_term'};
    S.componentPath = '/gaitObjectiveTerms';
    S.goalName = 'gait_objective';

    % Passive (limit) joint torques: predictsim_mtp main.py의 getLimitTorques 계수 (gait2392와 같은
    % 좌표 부호: hip 좌우 같은 계수, 왼쪽 adduction/rotation 축은 모델에서 반전되어 양수가 내전/내회전,
    % knee 음수 = 굴곡, ankle 양수 = 배측굴곡). 좌표 이름에 _r/_l이 없으면 좌우 두 좌표.
    % 열: 좌표, [k0 k1 k2 k3], [theta_lower theta_upper] [rad]
    rows = {
        'hip_flexion',      [-2.44,  5.05,  1.51, -21.88], [-0.6981, 1.81]
        'hip_adduction',    [-0.03, 14.94,  0.03, -14.94], [-0.5, 0.5]
        'hip_rotation',     [-0.03, 14.94,  0.03, -14.94], [-0.92, 0.92]
        'knee_angle',       [-6.09, 33.94, 11.03, -11.33], [-2.4, 0.13]
        'ankle_angle',      [-2.03, 38.11,  0.18, -12.12], [-0.74, 0.52]
        'lumbar_extension', [-0.35, 30.72,  0.25, -20.36], [-0.5235987755982988, 0.17]
        'lumbar_bending',   [-0.25, 20.36,  0.25, -20.36], [-0.3490658503988659, 0.3490658503988659]
        'lumbar_rotation',  [-0.25, 20.36,  0.25, -20.36], [-0.3490658503988659, 0.3490658503988659]};
    passive = struct('force', {}, 'coordinate', {}, 'k', {}, 'theta', {});
    for r = 1:size(rows, 1)
        if startsWith(rows{r, 1}, 'lumbar'), coords = rows(r, 1); else, coords = strcat(rows{r, 1}, {'_r', '_l'}); end
        for c = 1:numel(coords)
            passive(end+1) = struct('force', ['passive_' coords{c}], 'coordinate', coords{c}, ...
                'k', rows{r, 2}, 'theta', rows{r, 3}); %#ok<AGROW>
        end
    end
    S.passive = passive;
    S.passiveDamping = 0.1;   % [N*m*s/rad]

    % Joint acceleration scale: script/compute_predictsim_accel_scales.py (7649cbb, 이후 삭제)가 bounds.py
    % getBoundsAcceleration과 utilities.getIK (6 Hz 4차 zero-lag Butterworth)를 reference IK
    % OpenSimModel/templates/IK/IK_average_walking_HGC_mtp.mot에 적용한 값. 좌우는 같은 bound,
    % scale = max(|ub|, |lb|) (ub/lb는 범위의 3배씩 넓힌 값). 회전 [rad/s^2], 이동 [m/s^2].
    S.accelerationScales = {
        'pelvis_tilt',      19.7868408
        'pelvis_list',      92.03227046
        'pelvis_rotation',  61.54918679
        'pelvis_tx',        61.36548397
        'pelvis_ty',        16.87170409
        'pelvis_tz',        5.911816145
        'hip_flexion',      201.4449559
        'hip_adduction',    145.5474018
        'hip_rotation',     136.8680949
        'knee_angle',       441.7817577
        'ankle_angle',      430.3429064
        'lumbar_extension', 52.8353837
        'lumbar_bending',   109.7449547
        'lumbar_rotation',  38.74914035};

    % 근육 파라미터: predictsim_mtp muscleData.py의 specificTension [MPa]과 slowTwitchRatio를 같은
    % 이름 (좌우 접미사 제외)으로 대응시킨다. gait2354 근육 54개 (다리 24개 x 2, 몸통 ercspn/intobl/
    % extobl x 2)가 모두 원본 gait2392 이름에 있어 기본값을 쓰는 근육은 없다. gait2354는 근육을
    % 묶은 모델이므로 vas_int는 vasti 전체, med_gas는 gastrocnemius 전체, bifemlh 등도 묶인 근육을
    % 대표하며 원본의 같은 이름 근육 값을 그대로 쓴다. 근육 질량은 gait2354의 Fmax, lopt로 계산한다.
    S.muscleParameters = {
        'glut_med1', 0.74455, 0.55
        'glut_med2', 0.75395, 0.55
        'glut_med3', 0.75057, 0.55
        'bifemlh',   0.62222, 0.5425
        'bifemsh',   1.00500, 0.529
        'sar',       0.74286, 0.50
        'add_mag2',  0.55323, 0.552
        'tfl',       0.75161, 0.50
        'pect',      0.76000, 0.50
        'grac',      0.73636, 0.50
        'glut_max1', 0.75395, 0.55
        'glut_max2', 0.74455, 0.55
        'glut_max3', 0.74595, 0.55
        'iliacus',   1.2477,  0.50
        'psoas',     1.5041,  0.50
        'quad_fem',  0.74706, 0.50
        'gem',       0.74545, 0.50
        'peri',      0.75254, 0.50
        'rect_fem',  0.74936, 0.3865
        'vas_int',   0.55263, 0.543
        'med_gas',   0.69865, 0.566
        'soleus',    0.62703, 0.803
        'tib_post',  0.62520, 0.60
        'tib_ant',   0.75417, 0.70
        'ercspn',    0.25,    0.60
        'intobl',    0.25,    0.56
        'extobl',    0.25,    0.58};
    S.muscleDensity = 1059.7;      % [kg/m^3]
    S.smoothingConstant = 10;
    S.basalCoefficient = 1.2;      % 보고용 CoT의 basal [W/kg], exponent 1
    S.basalExponent = 1;
    S.definition = ['gait_objective: (1/d_pelvis) int [w_met sum Edot^2/(N mass) + w_act mean a^2 + ', ...
        'w_acc mean (qdd/s)^2 + w_pass mean tau_pass^2] dt; Edot = smooth Bhargava2004 per muscle ', ...
        '(predictsim_mtp, excitation = activation, no basal); 19 coordinates; 13 passive forces'];
end


function w = checkWeights(w)
    S = spec();
    if ~isstruct(w) || ~isscalar(w) || ~isempty(setxor(fieldnames(w), S.weightNames))
        error('moco_WoC_gaitObjective: weight는 필드 %s 를 가진 struct여야 합니다.', ...
            strjoin(S.weightNames, ', '));
    end
    out = struct();
    for k = 1:numel(S.weightNames)
        v = w.(S.weightNames{k});
        if ~isnumeric(v) || ~isscalar(v) || ~isfinite(v) || v < 0
            error('moco_WoC_gaitObjective: weight %s 는 유한한 0 이상 scalar여야 합니다.', S.weightNames{k});
        end
        out.(S.weightNames{k}) = double(v);
    end
    w = out;
end


function info = addTerms(model, profile)
% 처리된 모델에 GaitObjectiveTerms를 추가한다. 근육은 모델의 모든 Muscle, 좌표는 모든 좌표.
    import org.opensim.modeling.*
    S = spec();
    if ~strcmp(profile.name, 'gait2354')
        error('moco_WoC_gaitObjective: 4항 목적함수는 gait2354 profile 전용입니다 (%s).', profile.name);
    end
    model.finalizeConnections();

    % passive force: 모델 ForceSet의 ExpressionBasedCoordinateForce가 정확히 이 13개이고 좌표가 맞아야 한다.
    forces = model.getForceSet();
    inModel = {};
    for k = 0:forces.getSize()-1
        if strcmp(char(forces.get(k).getConcreteClassName()), 'ExpressionBasedCoordinateForce')
            inModel{end+1} = char(forces.get(k).getName()); %#ok<AGROW>
        end
    end
    if ~isempty(setxor(inModel, {S.passive.force}))
        error(['moco_WoC_gaitObjective: 모델의 ExpressionBasedCoordinateForce가 passive force 13개와 ', ...
               '다릅니다 (모델에만 {%s}, 목록에만 {%s}).'], strjoin(setdiff(inModel, {S.passive.force}), ', '), ...
               strjoin(setdiff({S.passive.force}, inModel), ', '));
    end
    passivePaths = cell(1, numel(S.passive));
    for k = 1:numel(S.passive)
        force = forces.get(S.passive(k).force);
        coordinate = char(PropertyHelper.getValueString(force.getPropertyByName('coordinate')));
        if ~strcmp(coordinate, S.passive(k).coordinate) || ...
                ~PropertyHelper.getValueBool(force.getPropertyByName('appliesForce'))
            error('moco_WoC_gaitObjective: %s 의 좌표가 %s 가 아니거나 (%s) 힘을 적용하지 않습니다.', ...
                S.passive(k).force, S.passive(k).coordinate, coordinate);
        end
        passivePaths{k} = char(force.getAbsolutePathString());
    end

    % 근육 (모든 Muscle; 이름의 _r/_l 접미사를 뗀 이름으로 파라미터 대응)
    musclePaths = {};
    tensions = [];
    ratios = [];
    list = model.getComponentsList();
    it = list.begin();
    while ~it.equals(list.end())
        if ~isempty(Muscle.safeDownCast(it.deref()))
            name = char(it.deref().getName());
            row = strcmp(S.muscleParameters(:, 1), regexprep(name, '_[rl]$', ''));
            if ~any(row)
                error('moco_WoC_gaitObjective: 근육 %s 의 원본 파라미터가 없습니다.', name);
            end
            musclePaths{end+1} = char(it.deref().getAbsolutePathString()); %#ok<AGROW>
            tensions(end+1) = S.muscleParameters{row, 2} * 1e6; %#ok<AGROW>   MPa -> Pa
            ratios(end+1) = S.muscleParameters{row, 3}; %#ok<AGROW>
        end
        it.next();
    end
    if numel(musclePaths) ~= profile.numMuscles
        error('moco_WoC_gaitObjective: 근육 %d개가 profile(%d)과 다릅니다.', numel(musclePaths), profile.numMuscles);
    end

    % 좌표 (모든 좌표; 이름 또는 _r/_l을 뗀 이름으로 scale 대응)
    cs = model.getCoordinateSet();
    coordinatePaths = cell(1, cs.getSize());
    scales = zeros(1, cs.getSize());
    for k = 0:cs.getSize()-1
        name = char(cs.get(k).getName());
        row = strcmp(S.accelerationScales(:, 1), name) | ...
              strcmp(S.accelerationScales(:, 1), regexprep(name, '_[rl]$', ''));
        if nnz(row) ~= 1
            error('moco_WoC_gaitObjective: 좌표 %s 의 가속도 scale이 없습니다.', name);
        end
        coordinatePaths{k+1} = char(cs.get(k).getAbsolutePathString());
        scales(k+1) = S.accelerationScales{row, 2};
    end
    if numel(coordinatePaths) ~= profile.numCoordinates
        error('moco_WoC_gaitObjective: 좌표 %d개가 profile(%d)과 다릅니다.', numel(coordinatePaths), ...
            profile.numCoordinates);
    end

    component = Component.safeDownCast(OpenSimObject.newInstanceOfType('GaitObjectiveTerms'));
    component.setName(S.componentPath(2:end));
    appendList(component, 'muscle_paths', musclePaths);
    appendList(component, 'specific_tensions', num2cell(tensions));
    appendList(component, 'slow_twitch_ratios', num2cell(ratios));
    PropertyHelper.setValueDouble(S.muscleDensity, component.updPropertyByName('muscle_density'));
    PropertyHelper.setValueDouble(S.smoothingConstant, component.updPropertyByName('smoothing_constant'));
    appendList(component, 'coordinate_paths', coordinatePaths);
    appendList(component, 'acceleration_scales', num2cell(scales));
    appendList(component, 'passive_force_paths', passivePaths);
    model.addComponent(component);
    model.finalizeConnections();
    info = struct('componentPath', S.componentPath, 'musclePaths', {musclePaths}, ...
        'specificTensions_Pa', tensions, 'slowTwitchRatios', ratios, ...
        'coordinatePaths', {coordinatePaths}, 'accelerationScales', scales, ...
        'passiveForcePaths', {passivePaths});
    fprintf(['Gait objective terms %s: %d muscles (specific tension/slow-twitch ratio by name), ', ...
             '%d coordinates (acceleration scales), %d passive forces\n'], S.componentPath, ...
             numel(musclePaths), numel(coordinatePaths), numel(passivePaths));
end


function appendList(component, property, values)
    import org.opensim.modeling.*
    prop = component.updPropertyByName(property);
    for k = 1:numel(values)
        if ischar(values{k})
            PropertyHelper.appendValueString(values{k}, prop);
        else
            PropertyHelper.appendValueDouble(values{k}, prop);
        end
    end
end


function goal = addGoal(problem, w, profile)
    import org.opensim.modeling.*
    S = spec();
    w = checkWeights(w);
    goal = MocoGoal.safeDownCast(OpenSimObject.newInstanceOfType('MocoGaitObjectiveGoal'));
    goal.setName(S.goalName);
    goal.setWeight(1);
    PropertyHelper.setValueString(S.componentPath, goal.updPropertyByName('terms_path'));
    PropertyHelper.setValueString(profile.pelvisCoordinatePath, goal.updPropertyByName('coordinate_path'));
    for k = 1:numel(S.weightNames)
        PropertyHelper.setValueDouble(w.(S.weightNames{k}), goal.updPropertyByName(S.goalProperties{k}));
    end
    problem.addGoal(goal);
end


function checks = checkGoal(rep, w, profile)
% Moco가 푸는 문제(rep)의 gait_objective: MocoGaitObjectiveGoal, cost, weight 1, 요청 weight,
% terms_path/coordinate_path, stage dependency (w_acc > 0이면 Acceleration).
    import org.opensim.modeling.*
    S = spec();
    w = checkWeights(w);
    goal = rep.getCost(S.goalName);
    values = zeros(1, numel(S.weightNames));
    for k = 1:numel(S.weightNames)
        values(k) = PropertyHelper.getValueDouble(goal.getPropertyByName(S.goalProperties{k}));
    end
    requested = cellfun(@(n) w.(n), S.weightNames);
    termsPath = char(PropertyHelper.getValueString(goal.getPropertyByName('terms_path')));
    coordinatePath = char(PropertyHelper.getValueString(goal.getPropertyByName('coordinate_path')));
    % SimTK::Stage level: Dynamics 7, Acceleration 8 (moco_WoC_loop stageLevel과 같은 규칙)
    stageNames = {'Topology', 'Model', 'Instance', 'Time', 'Position', 'Velocity', 'Dynamics', ...
                  'Acceleration', 'Report'};
    stage = stageNames{stageLevel(goal.getStageDependency())};
    fprintf(['  %s: %s, cost %d, weight %g, weights [met act acc pass] %s (requested %s), ', ...
             'terms %s, displacement of %s, stage %s\n'], S.goalName, char(goal.getConcreteClassName()), ...
             goal.getModeIsCost(), goal.getWeight(), mat2str(values), mat2str(requested), termsPath, ...
             coordinatePath, stage);
    expectedStage = 'Dynamics';
    if w.jointAcceleration > 0, expectedStage = 'Acceleration'; end
    if ~strcmp(char(goal.getConcreteClassName()), 'MocoGaitObjectiveGoal') || ~goal.getModeIsCost() || ...
            goal.getWeight() ~= 1 || ~isequal(values, requested) || ~strcmp(termsPath, S.componentPath) || ...
            ~strcmp(coordinatePath, profile.pelvisCoordinatePath) || ~strcmp(stage, expectedStage)
        error('moco_WoC_gaitObjective: %s 가 요청한 4항 목적함수 정의와 다릅니다.', S.goalName);
    end
    repModel = rep.getModelBase();
    if ~repModel.hasComponent(S.componentPath)
        error('moco_WoC_gaitObjective: Moco 모델에 %s 가 없습니다.', S.componentPath);
    end
    checks = struct('goal', S.goalName, 'weights', values, 'stage', stage);
end


function r = evaluate(study, model, traj, w, profile, label)
% 항별 적분과 weighted cost. analyze는 모든 모델 control이 필요하므로 복사본에 controller
% (PrescribedController AFO)의 control을 더한다 (원래 궤적은 바꾸지 않는다).
% model은 문제에 넘긴 처리된 모델이다 (rep.getModelBase()에는 MocoProblemRep이 넣은
% /control_distributor가 있어 generateControlsFromModelControllers가 거부한다).
    import org.opensim.modeling.*
    if nargin < 6 || isempty(label), label = 'trajectory'; end
    S = spec();
    w = checkWeights(w);
    rep = study.getProblem().createRep();
    copy = MocoTrajectory.createFromStatesControlsTables(rep, traj.exportToStatesTable(), ...
        traj.exportToControlsTable());
    copy.generateControlsFromModelControllers(model);
    outputs = [S.termOutputs, {'muscle_metabolic_rate'}];
    patterns = StdVectorString();
    for k = 1:numel(outputs)
        patterns.add(regexptranslate('escape', [S.componentPath '|' outputs{k}]));
    end
    table = study.analyze(copy, patterns);

    t = traj.getTimeMat();
    q = simpsonWeights(t);
    tx = traj.getStateMat([profile.pelvisCoordinatePath '/value']);
    d = tx(end) - tx(1);
    mass = 0;
    bodies = model.getBodySet();
    for k = 0:bodies.getSize()-1
        mass = mass + bodies.get(k).getMass();
    end
    r = struct('label', label, 'weights', w, 'pelvisDisplacement', d, 'duration', t(end) - t(1), ...
        'mass', mass);
    r.termIntegral = struct();
    r.cost = struct();
    for k = 1:numel(S.weightNames)
        value = columnValues(table, [S.componentPath '|' S.termOutputs{k}]);
        r.termIntegral.(S.weightNames{k}) = q' * value;
        r.cost.(S.weightNames{k}) = w.(S.weightNames{k}) * r.termIntegral.(S.weightNames{k}) / d;
    end
    r.objective = sum(cellfun(@(n) r.cost.(n), S.weightNames));
    r.muscleMetabolicEnergy = q' * columnValues(table, [S.componentPath '|muscle_metabolic_rate']);
    r.basalRate = S.basalCoefficient * mass ^ S.basalExponent;
    r.CoT = (r.muscleMetabolicEnergy + r.basalRate * r.duration) / (mass * d);

    r.table = {'objective_definition', S.definition; 'label', label};
    for k = 1:numel(S.weightNames)
        n = S.weightNames{k};
        r.table = [r.table; {['weight_' n], w.(n); ['term_integral_' n], r.termIntegral.(n); ...
                             ['cost_' n], r.cost.(n)}];
    end
    r.table = [r.table; {'objective', r.objective; 'pelvis_displacement_m', d; 'duration_s', r.duration; ...
        'mass_kg', mass; 'muscle_metabolic_energy_J', r.muscleMetabolicEnergy; ...
        'basal_rate_W', r.basalRate; 'CoT_J_per_kg_m', r.CoT; ...
        'CoT_definition', '(int sum_m Edot_m dt + 1.2*mass*T) / (mass * d_pelvis), basal counted once'}];

    fprintf('Gait objective (%s): d_pelvis %.6g m, T %.6g s, mass %.6g kg\n', label, d, r.duration, mass);
    fprintf('  %-18s %10s %14s %16s\n', 'term', 'weight', 'int term dt', 'w*int/d');
    for k = 1:numel(S.weightNames)
        n = S.weightNames{k};
        fprintf('  %-18s %10.6g %14.6g %16.6g\n', n, w.(n), r.termIntegral.(n), r.cost.(n));
    end
    fprintf('  objective %.8g; reported CoT %.6g J/kg/m (muscle %.6g J + basal %.4g W x %.4g s)\n', ...
        r.objective, r.CoT, r.muscleMetabolicEnergy, r.basalRate, r.duration);
end


function w = simpsonWeights(t)
% moco_WoC_evalGaitMetrics와 같은 규칙: Hermite-Simpson 궤적(2N+1점)은 Simpson, 그 외는 사다리꼴.
    n = numel(t);
    w = zeros(n, 1);
    if mod(n, 2) == 1 && n >= 3
        for k = 1:2:n-2
            h = t(k+2) - t(k);
            w(k:k+2) = w(k:k+2) + h / 6 * [1; 4; 1];
        end
    else
        dt = diff(t(:));
        w(1:end-1) = dt / 2;
        w(2:end) = w(2:end) + dt / 2;
    end
end


function level = stageLevel(stage)
% SimTK::Stage level (Topology = 1, Model = 2, Instance = 3, ...); MATLAB binding에 level 접근자가
% 없어 runtime stage (Model ... Report, Simbody LowestRuntime = Model)를 내려가며 센다
% (moco_WoC_loop과 같다). Topology 이하는 1.
    level = 1;
    while stage.isInRuntimeRange()
        level = level + 1;
        stage = stage.prev();
    end
end


function v = columnValues(table, label)
    col = table.getDependentColumn(label);
    v = zeros(col.size(), 1);
    for i = 0:col.size()-1
        v(i+1) = col.get(i);
    end
end
