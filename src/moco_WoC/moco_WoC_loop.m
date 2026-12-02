function [moco_WoC_Solution, setup] = moco_WoC_loop(controlInitStoPath, guessStoPath, i, resultsDir, modelPath, opts)
% moco_WoC_loop
%
%   AFO reference control(.sto)와 initial guess(.sto)를 받아
%   moco_WoC gait prediction 문제를 세팅하고 solve한 뒤
%   MocoTrajectory를 반환하는 함수.
%
%   모델별 설정은 moco_WoC_modelProfile(modelPath)에서 읽는다.
%     '2D'       : 기존 동작 (groundPelvis, heel/front 접촉력, lumbarAct, 2D bound)
%     'gait2354' : modeAsym만. ground_pelvis, 발당 접촉력 6개, Thelen -> DeGrooteFregly2016
%                  ModelProcessor 변환 (moco_WoC_modelProcessor), 3D 좌표 bound, lumbar 토크
%                  구동기 없음 (mocoLumbarControlBound, weighted propulsion goal은 error).
%
%   입력:
%     controlInitStoPath : AFO reference control .sto 경로
%     guessStoPath       : initial guess trajectory .sto 경로
%     i                  : iteration 번호 (주입 osim 파일명에 사용)
%     resultsDir         : 주입된 osim을 저장할 디렉터리
%     modelPath          : base .osim 경로
%     opts               : (선택) struct
%       .mocoEffort      : effort goal weight (default = 1.0)
%       .mocoFinalTime   : final time goal weight (default = 0.03)
%       .mocoPropulsionWeight : 양의 apGRF impulse 최대화 weight
%                               (default = 0; 0이면 비활성)
%       .mocoPropulsionSmoothing : smooth positive-force 계수 [0.2, 1]
%                                  (default = 0.2)
%       .mocoPropulsionReferenceDuration : impulse 정규화 기준 시간(s)
%       .mocoObjectiveMode : 'weighted' (default) | 'minSpeedStateFixed' | 'maxSpeedStateFixed'
%                            'minSpeedStateFixed'은 평균속도만 최소화하고 effort와
%                            propulsion을 endpoint equality로 고정한다
%                            (플러그인 osimFixedEffortPropulsion 필요).
%                            'maxSpeedStateFixed'은 같은 제약에서 평균속도를 최대화한다.
%                            'minEnergySpeedFixed'은 평균속도를 v_COM = mocoSpeedTarget
%                            (MocoAverageSpeedGoal endpoint constraint)로 고정하고 같은 J
%                            제약에서 E (mocoEnergyMetric)를 cost로 최소화한다.
%       .mocoSpeedTarget : 'minEnergySpeedFixed'의 평균속도 v0 [m/s] (질량중심 변위 / phase 시간)
%       .mocoObjectiveWeights : 'minEnergySpeedFixed' 전용 (gait2354). 주면 E cost 대신 4항 목적함수
%                            MocoGaitObjectiveGoal 'gait_objective' (weight 1)를 최소화한다
%                            (moco_WoC_gaitObjective; struct metabolicRate, activation,
%                            jointAcceleration, passiveTorque). 비어 있으면 기존 E cost (default).
%       .mocoEnergyMetric : min/maxSpeedStateFixed에서 E가 고정하는 에너지 지표
%                            (minEnergySpeedFixed에서는 최소화하는 지표; mocoObjectiveWeights를 주면
%                            최소화하지 않고 요약 지표로만 쓴다)
%                            'effort' (default): (1/d_COM) int sum_c u_c^2 dt [-]
%                            'metabolicCoT': Bhargava2004 total_metabolic_rate의
%                            적분 / (mass * d_COM) [J/kg/m]
%       .mocoEnergyTarget : E0 (단위는 mocoEnergyMetric)
%       .mocoEffortTarget : mocoEnergyTarget이 없을 때 effort 지표의 E0 (이전 이름)
%       .mocoLumbarControlBound : lumbarAct control 범위 [lower, upper] [N*m]
%                            (default = []: 모델의 control 범위를 그대로 쓴다)
%       .mocoPropulsionMetric : min/maxSpeedStateFixed에서 J가 고정하는 지표
%                            'impulse' (default): 한 보행주기 gated Iplus [N*s]
%                            'meanForce': 평균 추진력 Iplus / Tplus [N]
%       .mocoPropulsionTarget : 'minSpeedStateFixed'의 J (단위는 mocoPropulsionMetric, equality 전용)
%       .mocoPropulsionConstraintMode : 'equality' (default, J_actual = mocoPropulsionTarget) |
%                            'range' (lower <= J_actual <= upper, mocoPropulsionBounds)
%                            impulse: propulsion_constraint endpoint bounds [J, J] 또는
%                            [lower, upper]. meanForce: m(t0) bounds [J, J] 또는 [lower, upper].
%       .mocoPropulsionBounds : range 전용 [lower, upper] (equality는 비우거나 [J, J])
%       .mocoPropulsionGateSigma / .mocoPropulsionGateThreshold :
%                            'minSpeedStateFixed' gate g(F) = 1/(1+exp(-(F-F0)/sigma))의
%                            sigma, F0 [N] (default = 1, 5)
%       .mocoSpeedWeight : 'minSpeedStateFixed' 평균속도 cost weight 크기 (default = 1;
%                          'maxSpeedStateFixed'에서는 -mocoSpeedWeight로 쓴다)
%       .mocoMeshIntervals : CasADi mesh interval 수 (default = 300)
%       .mocoConvergenceTolerance : IPOPT convergence tolerance (default = 1e-3)
%       .mocoConstraintTolerance  : IPOPT constraint tolerance (default = 1e-3)
%       .mocoMaxIterations        : IPOPT 최대 반복 수 (default = 1000)
%       .gaitMode        : 'modeSym'  - 반 걸음 풀고 좌우 대칭 복사 (default)
%                          'modeAsym' - 한 걸음 전체를 풀고 주기성만 강제
%       .mocoJointDistanceMin : profile.jointDistancePairs 순서의 좌우 관절 중심 거리 하한 [m]
%                          (gait2354: [knee, ankle]; 거리는 수평면 투영). 비어 있으면 제약 없음
%                          (default). 주면 MocoFrameDistanceConstraint 'joint_center_distance'를
%                          추가하고 path constraint를 mesh 구간 중간점에서도 검사한다.
%       .mocoSkipSolve   : true면 문제와 guess를 만들고 내부 검사까지만 한 뒤 solve하지 않고
%                          moco_WoC_Solution = [] 를 반환한다 (설정 점검·테스트용, default false)
%
%   출력:
%     moco_WoC_Solution : solve 결과 MocoSolution (mocoSkipSolve면 [])
%     setup             : (선택) 점검용 struct. study, problem, solver, guess, model, profile,
%                         min/maxSpeedStateFixed에서는 propulsion (정규화한 J 제약),
%                         propulsionChecks (실제 MocoProblemRep에서 읽은 cost/bound),
%                         2D가 아닌 profile에서는 bounds (적용한 좌표 bound)와
%                         guessBounds (bound 밖의 guess 상태),
%                         mocoJointDistanceMin을 주면 jointDistance (제약 설정과 guess 거리)

    import org.opensim.modeling.*

    weight_effort    = opts.mocoEffort;
    weight_finalTime = opts.mocoFinalTime;
    weight_propulsion = getOpt(opts, 'mocoPropulsionWeight', 0);
    propulsionSmoothing = getOpt(opts, 'mocoPropulsionSmoothing', 0.2);
    propulsionReferenceDuration = getOpt(opts, ...
        'mocoPropulsionReferenceDuration', []);
    objectiveMode = getOpt(opts, 'mocoObjectiveMode', 'weighted');
    if ~ismember(objectiveMode, {'weighted', 'minSpeedStateFixed', 'maxSpeedStateFixed', 'minEnergySpeedFixed'})
        error(['opts.mocoObjectiveMode 는 ''weighted'', ''minSpeedStateFixed'', ', ...
               '''maxSpeedStateFixed'', ''minEnergySpeedFixed'' 중 하나여야 합니다.']);
    end
    % 적분 상태 플러그인과 J 제약을 쓰는 모드: min/maxSpeedStateFixed (E = E0, 평균속도 cost)와
    % minEnergySpeedFixed (v_COM = v0, E cost).
    isSpeedFixed = strcmp(objectiveMode, 'minEnergySpeedFixed');
    useIntegrator = isSpeedFixed || ismember(objectiveMode, {'minSpeedStateFixed', 'maxSpeedStateFixed'});
    propulsionMetric = getOpt(opts, 'mocoPropulsionMetric', 'impulse');
    useMeanForce = useIntegrator && strcmp(propulsionMetric, 'meanForce');
    energyMetric = getOpt(opts, 'mocoEnergyMetric', 'effort');
    if ~ismember(energyMetric, {'effort', 'metabolicCoT'})
        error('opts.mocoEnergyMetric 는 ''effort'' 또는 ''metabolicCoT'' 여야 합니다.');
    end
    % minEnergySpeedFixed의 4항 목적함수 (moco_WoC_gaitObjective). 이때 적분기에는 E 상태가 필요
    % 없으므로 effort 적분 상태만 두고 (integratorEnergyMetric), E는 요약 지표로만 남는다.
    objectiveWeights = getOpt(opts, 'mocoObjectiveWeights', []);
    useGaitObjective = ~isempty(objectiveWeights);
    if useGaitObjective
        if ~isSpeedFixed
            error('moco_WoC_loop: mocoObjectiveWeights 는 minEnergySpeedFixed 전용입니다.');
        end
        objectiveWeights = moco_WoC_gaitObjective('weights', objectiveWeights);
    end
    integratorEnergyMetric = energyMetric;
    if useGaitObjective, integratorEnergyMetric = 'effort'; end
    useCoT = useIntegrator && strcmp(integratorEnergyMetric, 'metabolicCoT');
    energyTarget = getOpt(opts, 'mocoEnergyTarget', []);
    if isempty(energyTarget) && strcmp(energyMetric, 'effort')
        energyTarget = getOpt(opts, 'mocoEffortTarget', []);
    end
    speedTarget = [];
    if isSpeedFixed
        speedTarget = getOpt(opts, 'mocoSpeedTarget', []);
        if ~isscalar(speedTarget) || ~isnumeric(speedTarget) || ~isfinite(speedTarget) || speedTarget <= 0
            error('moco_WoC_loop: minEnergySpeedFixed 의 mocoSpeedTarget이 양의 유한 scalar가 아닙니다.');
        end
        if ~isempty(energyTarget)
            error('moco_WoC_loop: minEnergySpeedFixed 에서는 E가 cost이므로 mocoEnergyTarget을 쓰지 않습니다.');
        end
    end
    metabolicRatePath = '';
    gateSigma = getOpt(opts, 'mocoPropulsionGateSigma', 1.0);
    gateThreshold = getOpt(opts, 'mocoPropulsionGateThreshold', 5.0);
    integratorPath = '/effortPropulsion';
    gaitMode         = opts.gaitMode;
    % modeSym은 반 걸음을 풀므로 한 보행주기 propulsion은 반주기 적분의 2배다.
    impulseScale = 1 + strcmpi(gaitMode, 'modeSym');
    mocoTimeBound    = opts.mocoTimeBound;
    mocoDistBound    = opts.mocoDistBound;
    skipSolve        = getOpt(opts, 'mocoSkipSolve', false);
    % J 제약: equality (default, opts.mocoPropulsionTarget) 또는 range
    % (opts.mocoPropulsionBounds = [lower, upper]). 둘 다 [lower, upper]로 정규화한다.
    propSpec = [];
    if useIntegrator
        propSpec = propulsionSpec(opts, propulsionMetric);
    end
    setup = struct();

    % 모델별 좌표 경로, 접촉력 목록, 근육 변환, bound (2D profile은 기존 값 그대로)
    profile = moco_WoC_modelProfile(modelPath);
    pelvisTxValue = [profile.pelvisCoordinatePath '/value'];
    if any(strcmpi(gaitMode, {'modeSym', 'modeAsym'})) && ~any(strcmpi(gaitMode, profile.supportedGaitModes))
        error('moco_WoC_loop: %s profile은 gaitMode %s 를 지원하지 않습니다 (지원: %s).', ...
            profile.name, gaitMode, strjoin(profile.supportedGaitModes, ', '));
    end
    if ~isempty(getOpt(opts, 'mocoLumbarControlBound', [])) && isempty(profile.lumbarControlPaths)
        error('moco_WoC_loop: %s profile에는 lumbar 토크 구동기가 없어 mocoLumbarControlBound를 쓸 수 없습니다.', ...
            profile.name);
    end
    if weight_propulsion > 0 && ~strcmp(profile.name, '2D')
        % MocoOutputExtremumGoal은 output을 두 개까지만 더하므로 발당 접촉력이 2개인 2D만 된다.
        error(['moco_WoC_loop: weighted propulsion goal (heel/front 접촉력 2개)은 2D profile 전용입니다 ', ...
               '(%s: 발당 접촉력 %d개).'], profile.name, numel(profile.contactPaths.r));
    end

    %--------------------------------------------------------------
    % 1. MocoStudy 및 문제 정의
    %--------------------------------------------------------------
    study = MocoStudy();
    study.setName('moco_WoC');
    problem = study.updProblem();

    %--------------------------------------------------------------
    % 1-2. Prescribed controller 설정 (control.sto → GCVSpline 주입)
    %--------------------------------------------------------------
    half_order     = 1;
    error_variance = 0;
    col_r = 'AFO_r';
    col_l = 'AFO_l';

    baseOsimPath = modelPath;
    [~, modelName, ~] = fileparts(baseOsimPath);

    % STO 읽기
    sto = Storage(controlInitStoPath);
    tArr = ArrayDouble();
    sto.getTimeColumn(tArr);
    N = tArr.getSize();

    labels = sto.getColumnLabels();
    nCol   = labels.getSize();

    idx_r = -1; idx_l = -1;
    for k0 = 0:nCol-1
        nm = char(labels.get(k0));
        if strcmp(nm, col_r), idx_r = k0; end
        if strcmp(nm, col_l), idx_l = k0; end
    end
    if idx_r < 0 || idx_l < 0
        error('control.sto에 %s 또는 %s 컬럼이 없음', col_r, col_l);
    end

    yArr_r = ArrayDouble(); sto.getDataColumn(col_r, yArr_r);
    yArr_l = ArrayDouble(); sto.getDataColumn(col_l, yArr_l);

    x = zeros(1, N); yr = zeros(1, N); yl = zeros(1, N);
    for ii = 0:N-1
        x(ii+1)  = tArr.get(ii);
        yr(ii+1) = yArr_r.get(ii);
        yl(ii+1) = yArr_l.get(ii);
    end

    x_str  = strtrim(sprintf(' %.17g', x));
    yr_str = strtrim(sprintf(' %.17g', yr));
    yl_str = strtrim(sprintf(' %.17g', yl));
    w_str  = strtrim(sprintf(' %.17g', ones(1,N)));
    c_str  = strtrim(sprintf(' %.17g', zeros(1,N)));

    % base osim XML 로드 → GCVSpline 주입
    doc = xmlread(baseOsimPath);

    pcNode = [];
    allPC  = doc.getElementsByTagName('PrescribedController');
    for p = 0:allPC.getLength-1
        n = allPC.item(p);
        a = n.getAttributes().getNamedItem('name');
        if ~isempty(a) && strcmp(char(a.getValue()), 'AFO_controller')
            pcNode = n; break;
        end
    end
    if isempty(pcNode)
        error('osim에서 PrescribedController name="AFO_controller"를 못 찾음');
    end

    fsNode = [];
    kids = pcNode.getChildNodes();
    for kk = 0:kids.getLength-1
        n = kids.item(kk);
        if n.getNodeType() == n.ELEMENT_NODE && strcmp(char(n.getNodeName()), 'FunctionSet')
            a = n.getAttributes().getNamedItem('name');
            if ~isempty(a) && strcmp(char(a.getValue()), 'ControlFunctions')
                fsNode = n; break;
            end
        end
    end
    if isempty(fsNode)
        error('AFO_controller 아래 FunctionSet name="ControlFunctions"를 못 찾음');
    end

    objectsNode = [];
    kids = fsNode.getChildNodes();
    for kk = 0:kids.getLength-1
        n = kids.item(kk);
        if n.getNodeType() == n.ELEMENT_NODE && strcmp(char(n.getNodeName()), 'objects')
            objectsNode = n; break;
        end
    end
    if isempty(objectsNode)
        error('ControlFunctions 아래 <objects>를 못 찾음');
    end

    while objectsNode.hasChildNodes()
        objectsNode.removeChild(objectsNode.getFirstChild());
    end

    g1 = doc.createElement('GCVSpline'); g1.setAttribute('name', col_r);
    e = doc.createElement('half_order');     e.appendChild(doc.createTextNode(num2str(half_order))); g1.appendChild(e);
    e = doc.createElement('error_variance'); e.appendChild(doc.createTextNode(num2str(error_variance))); g1.appendChild(e);
    e = doc.createElement('x');             e.appendChild(doc.createTextNode(x_str));  g1.appendChild(e);
    e = doc.createElement('y');             e.appendChild(doc.createTextNode(yr_str)); g1.appendChild(e);
    e = doc.createElement('weights');       e.appendChild(doc.createTextNode(w_str));  g1.appendChild(e);
    e = doc.createElement('coefficients');  e.appendChild(doc.createTextNode(c_str));  g1.appendChild(e);
    objectsNode.appendChild(g1);

    g2 = doc.createElement('GCVSpline'); g2.setAttribute('name', col_l);
    e = doc.createElement('half_order');     e.appendChild(doc.createTextNode(num2str(half_order))); g2.appendChild(e);
    e = doc.createElement('error_variance'); e.appendChild(doc.createTextNode(num2str(error_variance))); g2.appendChild(e);
    e = doc.createElement('x');             e.appendChild(doc.createTextNode(x_str));  g2.appendChild(e);
    e = doc.createElement('y');             e.appendChild(doc.createTextNode(yl_str)); g2.appendChild(e);
    e = doc.createElement('weights');       e.appendChild(doc.createTextNode(w_str));  g2.appendChild(e);
    e = doc.createElement('coefficients');  e.appendChild(doc.createTextNode(c_str));  g2.appendChild(e);
    objectsNode.appendChild(g2);

    injectedOsimPath = fullfile(resultsDir, sprintf('%s_%d.osim', modelName, i));
    xmlwrite(injectedOsimPath, doc);

    % 근육 모델 변환 (gait2354: Thelen -> DeGrooteFregly2016, 2D: 변환 없음)은 결과 분석과 같은
    % moco_WoC_modelProcessor로 만든다. 주입 osim 파일은 변환 전 모델 그대로 저장된다.
    modelProcessor = moco_WoC_modelProcessor(injectedOsimPath, profile);
    problem.setModelProcessor(modelProcessor);
    model = modelProcessor.process();
    if useIntegrator
        % 적분 상태 component는 Moco 문제의 모델에만 추가한다.
        % 저장되는 injected osim은 플러그인 없이도 읽을 수 있게 유지된다.
        moco_WoC_loadFixedEffortPropulsionPlugin();
        if useCoT
            % 대사 모델도 Moco 문제의 모델에만 추가한다 (모든 실제 근육 등록 검사 포함).
            [~, metabolicsInfo] = moco_WoC_addMetabolics(model);
            metabolicRatePath = metabolicsInfo.outputPath;
        end
        addEffortPropulsionIntegrator(model, integratorPath, ...
            gateSigma, gateThreshold, impulseScale, useMeanForce, metabolicRatePath, profile);
        if useGaitObjective
            % 4항 목적함수의 항 (상태 없음; 모델 파일의 passive torque 13개를 읽는다)
            moco_WoC_gaitObjective('addTerms', model, profile);
        end
        problem.setModelProcessor(ModelProcessor(model));
    end
    modelState = model.initSystem();
    checkProfileOnModel(model, profile, integratorPath);
    if useCoT
        checkMetabolicEnergyRate(model, modelState, integratorPath, metabolicsInfo);
    end

    %--------------------------------------------------------------
    % 2. Goal 설정
    %--------------------------------------------------------------
    numStates  = model.getNumStateVariables();
    stateNames = model.getStateVariableNames();

    if strcmpi(gaitMode, 'modeSym')
        %----------------------------------------------------------
        % modeSym: 좌우 대칭 goal (반 걸음 → createPeriodicTrajectory)
        %   - jointset 좌표, Activation : _r ↔ _l 교차 페어
        %   - pelvis_tx 제외
        %----------------------------------------------------------
        symmetryGoal = MocoPeriodicityGoal('symmetryGoal');
        problem.addGoal(symmetryGoal);

        for i = 0:numStates-1
            currentStateName = char(stateNames.get(i));
            sName = string(currentStateName);
            if startsWith(sName, "/jointset")
                if contains(sName, "_r")
                    symmetryGoal.addStatePair(MocoPeriodicityGoalPair(currentStateName, ...
                        char(regexprep(sName, "_r", "_l"))));
                elseif contains(sName, "_l")
                    symmetryGoal.addStatePair(MocoPeriodicityGoalPair(currentStateName, ...
                        char(regexprep(sName, "_l", "_r"))));
                else
                    if ~contains(sName, "pelvis_tx/value") && ~contains(sName, "/activation")
                        symmetryGoal.addStatePair(MocoPeriodicityGoalPair(currentStateName));
                    end
                end
            end
        end

        for i = 0:numStates-1
            currentStateName = char(stateNames.get(i));
            sName = string(currentStateName);
            if endsWith(sName, "/activation")
                if contains(sName, "_r")
                    symmetryGoal.addStatePair(MocoPeriodicityGoalPair(currentStateName, ...
                        char(regexprep(sName, "_r", "_l"))));
                elseif contains(sName, "_l")
                    symmetryGoal.addStatePair(MocoPeriodicityGoalPair(currentStateName, ...
                        char(regexprep(sName, "_l", "_r"))));
                end
            end
        end

        symmetryGoal.addControlPair(MocoPeriodicityGoalPair('/lumbarAct'));

    elseif strcmpi(gaitMode, 'modeAsym')
        %----------------------------------------------------------
        % modeAsym: 주기성 goal (한 걸음 전체)
        %   - 모든 state에 동일 side 페어 (끝 = 시작)
        %   - pelvis_tx 제외
        %----------------------------------------------------------
        periodicGoal = MocoPeriodicityGoal('periodicGoal');
        problem.addGoal(periodicGoal);

        for i = 0:numStates-1
            currentStateName = char(stateNames.get(i));
            sName = string(currentStateName);
            if strcmp(sName, pelvisTxValue)
                continue;
            end
            % 적분 상태는 0에서 시작해 증가하므로 주기성을 걸지 않는다.
            if startsWith(sName, [integratorPath '/'])
                continue;
            end
            periodicGoal.addStatePair(MocoPeriodicityGoalPair(currentStateName));
        end

        % 상태가 없는 control (2D: lumbarAct, gait2354: 없음 - 모든 control이 근육)
        for k = 1:numel(profile.periodicControlPaths)
            periodicGoal.addControlPair(MocoPeriodicityGoalPair(profile.periodicControlPaths{k}));
        end

    else
        error('moco_WoC_loop: 알 수 없는 gaitMode = ''%s''. modeSym 또는 modeAsym 이어야 합니다.', gaitMode);
    end

    if useIntegrator && isSpeedFixed
        % Minimum energy (minEnergySpeedFixed) at a fixed average speed.
        %
        %   minimize   E  (effort z_E(tf) / d_COM or metabolic CoT
        %                  z_met(tf) / (mass * d_COM) [J/kg/m], mocoEnergyMetric)
        %   subject to v_COM = d_COM / (tf - t0) = mocoSpeedTarget,
        %              the J constraint of propSpec (equality or range)
        %
        % E is the same integral state, output and normalization as the
        % E = E0 constraint of min/maxSpeedStateFixed below, here a
        % MocoFinalOutputGoal cost with weight 1. The speed is the
        % MocoAverageSpeedGoal endpoint constraint v_des - d_COM/(tf - t0) = 0
        % with d_COM = |r_COM(tf) - r_COM(t0)|, the same displacement that
        % normalizes E (modeSym: half stride). No other cost is added.
        %
        % With mocoObjectiveWeights the cost is instead the four-term gait
        % objective (MocoGaitObjectiveGoal gait_objective, weight 1, divided
        % by the pelvis_tx displacement; moco_WoC_gaitObjective) and no E cost
        % is added. The speed and J constraints are the same.
        addStateFixedGoals(problem, integratorPath, integratorEnergyMetric, [], ...
            propSpec, [], useMeanForce, speedTarget, [], useGaitObjective);
        energyText = 'E = effort z_E(tf)/d_COM';
        if useCoT, energyText = 'E = metabolic CoT z_met(tf)/(mass d_COM) [J/kg/m]'; end
        if useGaitObjective
            moco_WoC_gaitObjective('addGoal', problem, objectiveWeights, profile);
            energyText = sprintf(['4-term gait objective / d_pelvis (w_met %g, w_act %g, w_acc %g, ', ...
                'w_pass %g)'], objectiveWeights.metabolicRate, objectiveWeights.activation, ...
                objectiveWeights.jointAcceleration, objectiveWeights.passiveTorque);
        end
        if useMeanForce
            gateText = sprintf('mean propulsive force, gate sigma %.4g N, F0 %.4g N', gateSigma, gateThreshold);
        else
            gateText = sprintf('impulse scale %d, gate sigma %.4g N, F0 %.4g N', ...
                impulseScale, gateSigma, gateThreshold);
        end
        fprintf(['Moco %s: minimize %s (weight 1), v_COM = %.6g m/s (MocoAverageSpeedGoal ', ...
                 'endpoint constraint), %s (%s)\n'], objectiveMode, energyText, speedTarget, ...
                 propSpec.text, gateText);
        setup.propulsion = propSpec;
        setup.speedTarget = speedTarget;
    elseif useIntegrator
        % Minimum (minSpeedStateFixed) or maximum (maxSpeedStateFixed) average
        % speed at fixed effort and propulsion.
        %
        %   minimize   +/- v_avg = (pelvis_tx(tf) - pelvis_tx(t0)) / (tf - t0)
        %   subject to E = mocoEnergyTarget, P = mocoPropulsionTarget
        %
        % Moco minimizes the objective, so maxSpeedStateFixed gives the speed
        % goal the weight -mocoSpeedWeight.
        %
        % E is the effort goal of the weighted mode before its weight. P is
        % the gated propulsive impulse Iplus of MeanPropulsiveForce
        % (meanPropPerVel_goal): each foot's heel + front AP force F is
        % gated by g(F) = 1/(1+exp(-(F-F0)/sigma)) and F*g(F) is summed over
        % the feet. Both integrals are states of the
        % EffortPropulsionIntegrator component (plugin
        % osimFixedEffortPropulsion), zero at t0:
        %   z_E' = sum_{c excluding AFO_r/AFO_l} u_c^2,
        %   z_P' = F_r g(F_r) + F_l g(F_l),
        % and the equalities are MocoFinalOutputGoal endpoint constraints
        %   z_E(tf) / d_COM = E0,   impulseScale * z_P(tf) = J.
        % (MocoControlGoal does not support endpoint constraint mode, and an
        % integral endpoint constraint goal makes the constraint Jacobian
        % about 27 times slower to evaluate.) The effort, final time and
        % propulsion costs are not added, so v_avg is the only cost.
        % modeSym solves a half stride whose right and left halves together
        % form one foot's full cycle, so the full stride P is twice the
        % half-stride integral. E (per COM displacement) and v_avg are equal
        % for the half and full stride.
        %
        % mocoPropulsionMetric = 'meanForce' fixes the mean propulsive force
        % m = Iplus / Tplus (Tplus = integral of g(F_r) + g(F_l)) instead of P,
        % as in MeanPropulsiveForce (meanPropPerVel_goal): the component's
        % constant state m and residual state r' = sum g(F) (F - m) with
        % r(t0) = r(tf) = 0 give Iplus = m * Tplus, and m(t0) = J. m is the
        % same for the half and full stride.
        %
        % mocoEnergyMetric = 'metabolicCoT' fixes the metabolic cost of
        % transport instead of E (still an endpoint equality, not a cost):
        % the model also gets the Bhargava2004SmoothedMuscleMetabolics of
        % moco_WoC_addMetabolics (every Muscle component registered), its
        % total_metabolic_rate P_met [W, basal included] drives the
        % component's state z_met' = P_met, z_met(t0) = 0, and
        %   z_met(tf) / (mass * d_COM) = E0  [J/kg/m]
        % is a MocoFinalOutputGoal endpoint constraint (divide_by_mass,
        % divide_by_displacement). modeSym uses the half-stride energy and
        % the half-stride COM displacement (impulseScale does not apply).
        speedWeight = getOpt(opts, 'mocoSpeedWeight', 1.0);
        if strcmp(objectiveMode, 'maxSpeedStateFixed')
            speedWeight = -speedWeight;
        end
        addStateFixedGoals(problem, integratorPath, energyMetric, energyTarget, ...
            propSpec, speedWeight, useMeanForce, [], profile.pelvisCoordinatePath);
        energyText = sprintf('E0=%.6g (effort)', energyTarget);
        if useCoT, energyText = sprintf('E0=%.6g J/kg/m (metabolic CoT)', energyTarget); end
        if useMeanForce
            fprintf(['Moco %s: speed goal weight=%.4g, %s, %s ', ...
                     '(mean propulsive force, gate sigma %.4g N, F0 %.4g N)\n'], objectiveMode, ...
                     speedWeight, energyText, propSpec.text, gateSigma, gateThreshold);
        else
            fprintf(['Moco %s: speed goal weight=%.4g, %s, %s ', ...
                     '(impulse scale %d, gate sigma %.4g N, F0 %.4g N)\n'], objectiveMode, ...
                     speedWeight, energyText, propSpec.text, impulseScale, gateSigma, gateThreshold);
        end
        setup.propulsion = propSpec;
    else
        % Effort goal (공통)
        effortGoal = MocoControlGoal('effort', weight_effort);
        effortGoal.setExponent(2); % 2로 사용
        effortGoal.setDivideByDisplacement(true);
        effortGoal.setWeightForControlPattern('(^|.*/)AFO_[rl]$', 0);
        problem.addGoal(effortGoal);

        % Final time goal (공통)
        finalTimeGoal = MocoFinalTimeGoal('final_time', weight_finalTime);
        finalTimeGoal.setDivideByDisplacement(true);
        problem.addGoal(finalTimeGoal);
    end

    % Positive anteroposterior GRF impulse goal (optional).
    %
    % The generated GRF columns are the sum of each foot's heel/front
    % sphere-force x-components. MocoOutputExtremumGoal with the 'maximum'
    % mode provides a smooth approximation of max(F_AP, 0). The negative
    % goal weight rewards propulsion because Moco minimizes the objective.
    % Do not divide by the optimized phase duration: this goal must remain
    % proportional to the physical positive impulse (N*s), not mean force.
    % (WoC_moco_main keeps the weight 0 in the min/maxSpeedStateFixed modes.)
    if weight_propulsion > 0
        bodyWeight = model.getTotalMass(modelState) * 9.80665;
        if isempty(propulsionReferenceDuration)
            propulsionReferenceDuration = mean(mocoTimeBound);
            if strcmpi(gaitMode, 'modeAsym')
                propulsionReferenceDuration = 2 * propulsionReferenceDuration;
            end
        end

        if ~isscalar(propulsionReferenceDuration) || ...
                ~isfinite(propulsionReferenceDuration) || ...
                propulsionReferenceDuration <= 0
            error(['moco_WoC_loop: propulsion reference duration must be ', ...
                   'a positive finite scalar.']);
        end

        % Dividing by BW * fixed reference duration makes the user-facing
        % weight dimensionless while preserving the impulse objective.
        weightPerSide = -weight_propulsion / ...
            (2 * bodyWeight * propulsionReferenceDuration);
        addPropulsionGoal(problem, 'r', weightPerSide, propulsionSmoothing);
        addPropulsionGoal(problem, 'l', weightPerSide, propulsionSmoothing);
        % 설정값 로그는 WoC_moco_main 파라미터 블록에서 출력한다.
    end

    %--------------------------------------------------------------
    % 3. Bounds 설정
    %--------------------------------------------------------------
    if strcmpi(gaitMode, 'modeSym')
        % 반 걸음 bounds
        problem.setTimeBounds(0, mocoTimeBound);
        problem.setStateInfo(pelvisTxValue, [0, 10], 0.0, mocoDistBound);

    elseif strcmpi(gaitMode, 'modeAsym')
        % 한 걸음 bounds (modeSym 대비 시간 및 이동 거리 ~2배)
        problem.setTimeBounds(0, mocoTimeBound*2);
        problem.setStateInfo(pelvisTxValue, [0, 20], 0.0, mocoDistBound*2);
    end

    if ~strcmp(profile.name, '2D')
        % 실제 모델 좌표의 bound (moco_WoC_modelProfile). 근육 activation/excitation은
        % 모델 control 범위, AFO는 PrescribedController가 정하므로 optimization 변수가 아니다.
        setup.bounds = applyProfileBounds(problem, model, profile);
    else
        % 나머지 bounds (2D)
        % problem.setStateInfo('/jointset/groundPelvis/pelvis_tilt/value', [-20*pi/180, -10*pi/180]);
        % problem.setStateInfo('/jointset/groundPelvis/pelvis_ty/value',   [0.75, 1.25]);
        % problem.setStateInfo('/jointset/hip_l/hip_flexion_l/value',      [-10*pi/180, 60*pi/180]);
        % problem.setStateInfo('/jointset/hip_r/hip_flexion_r/value',      [-10*pi/180, 60*pi/180]);
        % problem.setStateInfo('/jointset/knee_l/knee_angle_l/value',      [-50*pi/180, 0]);
        % problem.setStateInfo('/jointset/knee_r/knee_angle_r/value',      [-50*pi/180, 0]);
        % problem.setStateInfo('/jointset/ankle_l/ankle_angle_l/value',    [-15*pi/180, 25*pi/180]);
        % problem.setStateInfo('/jointset/ankle_r/ankle_angle_r/value',    [-15*pi/180, 25*pi/180]);
        % problem.setStateInfo('/jointset/lumbar/lumbar/value',            [0, 20*pi/180]);

        problem.setStateInfo('/jointset/groundPelvis/pelvis_tilt/value', [-20*pi/180, 10*pi/180]);
        problem.setStateInfo('/jointset/groundPelvis/pelvis_ty/value',   [0.75, 1.25]);
        problem.setStateInfo('/jointset/hip_l/hip_flexion_l/value',      [-35*pi/180, 75*pi/180]);
        problem.setStateInfo('/jointset/hip_r/hip_flexion_r/value',      [-35*pi/180, 75*pi/180]);
        problem.setStateInfo('/jointset/knee_l/knee_angle_l/value',      [-90*pi/180, 10*pi/180]);
        problem.setStateInfo('/jointset/knee_r/knee_angle_r/value',      [-90*pi/180, 10*pi/180]);
        problem.setStateInfo('/jointset/ankle_l/ankle_angle_l/value',    [-40*pi/180, 30*pi/180]);
        problem.setStateInfo('/jointset/ankle_r/ankle_angle_r/value',    [-40*pi/180, 30*pi/180]);
        problem.setStateInfo('/jointset/lumbar/lumbar/value',            [-20*pi/180, 20*pi/180]);
        lumbarControlBound = getOpt(opts, 'mocoLumbarControlBound', []);
        if ~isempty(lumbarControlBound)
            problem.setControlInfo('/lumbarAct', lumbarControlBound);
        end
    end

    % 3-2. 좌우 관절 중심 거리 하한 (opts.mocoJointDistanceMin을 줄 때만, profile 쌍 순서)
    jointDistanceMin = moco_WoC_jointDistance('check', profile, getOpt(opts, 'mocoJointDistanceMin', []));
    if ~isempty(jointDistanceMin)
        setup.jointDistance = addJointDistanceConstraint(problem, model, profile, jointDistanceMin);
    end
    %--------------------------------------------------------------
    % 4. Solver 설정
    %--------------------------------------------------------------
    solver = study.initCasADiSolver();
    solver.set_num_mesh_intervals(getOpt(opts, 'mocoMeshIntervals', 300));
    solver.set_verbosity(2);
    solver.set_optim_solver('ipopt');
    solver.set_optim_convergence_tolerance(getOpt(opts, 'mocoConvergenceTolerance', 1e-3));
    solver.set_optim_constraint_tolerance(getOpt(opts, 'mocoConstraintTolerance', 1e-3));
    solver.set_optim_max_iterations(getOpt(opts, 'mocoMaxIterations', 1000));
    if ~isempty(jointDistanceMin)
        % path constraint는 기본적으로 mesh 점에서만 검사한다. 스윙 다리는 한 구간에 수 cm
        % 움직이므로 Hermite-Simpson 구간 중간점에서도 검사한다.
        solver.set_enforce_path_constraint_mesh_interior_points(true);
    end

    guessTraj = MocoTrajectory(guessStoPath);
    meanForceSpec = [];
    if useMeanForce, meanForceSpec = propSpec; end
    [guessTraj, guessMetrics] = matchIntegratorGuess(guessTraj, model, problem, integratorPath, ...
        useIntegrator, injectedOsimPath, guessStoPath, meanForceSpec, useCoT);
    solver.setGuess(guessTraj);
    if useMeanForce
        setup.propulsion.guessMeanForce = guessMetrics.guess_mean_force;
        setup.propulsion.initialMeanForce = guessMetrics.initial_mean_force;
    end

    %--------------------------------------------------------------
    % 5. 문제 풀기
    %--------------------------------------------------------------
    if useIntegrator
        setup.propulsionChecks = checkStateFixedGoals(problem, integratorPath, propSpec, ...
            useMeanForce, integratorEnergyMetric, energyTarget, metabolicRatePath, speedTarget, ...
            objectiveWeights, profile);
        checkConstraintOutputsOnGuess(study, problem, model, guessTraj, integratorPath, ...
            integratorEnergyMetric, useMeanForce, impulseScale, guessMetrics, metabolicRatePath);
    end
    setup.objectiveWeights = objectiveWeights;
    if useGaitObjective
        % 항별 값을 guess에서 계산해 보여 준다 (weights, 적분, cost, pelvis 변위, CoT).
        setup.objectiveGuess = moco_WoC_gaitObjective('evaluate', study, model, guessTraj, ...
            objectiveWeights, profile, 'guess');
    end
    if ~strcmp(profile.name, '2D')
        setup.guessBounds = reportGuessBounds(problem, guessTraj);
    end
    if ~isempty(jointDistanceMin)
        setup.jointDistance.guess = reportGuessJointDistance(model, guessTraj, profile, jointDistanceMin);
    end
    setup.profile = profile;
    setup.study = study;
    setup.problem = problem;
    setup.solver = solver;
    setup.guess = guessTraj;
    setup.guessMetrics = guessMetrics;
    setup.model = model;
    setup.injectedOsimPath = injectedOsimPath;
    if skipSolve
        moco_WoC_Solution = [];
        return;
    end
    moco_WoC_Solution = study.solve();

end


function addPropulsionGoal(problem, side, weight, smoothing)
% Add one foot's positive AP-GRF impulse reward.
% SpatialVec index 3 is the translational x component (force-x).
    import org.opensim.modeling.*

    goal = MocoOutputExtremumGoal(['propulsion_' side], weight);
    goal.setOutputPath(['/contactHeel_' side '|sphere_force']);
    goal.setSecondOutputPath(['/contactFront_' side '|sphere_force']);
    goal.setOperation('addition');
    goal.setOutputIndex(3);
    goal.setExtremumType('maximum');
    goal.setSmoothingFactor(smoothing);
    goal.setExponent(1);
    goal.setDivideByDisplacement(false);
    goal.setDivideByDuration(false);
    problem.addGoal(goal);
end


function addEffortPropulsionIntegrator(model, componentPath, gateSigma, ...
        gateThreshold, impulseScale, includeMeanForce, metabolicRatePath, profile)
% Add the plugin component that integrates the effort rate and the gated
% propulsive impulse rate of each foot (sum of the sphere_force x-components
% of all the foot's contact forces in profile.contactPaths, e.g. heel/front
% in 2D or the six spheres of gait2354, then gated per foot as in
% MeanPropulsiveForce), plus the
% mean propulsive force states when includeMeanForce is true and the
% metabolic energy state (input connected to metabolicRatePath, e.g.
% /metabolics|total_metabolic_rate) when metabolicRatePath is not empty.
    import org.opensim.modeling.*

    component = Component.safeDownCast( ...
        OpenSimObject.newInstanceOfType('EffortPropulsionIntegrator'));
    component.setName(componentPath(2:end));
    PropertyHelper.setValueDouble(gateSigma, component.updPropertyByName('gate_sigma'));
    PropertyHelper.setValueDouble(gateThreshold, ...
        component.updPropertyByName('gate_threshold'));
    PropertyHelper.setValueDouble(impulseScale, ...
        component.updPropertyByName('impulse_scale'));
    PropertyHelper.setValueBool(includeMeanForce, ...
        component.updPropertyByName('include_mean_force'));
    PropertyHelper.setValueBool(~isempty(metabolicRatePath), ...
        component.updPropertyByName('include_metabolic_energy'));
    if ~isempty(metabolicRatePath)
        component.updInput('metabolic_rate').setConnecteePath(metabolicRatePath);
    end
    sides = {profile.contactPaths.r, 'right_contact_forces'; ...
             profile.contactPaths.l, 'left_contact_forces'};
    for k = 1:size(sides, 1)
        input = component.updInput(sides{k, 2});
        for c = 1:numel(sides{k, 1})
            input.appendConnecteePath([sides{k, 1}{c} '|sphere_force']);
        end
    end
    model.addComponent(component);
    model.finalizeConnections();
end


function addStateFixedGoals(problem, componentPath, energyMetric, energyTarget, ...
        propSpec, speedWeight, useMeanForce, speedTarget, coordinatePath, skipEnergyCost)
% Add the v_avg cost (weight speedWeight, negative to maximize), the energy
% endpoint equality constraint (E = effort or metabolic CoT, energyMetric)
% and the propulsion constraint of propSpec (propulsionSpec):
%   impulse   : MocoFinalOutputGoal propulsion_constraint on
%               scaled_propulsive_impulse with endpoint bounds
%               equality [J, J] (MocoBounds(J), as before) or range
%               [lower, upper] (MocoBounds(lower, upper));
%   meanForce : initial bounds of the constant state m: equality m(t0) = J,
%               range lower <= m(t0) <= upper (m' = 0, r(t0) = r(tf) = 0).
% With speedTarget (minEnergySpeedFixed; energyTarget and speedWeight unused)
% the speed and energy swap roles: the MocoAverageSpeedGoal
% average_speed_constraint v_des - d_COM/(tf - t0) = 0 (v_des = speedTarget)
% replaces the v_avg cost, and the energy output becomes a MocoFinalOutputGoal
% cost (weight 1, same output and normalization) instead of E = E0.
% With skipEnergyCost (speedTarget only) no energy goal is added: the caller
% adds the four-term gait objective cost instead (moco_WoC_gaitObjective).
% No penalty, center-tracking or slack cost is added.
    import org.opensim.modeling.*
    isSpeedFixed = nargin >= 8 && ~isempty(speedTarget);
    skipEnergyCost = nargin >= 10 && skipEnergyCost;
    if skipEnergyCost && ~isSpeedFixed
        error('addStateFixedGoals: skipEnergyCost 는 speedTarget과 함께만 씁니다.');
    end

    if isSpeedFixed
        speedGoal = MocoAverageSpeedGoal('average_speed_constraint');
        speedGoal.set_desired_average_speed(speedTarget);
        speedGoal.setMode('endpoint_constraint');
        speedGoal.setEndpointConstraintBounds(equalityBounds(0));
        problem.addGoal(speedGoal);
        energyGoal = [];
        if ~skipEnergyCost
            energyGoal = MocoFinalOutputGoal(energyCostName(energyMetric), 1);
        end
    else
        speedGoal = MocoGoal.safeDownCast( ...
            OpenSimObject.newInstanceOfType('MocoCoordinateAverageSpeedGoal'));
        speedGoal.setName('average_speed');
        speedGoal.setWeight(speedWeight);
        PropertyHelper.setValueString(coordinatePath, ...
            speedGoal.updPropertyByName('coordinate_path'));
        problem.addGoal(speedGoal);
        energyGoal = MocoFinalOutputGoal(energyConstraintName(energyMetric));
    end
    if strcmp(energyMetric, 'metabolicCoT')
        % CoT = z_met(tf) / (mass * d_COM) [J/kg/m] (MocoGoal mass and COM
        % displacement of the solved phase; no g, no duration).
        problem.setStateInfo([componentPath '/metabolic_energy'], [-Inf, Inf], 0);
    end
    if ~isempty(energyGoal)
        if strcmp(energyMetric, 'metabolicCoT')
            energyGoal.setOutputPath([componentPath '|metabolic_energy']);
            energyGoal.setDivideByMass(true);
        else
            % E = z_E(tf) / d_COM: same displacement normalization as the effort goal.
            energyGoal.setOutputPath([componentPath '|effort_integral']);
        end
        energyGoal.setDivideByDisplacement(true);
        if isSpeedFixed
            energyGoal.setMode('cost');
        else
            energyGoal.setMode('endpoint_constraint');
            energyGoal.setEndpointConstraintBounds(equalityBounds(energyTarget));
        end
        problem.addGoal(energyGoal);
    end

    if useMeanForce
        % Mean propulsive force: r(t0) = r(tf) = 0 gives Iplus = m * Tplus,
        % and m(t0) = J (equality) or lower <= m(t0) <= upper (range); m' = 0
        % carries it over the phase, so the range bounds the mean
        % propulsive force itself and the optimizer chooses m inside it.
        % Only the initial value of m is bounded so that no defect
        % constraint row has fixed variables only.
        if propSpec.isRange
            mInitial = [propSpec.lower, propSpec.upper];
        else
            mInitial = propSpec.target;
        end
        problem.setStateInfo([componentPath '/mean_propulsive_force'], ...
            [-Inf, Inf], mInitial);
        problem.setStateInfo([componentPath '/mean_force_residual'], ...
            [-Inf, Inf], 0, 0);
    else
        % P_gate = impulse_scale * z_P(tf) [N*s, one stride]; impulse_scale (2
        % for modeSym) is applied once, inside scaled_propulsive_impulse.
        propulsionGoal = MocoFinalOutputGoal('propulsion_constraint');
        propulsionGoal.setOutputPath([componentPath '|scaled_propulsive_impulse']);
        propulsionGoal.setMode('endpoint_constraint');
        propulsionGoal.setEndpointConstraintBounds(propulsionBounds(propSpec));
        problem.addGoal(propulsionGoal);
    end

    % Both integrals start at 0 (z_P is only reported when useMeanForce, and
    % z_E only when the energy metric is the metabolic CoT). Their final
    % values are free: no periodicity on the accumulated integrals.
    problem.setStateInfo([componentPath '/effort_integral'], [-Inf, Inf], 0);
    problem.setStateInfo([componentPath '/propulsive_impulse'], [-Inf, Inf], 0);
end


function name = energyConstraintName(energyMetric)
    if strcmp(energyMetric, 'metabolicCoT')
        name = 'metabolic_cot_constraint';
    else
        name = 'effort_constraint';
    end
end


function name = energyCostName(energyMetric)
% minEnergySpeedFixed의 E cost 이름 (요약은 header의 objective_<이름>으로 읽는다).
    if strcmp(energyMetric, 'metabolicCoT')
        name = 'metabolic_cot_cost';
    else
        name = 'effort_cost';
    end
end


function bounds = equalityBounds(value)
    import org.opensim.modeling.*
    bounds = StdVectorMocoBounds();
    bounds.add(MocoBounds(value));
end


function bounds = propulsionBounds(propSpec)
% Endpoint constraint bounds of propulsion_constraint: equality MocoBounds(J)
% (unchanged), range MocoBounds(lower, upper).
    import org.opensim.modeling.*
    if propSpec.isRange
        bounds = StdVectorMocoBounds();
        bounds.add(MocoBounds(propSpec.lower, propSpec.upper));
    else
        bounds = equalityBounds(propSpec.target);
    end
end


function spec = propulsionSpec(opts, propulsionMetric)
% Normalize the propulsion constraint options (also for direct callers of
% moco_WoC_loop): equality (default) uses opts.mocoPropulsionTarget, range
% uses opts.mocoPropulsionBounds = [lower, upper] with 0 <= lower < upper.
    mode = char(getOpt(opts, 'mocoPropulsionConstraintMode', 'equality'));
    unit = 'N*s';
    if strcmp(propulsionMetric, 'meanForce'), unit = 'N'; end
    target = getOpt(opts, 'mocoPropulsionTarget', []);
    switch mode
        case 'equality'
            if ~isscalar(target) || ~isnumeric(target) || ~isfinite(target) || target <= 0
                error('moco_WoC_loop: equality 모드의 mocoPropulsionTarget이 양의 유한 scalar가 아닙니다.');
            end
            b = getOpt(opts, 'mocoPropulsionBounds', []);
            if ~isempty(b) && ~isequal(double(b(:)'), [target, target])
                error('moco_WoC_loop: equality 모드인데 mocoPropulsionBounds(%s)가 [J, J]가 아닙니다.', mat2str(b));
            end
            spec = struct('mode', mode, 'isRange', false, 'target', target, ...
                'lower', target, 'upper', target);
            spec.text = sprintf('J = %.6g %s (equality)', target, unit);
        case 'range'
            if ~isempty(target)
                error('moco_WoC_loop: range 모드에서는 mocoPropulsionTarget을 쓰지 않습니다.');
            end
            b = getOpt(opts, 'mocoPropulsionBounds', []);
            if ~isnumeric(b) || numel(b) ~= 2 || any(~isfinite(b)) || b(1) < 0 || b(1) >= b(2)
                error('moco_WoC_loop: range 모드의 mocoPropulsionBounds가 [lower, upper] (0 <= lower < upper)가 아닙니다: %s', ...
                    mat2str(b));
            end
            spec = struct('mode', mode, 'isRange', true, 'target', NaN, ...
                'lower', double(b(1)), 'upper', double(b(2)));
            spec.text = sprintf('%.6g <= J <= %.6g %s (range)', spec.lower, spec.upper, unit);
        otherwise
            error('moco_WoC_loop: mocoPropulsionConstraintMode 는 ''equality'' 또는 ''range'' 입니다 (입력: %s).', mode);
    end
    spec.metric = propulsionMetric;
    spec.unit = unit;
end


function [guessTraj, m] = matchIntegratorGuess(guessTraj, model, problem, ...
        componentPath, useIntegrator, modelPath, guessPath, meanForceSpec, useCoT)
% Make the guess match the integral states of the problem. Integral states
% already in the guess (from a min/maxSpeedStateFixed solution with either
% energy metric, including the earlier softplus version) are dropped; when
% the mode is used, the states the problem has are rebuilt as running
% integrals along the guess itself. With a mean force spec (not empty), m
% is J (equality) or, for a range, the guess's own mean force projected
% onto [lower, upper] (an initial guess only, not a fixed value), and r is
% the running integral of sum g(F) (F - m): the guess then satisfies the
% dynamics of m and r, and r(tf) = Iplus - m * Tplus of the guess is the
% only violated bound. With useCoT, z_met is the
% running integral of the guess's own metabolic rate (moco_WoC_evalGaitMetrics,
% same metabolics as the problem). m returns the guess metrics ([] when the
% integrator is not used).
    import org.opensim.modeling.*
    m = [];

    statesTable = guessTraj.exportToStatesTable();
    labels = statesTable.getColumnLabels();
    oldStates = {};
    for k = 0:labels.size()-1
        if startsWith(char(labels.get(k)), [componentPath '/'])
            oldStates{end+1} = char(labels.get(k)); %#ok<AGROW>
        end
    end
    if ~useIntegrator && isempty(oldStates)
        return;
    end
    for k = 1:numel(oldStates)
        statesTable.removeColumn(oldStates{k});
    end

    if useIntegrator
        component = model.getComponent(componentPath);
        m = moco_WoC_evalGaitMetrics(modelPath, guessPath, 1, ...
            PropertyHelper.getValueDouble(component.getPropertyByName('gate_sigma')), ...
            PropertyHelper.getValueDouble(component.getPropertyByName('gate_threshold')), ...
            struct('metabolics', useCoT));
        statePaths = {[componentPath '/effort_integral'], [componentPath '/propulsive_impulse']};
        values = [cumtrapz(m.time, m.effort_rate), ...
                  cumtrapz(m.time, m.gate_impulse_rate)];
        m.guess_mean_force = trapz(m.time, m.gate_impulse_rate) / trapz(m.time, m.gate_time_rate);
        m.initial_mean_force = NaN;
        if ~isempty(meanForceSpec)
            if meanForceSpec.isRange
                % guess 자신의 평균 추진력을 구간에 projection한 시작값 (고정값 아님)
                mInit = min(max(m.guess_mean_force, meanForceSpec.lower), meanForceSpec.upper);
            else
                mInit = meanForceSpec.target;
            end
            m.initial_mean_force = mInit;
            statePaths = [statePaths, {[componentPath '/mean_propulsive_force'], ...
                                       [componentPath '/mean_force_residual']}];
            values = [values, repmat(mInit, numel(m.time), 1), ...
                      cumtrapz(m.time, m.gate_impulse_rate - mInit * m.gate_time_rate)];
            fprintf(['Mean force guess (%s): m = %.6g N, r(tf) = Iplus - m*Tplus = %.4g N*s ', ...
                     '(guess mean force %.6g N)\n'], meanForceSpec.text, mInit, values(end, end), ...
                     m.guess_mean_force);
        end
        if useCoT
            statePaths = [statePaths, {[componentPath '/metabolic_energy']}];
            values = [values, cumtrapz(m.time, m.metabolic_rate)];
            fprintf(['Metabolic guess: z_met(tf) = %.6g J, mass %.6g kg, d_COM %.6g m, ', ...
                     'CoT = %.6g J/kg/m (Simpson %.6g)\n'], values(end, end), m.mass_kg, ...
                     m.com_displacement, m.CoT_trapz, m.CoT_simpson);
        end

        % Moco 4.5 maps guess states to the problem by position, so the
        % guess columns must be the model's states in system order. In 2D the
        % component's states come last and are appended. When they come
        % earlier (gait2354: the component follows the root contact forces,
        % before the ForceSet muscle activations), the guess columns after
        % the first integral state are taken off and appended again together
        % with the integral states in system order.
        systemOrder = opensimSimulation.createStateVariableNamesInSystemOrder(model);
        systemNames = cell(systemOrder.size(), 1);
        for k = 0:systemOrder.size()-1
            systemNames{k+1} = char(systemOrder.get(k));
        end
        checkGuessOrder(statesTable, guessTraj, model, systemNames, componentPath, guessPath);
        position = cellfun(@(p) find(strcmp(systemNames, p)), statePaths);
        tail = systemNames(min(position):end);
        guessTail = tail(~ismember(tail, statePaths));
        tailValues = cell(numel(guessTail), 1);
        for k = 1:numel(guessTail)
            tailValues{k} = columnValues(statesTable, guessTail{k});
            statesTable.removeColumn(guessTail{k});
        end
        for k = 1:numel(tail)
            j = find(strcmp(statePaths, tail{k}));
            if isempty(j)
                v = tailValues{strcmp(guessTail, tail{k})};
            else
                v = values(:, j);
            end
            statesTable.appendColumn(tail{k}, Vector.createFromMat(v));
        end
        labels = statesTable.getColumnLabels();
        if ~isequal(arrayfun(@(k) char(labels.get(k)), (0:labels.size()-1)', 'UniformOutput', false), systemNames)
            error('moco_WoC_loop: guess 상태 열을 system order로 맞추지 못했습니다.');
        end
    end
    guessTraj = MocoTrajectory.createFromStatesControlsTables( ...
        problem.createRep(), statesTable, guessTraj.exportToControlsTable());
end


function checks = checkStateFixedGoals(problem, componentPath, propSpec, useMeanForce, ...
        energyMetric, energyTarget, metabolicRatePath, speedTarget, objectiveWeights, profile)
% Check on the problem Moco solves that v_avg is the only cost, that the
% energy (effort E or metabolic CoT) and P are endpoint constraints
% (createRep initializes the goals, so an unsupported endpoint constraint
% mode would also throw here) and that both read the optimizer's states:
% MocoCasADiSolver copies them into the SimTK::State only for goals that
% depend on Stage::Time or later.
% The propulsion constraint must have exactly the requested bounds
% (propSpec): impulse -> propulsion_constraint endpoint bounds [J, J]
% (equality) or [lower, upper] (range, lower < upper, so a range turned
% into an equality is caught); meanForce -> no propulsion_constraint, m(t0)
% bounds [J, J] or [lower, upper], m(tf) free, r(t0) = r(tf) = 0.
% The energy constraint must read the metric's output with the metric's
% normalization and bounds [E0, E0], the other energy constraint must be
% absent, the integral states must start at 0 with free final values, and
% no periodicity pair may contain an integral state. With the
% metabolic CoT, every Muscle of the Moco model must be registered in its
% metabolics, whose total_metabolic_rate drives the integrator.
% With speedTarget (minEnergySpeedFixed) the only cost is the energy cost
% (same output and normalization, cost mode, weight 1), no energy constraint
% exists, and the MocoAverageSpeedGoal average_speed_constraint must have
% desired speed speedTarget, endpoint constraint mode and bounds [0, 0].
% With objectiveWeights (minEnergySpeedFixed, four-term gait objective) the
% only cost is gait_objective (moco_WoC_gaitObjective 'check': class,
% weights, paths, stage) and no energy cost or constraint exists at all.
    import org.opensim.modeling.*
    isSpeedFixed = nargin >= 8 && ~isempty(speedTarget);
    useGaitObjective = nargin >= 9 && ~isempty(objectiveWeights);
    names = @(v) arrayfun(@(k) char(v.get(k)), 0:v.size()-1, 'UniformOutput', false);
    rep = problem.createRep();
    costs = names(rep.createCostNames());
    constraints = names(rep.createEndpointConstraintNames());
    fprintf('Moco costs: %s | endpoint constraints: %s\n', ...
        strjoin(costs, ', '), strjoin(constraints, ', '));
    if useGaitObjective
        if ~isSpeedFixed
            error('moco_WoC_loop: 4항 목적함수는 minEnergySpeedFixed 전용입니다.');
        end
        energyName = moco_WoC_gaitObjective('spec').goalName;
        expectedCosts = {energyName};
        expected = {'average_speed_constraint', 'propulsion_constraint'};
    elseif isSpeedFixed
        energyName = energyCostName(energyMetric);
        expectedCosts = {energyName};
        expected = {'average_speed_constraint', 'propulsion_constraint'};
    else
        energyName = energyConstraintName(energyMetric);
        expectedCosts = {'average_speed'};
        expected = {energyName, 'propulsion_constraint'};
    end
    otherEnergyName = setdiff({'effort_constraint', 'metabolic_cot_constraint', 'effort_cost', ...
        'metabolic_cot_cost'}, energyName);
    if useMeanForce
        expected = expected(1);
    end
    if ~isequal(costs, expectedCosts) || ~all(ismember(expected, constraints)) || ...
            any(ismember(otherEnergyName, [costs, constraints])) || ...
            (useMeanForce && ismember('propulsion_constraint', constraints)) || ...
            (~isSpeedFixed && ismember('average_speed_constraint', constraints))
        error('moco_WoC_loop: stateFixed/speedFixed 문제의 cost/endpoint constraint 구성이 예상과 다릅니다.');
    end
    checks = struct('costs', {costs}, 'endpointConstraints', {constraints}, ...
        'speedWeight', NaN, 'speedTarget', NaN, ...
        'propulsionMode', propSpec.mode, 'requestedBounds', [propSpec.lower, propSpec.upper]);

    % Energy constraint (stateFixed) or energy cost (speedFixed) definition
    % on the problem Moco solves.
    isCoT = strcmp(energyMetric, 'metabolicCoT');
    expectedOutput = [componentPath '|effort_integral'];
    if isCoT, expectedOutput = [componentPath '|metabolic_energy']; end
    if useGaitObjective
        checks.gaitObjective = moco_WoC_gaitObjective('check', rep, objectiveWeights, profile);
        checks.energyBounds = [NaN, NaN];
    elseif isSpeedFixed
        goal = MocoFinalOutputGoal.safeDownCast(rep.getCost(energyName));
        fprintf(['  %s: output %s, divide_by_mass %d, divide_by_displacement %d, ', ...
                 'cost %d, weight %g\n'], energyName, char(goal.getOutputPath()), ...
                 goal.getDivideByMass(), goal.getDivideByDisplacement(), goal.getModeIsCost(), ...
                 goal.getWeight());
        modeOk = goal.getModeIsCost() && goal.getWeight() == 1;
        bounds = [NaN, NaN];
    else
        goal = MocoFinalOutputGoal.safeDownCast(rep.getEndpointConstraint(energyName));
        bounds = constraintBounds(goal);
        fprintf(['  %s: output %s, divide_by_mass %d, divide_by_displacement %d, ', ...
                 'endpoint constraint %d, bounds %s (E0 %g)\n'], energyName, ...
                 char(goal.getOutputPath()), goal.getDivideByMass(), goal.getDivideByDisplacement(), ...
                 goal.getModeIsEndpointConstraint(), mat2str(bounds), energyTarget);
        modeOk = goal.getModeIsEndpointConstraint() && isequal(bounds, [energyTarget, energyTarget]);
        checks.speedWeight = rep.getCost('average_speed').getWeight();
    end
    if ~useGaitObjective
        if ~strcmp(char(goal.getOutputPath()), expectedOutput) || ...
                goal.getDivideByMass() ~= isCoT || ~goal.getDivideByDisplacement() || ...
                goal.getDivideByDuration() || ~modeOk
            error('moco_WoC_loop: %s 의 output/정규화/mode/bound가 %s 정의와 다릅니다.', ...
                energyName, energyMetric);
        end
        checks.energyBounds = bounds;
    end
    if isSpeedFixed
        % v_des - d_COM/(tf - t0) = 0: desired speed, endpoint constraint, bounds [0, 0], no
        % extra normalization of the constraint value.
        speedGoal = MocoAverageSpeedGoal.safeDownCast(rep.getEndpointConstraint('average_speed_constraint'));
        if isempty(speedGoal)
            error('moco_WoC_loop: average_speed_constraint 가 MocoAverageSpeedGoal이 아닙니다.');
        end
        sBounds = constraintBounds(speedGoal);
        fprintf('  average_speed_constraint: MocoAverageSpeedGoal desired %.6g m/s, endpoint constraint %d, bounds %s\n', ...
            speedGoal.get_desired_average_speed(), speedGoal.getModeIsEndpointConstraint(), mat2str(sBounds));
        if speedGoal.get_desired_average_speed() ~= speedTarget || ~speedGoal.getModeIsEndpointConstraint() || ...
                ~isequal(sBounds, [0, 0]) || speedGoal.getDivideByDisplacement() || ...
                speedGoal.getDivideByDuration() || speedGoal.getDivideByMass()
            error('moco_WoC_loop: average_speed_constraint 가 v_COM = %.6g m/s equality 정의와 다릅니다.', speedTarget);
        end
        checks.speedTarget = speedGoal.get_desired_average_speed();
    end
    integralStates = {[componentPath '/effort_integral'], [componentPath '/propulsive_impulse']};
    if isCoT, integralStates{end+1} = [componentPath '/metabolic_energy']; end
    for k = 1:numel(integralStates)
        initial = rep.getStateInfo(integralStates{k}).getInitialBounds();
        final = rep.getStateInfo(integralStates{k}).getFinalBounds();
        if initial.getLower() ~= 0 || initial.getUpper() ~= 0 || final.isSet()
            error('moco_WoC_loop: %s 는 t0에서 0이고 tf에서 자유여야 합니다.', integralStates{k});
        end
    end
    for k = 1:numel(constraints)
        periodic = MocoPeriodicityGoal.safeDownCast(rep.getEndpointConstraint(constraints{k}));
        if isempty(periodic), continue; end
        pairs = periodic.getPropertyByName('state_pairs');
        for p = 0:pairs.size()-1
            pair = pairs.getValueAsObject(p);
            ends = {char(PropertyHelper.getValueString(pair.getPropertyByName('initial_variable'))), ...
                    char(PropertyHelper.getValueString(pair.getPropertyByName('final_variable')))};
            if any(startsWith(ends, [componentPath '/']))
                error('moco_WoC_loop: %s 에 적분 상태의 주기성 pair가 있습니다: %s -> %s', ...
                    constraints{k}, ends{:});
            end
        end
    end
    if isCoT
        repModel = rep.getModelBase();
        metabolicsPath = extractBefore(metabolicRatePath, '|');
        numMuscles = moco_WoC_checkMetabolics(repModel, metabolicsPath);
        connectee = char(repModel.getComponent(componentPath).getInput('metabolic_rate').getConnecteePath());
        fprintf('  Moco model: %d muscles registered in %s; %s/metabolic_rate <- %s\n', ...
            numMuscles, metabolicsPath, componentPath, connectee);
        if ~strcmp(connectee, metabolicRatePath)
            error('moco_WoC_loop: 적분기의 metabolic_rate 입력이 %s 가 아니라 %s 에 연결돼 있습니다.', ...
                metabolicRatePath, connectee);
        end
    end
    requested = [propSpec.lower, propSpec.upper];
    if useMeanForce
        % m(t0) in [J, J] or [lower, upper], m(tf) free, r(t0) = r(tf) = 0
        % on the problem Moco solves.
        mInfo = rep.getStateInfo([componentPath '/mean_propulsive_force']);
        mInit = [mInfo.getInitialBounds().getLower(), mInfo.getInitialBounds().getUpper()];
        rInfo = rep.getStateInfo([componentPath '/mean_force_residual']);
        rBounds = [rInfo.getInitialBounds().getLower(), rInfo.getInitialBounds().getUpper(), ...
                   rInfo.getFinalBounds().getLower(), rInfo.getFinalBounds().getUpper()];
        fprintf(['  mean_propulsive_force initial bounds: %s N (requested %s, %s) | ', ...
                 'mean_force_residual t0/tf bounds: %s\n'], mat2str(mInit), mat2str(requested), ...
                 propSpec.mode, mat2str(rBounds));
        if ~isequal(mInit, requested) || mInfo.getFinalBounds().isSet() || any(rBounds ~= 0) || ...
                (propSpec.isRange && ~(mInit(1) < mInit(2)))
            error(['moco_WoC_loop: 평균 추진력 상태의 bound가 요청(%s %s)과 다릅니다 ', ...
                   '(m(t0) %s, m(tf) 설정 %d, r %s).'], propSpec.mode, mat2str(requested), ...
                   mat2str(mInit), mInfo.getFinalBounds().isSet(), mat2str(rBounds));
        end
        checks.propulsionBounds = mInit;
        checks.propulsionBoundSource = 'mean_propulsive_force initial bounds';
    else
        % impulse: endpoint bounds of propulsion_constraint on scaled_propulsive_impulse
        % (impulse_scale is applied once inside the output; no normalization).
        goal = MocoFinalOutputGoal.safeDownCast(rep.getEndpointConstraint('propulsion_constraint'));
        pBounds = constraintBounds(goal);
        fprintf('  propulsion_constraint: output %s, endpoint constraint %d, bounds %s (requested %s, %s)\n', ...
            char(goal.getOutputPath()), goal.getModeIsEndpointConstraint(), mat2str(pBounds), ...
            mat2str(requested), propSpec.mode);
        if ~strcmp(char(goal.getOutputPath()), [componentPath '|scaled_propulsive_impulse']) || ...
                ~goal.getModeIsEndpointConstraint() || goal.getDivideByMass() || ...
                goal.getDivideByDisplacement() || goal.getDivideByDuration() || ...
                ~isequal(pBounds, requested) || (propSpec.isRange && ~(pBounds(1) < pBounds(2)))
            error('moco_WoC_loop: propulsion_constraint의 output/정규화/bound(%s)가 요청(%s %s)과 다릅니다.', ...
                mat2str(pBounds), propSpec.mode, mat2str(requested));
        end
        checks.propulsionBounds = pBounds;
        checks.propulsionBoundSource = 'propulsion_constraint endpoint bounds';
    end
    stageNames = {'Topology (or lower)', 'Model', 'Instance', 'Time', 'Position', 'Velocity', ...
                  'Dynamics', 'Acceleration', 'Report'};
    stageGoals = expected;
    if isSpeedFixed, stageGoals{end+1} = energyName; end   % energy cost reads the state output
    for name = stageGoals
        if ismember(name{1}, costs)
            level = stageLevel(rep.getCost(name{1}).getStageDependency());
        else
            level = stageLevel(rep.getEndpointConstraint(name{1}).getStageDependency());
        end
        fprintf('  %s stage dependency: %s\n', name{1}, stageNames{level});
        if level < 4
            error('moco_WoC_loop: %s 의 stage dependency(%s)가 Stage::Time보다 낮습니다.', ...
                name{1}, stageNames{level});
        end
    end
end


function checkMetabolicEnergyRate(model, state, componentPath, metabolicsInfo)
% On the model given to Moco: at the same time and pose, change every muscle
% activation and excitation (0.1 -> 0.5) and check that
%   (1) total_metabolic_rate changes and exceeds the basal rate (a model
%       whose muscles are not registered gives the basal constant only), and
%   (2) the integrator's z_met' equals total_metabolic_rate.
    import org.opensim.modeling.*
    metabolics = Bhargava2004SmoothedMuscleMetabolics.safeDownCast( ...
        model.getComponent(metabolicsInfo.componentPath));
    integrator = model.getComponent(componentPath);
    controlNames = opensimSimulation.createControlNamesFromModel(model);
    names = arrayfun(@(k) char(controlNames.get(k)), 0:controlNames.size()-1, ...
        'UniformOutput', false);
    muscleControl = ismember(names, metabolicsInfo.musclePaths);
    if nnz(muscleControl) ~= metabolicsInfo.numMuscles
        error('moco_WoC_loop: 근육 control 수(%d)가 등록 근육 수(%d)와 다릅니다.', ...
            nnz(muscleControl), metabolicsInfo.numMuscles);
    end
    s = State(state);
    levels = [0.1, 0.5];
    rate = zeros(size(levels));
    derivative = zeros(size(levels));
    for i = 1:numel(levels)
        for k = 1:metabolicsInfo.numMuscles
            Muscle.safeDownCast(model.getComponent(metabolicsInfo.musclePaths{k})) ...
                .setActivation(s, levels(i));
        end
        model.realizeVelocity(s);
        u = model.getControls(s).getAsMat();
        u(muscleControl) = levels(i);
        model.setControls(s, Vector.createFromMat(u));
        model.realizeAcceleration(s);
        rate(i) = metabolics.getTotalMetabolicRate(s);
        derivative(i) = integrator.getStateVariableDerivativeValue(s, 'metabolic_energy');
    end
    basal = metabolicsInfo.basal_coefficient * ...
        model.getTotalMass(s) ^ metabolicsInfo.basal_exponent;
    fprintf(['Metabolic rate check (same time/pose): activation/excitation %s -> ', ...
             'P_met %s W (basal %.4g W), z_met'' %s W\n'], mat2str(levels), ...
             mat2str(rate, 8), basal, mat2str(derivative, 8));
    if any(abs(derivative - rate) > 1e-9 * max(1, abs(rate)))
        error('moco_WoC_loop: z_met''이 total_metabolic_rate와 다릅니다.');
    end
    if abs(rate(2) - rate(1)) <= 1e-6 * abs(rate(1)) || max(rate) <= basal * (1 + 1e-6)
        error(['moco_WoC_loop: 근육 activation/excitation을 바꿔도 대사율이 변하지 않거나 ', ...
               'basal 값뿐입니다.']);
    end
end


function checkConstraintOutputsOnGuess(study, problem, model, guessTraj, componentPath, ...
        energyMetric, useMeanForce, impulseScale, guessMetrics, metabolicRatePath)
% Evaluate the constrained outputs along the guess on the model Moco
% solves (MocoStudy.analyze): each output must equal its state column of
% the guess at every time (no stale state) and grow over the phase (not a
% constant). With the metabolic CoT, the metabolic rate the integrator
% reads must equal the independent recomputation of moco_WoC_evalGaitMetrics
% (same states and controls, controls applied by name).
% analyze needs every model control, so a copy of the guess gets the
% controller (PrescribedController AFO) controls added; the solver keeps
% the original guess.
    import org.opensim.modeling.*
    guessTraj = MocoTrajectory.createFromStatesControlsTables(problem.createRep(), ...
        guessTraj.exportToStatesTable(), guessTraj.exportToControlsTable());
    guessTraj.generateControlsFromModelControllers(model);
    isCoT = strcmp(energyMetric, 'metabolicCoT');
    checks = {[componentPath '|effort_integral'], [componentPath '/effort_integral'], 1};
    if isCoT
        checks = {[componentPath '|metabolic_energy'], [componentPath '/metabolic_energy'], 1};
    end
    if ~useMeanForce
        checks(end+1, :) = {[componentPath '|scaled_propulsive_impulse'], ...
            [componentPath '/propulsive_impulse'], impulseScale};
    end
    outputs = checks(:, 1);
    if isCoT, outputs{end+1} = metabolicRatePath; end
    patterns = StdVectorString();
    for k = 1:numel(outputs)
        patterns.add(regexptranslate('escape', outputs{k}));
    end
    table = study.analyze(guessTraj, patterns);
    column = @(label) columnValues(table, label);
    for k = 1:size(checks, 1)
        value = column(checks{k, 1});
        expected = checks{k, 3} * guessTraj.getStateMat(checks{k, 2});
        err = max(abs(value - expected));
        fprintf('  guess %s: tf value %.6g, max |output - %g*state| %.3g\n', ...
            checks{k, 1}, value(end), checks{k, 3}, err);
        if err > 1e-9 * max(1, max(abs(expected))) || ~(value(end) > value(1))
            error('moco_WoC_loop: %s 가 guess 상태와 다르거나 phase 동안 증가하지 않습니다.', ...
                checks{k, 1});
        end
    end
    if isCoT
        rate = column(metabolicRatePath);
        err = max(abs(rate - guessMetrics.metabolic_rate));
        fprintf(['  guess %s (Moco model) vs independent recomputation: max |diff| %.3g W ', ...
                 '(range %.4g-%.4g W)\n'], metabolicRatePath, err, min(rate), max(rate));
        if err > 1e-6 * max(abs(rate))
            error('moco_WoC_loop: Moco 모델의 대사율이 독립 재계산과 다릅니다 (max %.3g W).', err);
        end
    end
end


function checkGuessOrder(statesTable, guessTraj, model, systemNames, componentPath, guessPath)
% The guess is mapped to the problem by column position, so its states (integral
% states removed) must be the model's states in system order and its controls the
% optimization controls (model controls except those of a controller, e.g. the
% PrescribedController AFO) in model order. Names are compared, not only counts.
    import org.opensim.modeling.*
    labels = statesTable.getColumnLabels();
    guessStates = arrayfun(@(k) char(labels.get(k)), 0:labels.size()-1, 'UniformOutput', false)';
    expectedStates = systemNames(~startsWith(systemNames, [componentPath '/']));
    names = opensimSimulation.createControlNamesFromModel(model);
    modelControls = arrayfun(@(k) char(names.get(k)), 0:names.size()-1, 'UniformOutput', false)';
    expectedControls = modelControls(~ismember(modelControls, controlledActuatorPaths(model)));
    names = guessTraj.getControlNames();
    guessControls = arrayfun(@(k) char(names.get(k)), 0:names.size()-1, 'UniformOutput', false)';
    issues = {};
    if ~isequal(guessStates, expectedStates)
        issues{end+1} = sprintf(['states (guess %d, model %d): missing in guess {%s}, not in model {%s}, ', ...
            'same set but different order %d'], numel(guessStates), numel(expectedStates), ...
            strjoin(setdiff(expectedStates, guessStates), ', '), strjoin(setdiff(guessStates, expectedStates), ', '), ...
            isempty(setxor(guessStates, expectedStates)));
    end
    if ~isequal(guessControls, expectedControls)
        issues{end+1} = sprintf(['controls (guess %d, optimization %d): missing in guess {%s}, not optimized {%s}, ', ...
            'same set but different order %d'], numel(guessControls), numel(expectedControls), ...
            strjoin(setdiff(expectedControls, guessControls), ', '), strjoin(setdiff(guessControls, expectedControls), ', '), ...
            isempty(setxor(guessControls, expectedControls)));
    end
    if ~isempty(issues)
        error('moco_WoC_loop: guess %s 가 문제 변수와 맞지 않습니다:\n  %s', guessPath, strjoin(issues, '\n  '));
    end
end


function paths = controlledActuatorPaths(model)
% Actuators whose controls a model controller (PrescribedController AFO) sets.
    import org.opensim.modeling.*
    paths = {};
    list = model.getComponentsList();
    it = list.begin();
    while ~it.equals(list.end())
        controller = Controller.safeDownCast(it.deref());
        if ~isempty(controller)
            socket = controller.getSocket('actuators');
            for i = 0:socket.getNumConnectees()-1
                paths{end+1} = char(Component.safeDownCast( ...
                    socket.getConnecteeAsObject(i)).getAbsolutePathString()); %#ok<AGROW>
            end
        end
        it.next();
    end
end


function checkProfileOnModel(model, profile, integratorPath)
% The model given to Moco must match the profile: forward coordinate, every
% SmoothSphereHalfSpaceForce listed exactly once in profile.contactPaths, each
% connected to a sphere on that side's foot and to the floor half-space, the
% integrator's contact inputs equal to the lists, and (when the profile converts
% muscles) every muscle a DeGrooteFregly2016Muscle with the converted settings.
    import org.opensim.modeling.*
    if ~model.hasComponent(profile.pelvisCoordinatePath)
        error('moco_WoC_loop: %s profile의 전진 좌표 %s 가 모델에 없습니다.', ...
            profile.name, profile.pelvisCoordinatePath);
    end
    listed = [profile.contactPaths.r, profile.contactPaths.l];
    sides = [repmat({'r'}, 1, numel(profile.contactPaths.r)), repmat({'l'}, 1, numel(profile.contactPaths.l))];
    inModel = {};
    list = model.getComponentsList();
    it = list.begin();
    while ~it.equals(list.end())
        if strcmp(char(it.deref().getConcreteClassName()), 'SmoothSphereHalfSpaceForce')
            inModel{end+1} = char(it.deref().getAbsolutePathString()); %#ok<AGROW>
        end
        it.next();
    end
    if numel(unique(listed)) ~= numel(listed) || ~isempty(setxor(listed, inModel))
        error(['moco_WoC_loop: %s profile 접촉력 목록이 모델의 SmoothSphereHalfSpaceForce와 다릅니다 ', ...
               '(목록에만 {%s}, 모델에만 {%s}).'], profile.name, strjoin(setdiff(listed, inModel), ', '), ...
               strjoin(setdiff(inModel, listed), ', '));
    end
    for k = 1:numel(listed)
        force = SmoothSphereHalfSpaceForce.safeDownCast(model.getComponent(listed{k}));
        sphere = ContactSphere.safeDownCast(force.getConnectee('sphere'));
        halfSpace = ContactHalfSpace.safeDownCast(force.getConnectee('half_space'));
        body = char(sphere.getFrame().findBaseFrame().getName());
        if isempty(halfSpace) || ~endsWith(body, ['_' sides{k}])
            error('moco_WoC_loop: 접촉력 %s 의 sphere(%s)가 %s 발에 있지 않거나 half space가 없습니다.', ...
                listed{k}, body, sides{k});
        end
    end
    if model.hasComponent(integratorPath)
        integrator = model.getComponent(integratorPath);
        inputs = {'right_contact_forces', profile.contactPaths.r; 'left_contact_forces', profile.contactPaths.l};
        for k = 1:size(inputs, 1)
            input = integrator.getInput(inputs{k, 1});
            connected = arrayfun(@(i) char(input.getConnecteePath(i)), 0:input.getNumConnectees()-1, ...
                'UniformOutput', false);
            if ~isequal(connected, strcat(inputs{k, 2}, '|sphere_force'))
                error('moco_WoC_loop: %s 입력이 접촉력 목록과 다릅니다: %s', inputs{k, 1}, strjoin(connected, ', '));
            end
        end
    end
    if ~isempty(profile.muscleOps)
        nMuscle = 0;
        it = list.begin();
        while ~it.equals(list.end())
            if ~isempty(Muscle.safeDownCast(it.deref()))
                muscle = DeGrooteFregly2016Muscle.safeDownCast(it.deref());
                if isempty(muscle) || ~muscle.get_ignore_tendon_compliance() || ...
                        ~muscle.get_ignore_passive_fiber_force() || ...
                        muscle.get_active_force_width_scale() ~= profile.muscleActiveForceWidthScale
                    error('moco_WoC_loop: 근육 %s 가 %s 변환 결과와 다릅니다.', ...
                        char(it.deref().getAbsolutePathString()), profile.muscleOpsText);
                end
                nMuscle = nMuscle + 1;
            end
            it.next();
        end
        if nMuscle ~= profile.numMuscles || model.getCoordinateSet().getSize() ~= profile.numCoordinates
            error('moco_WoC_loop: %s 모델의 근육 %d개/좌표 %d개가 profile(%d/%d)과 다릅니다.', profile.name, ...
                nMuscle, model.getCoordinateSet().getSize(), profile.numMuscles, profile.numCoordinates);
        end
    end
end


function info = applyProfileBounds(problem, model, profile)
% Coordinate value bounds of a non-2D profile: rotational rows in degrees
% (converted to rad), translational rows in m. A row name without _r/_l applies
% to that coordinate or to <name>_r and <name>_l. Every coordinate except the
% forward coordinate (time/distance bounds) must get a bound.
    import org.opensim.modeling.*
    cs = model.getCoordinateSet();
    rows = [cellfun(@(b) b * pi / 180, profile.coordinateBoundsDeg(:, 2), 'UniformOutput', false), ...
            profile.coordinateBoundsDeg(:, 1); profile.translationBounds(:, [2 1])];
    info = cell(0, 2);
    for r = 1:size(rows, 1)
        name = rows{r, 2};
        if cs.contains(name), targets = {name}; else, targets = {[name '_r'], [name '_l']}; end
        for t = 1:numel(targets)
            if ~cs.contains(targets{t})
                error('moco_WoC_loop: bound 대상 좌표 %s 가 모델에 없습니다.', targets{t});
            end
            path = [char(cs.get(targets{t}).getAbsolutePathString()) '/value'];
            problem.setStateInfo(path, rows{r, 1});
            info(end+1, :) = {path, rows{r, 1}}; %#ok<AGROW>
        end
    end
    covered = [info(:, 1); {[profile.pelvisCoordinatePath '/value']}];
    for k = 0:cs.getSize()-1
        path = [char(cs.get(k).getAbsolutePathString()) '/value'];
        if ~ismember(path, covered)
            error('moco_WoC_loop: %s profile에 좌표 %s 의 bound가 없습니다.', profile.name, path);
        end
    end
    fprintf('Profile %s bounds: %d coordinate value bounds (%s)\n', profile.name, size(info, 1), ...
        strjoin(regexprep(info(:, 1), '^.*/([^/]+)/value$', '$1'), ', '));
end


function out = reportGuessBounds(problem, guessTraj)
% States of the guess outside the problem's bounds (path, initial, final). IPOPT
% moves such values inside the bounds, so they are reported, not an error.
    import org.opensim.modeling.*
    rep = problem.createRep();
    names = guessTraj.getStateNames();
    X = guessTraj.getStatesTrajectoryMat();
    out = cell(0, 3);
    for k = 0:names.size()-1
        name = char(names.get(k));
        info = rep.getStateInfo(name);
        x = X(:, k+1);
        checks = {'path', info.getBounds(), [min(x), max(x)]; 'initial', info.getInitialBounds(), x(1); ...
                  'final', info.getFinalBounds(), x(end)};
        for c = 1:size(checks, 1)
            b = checks{c, 2};
            if ~b.isSet(), continue; end
            v = checks{c, 3};
            gap = max([b.getLower() - min(v), max(v) - b.getUpper(), 0]);
            if gap > 0
                out(end+1, :) = {name, checks{c, 1}, gap}; %#ok<AGROW>
            end
        end
    end
    fprintf('Guess vs bounds: %d state bound(s) violated%s\n', size(out, 1), ...
        strjoin(cellfun(@(n, w, g) sprintf('\n  %s (%s) by %.4g', n, w, g), out(:, 1), out(:, 2), ...
        out(:, 3), 'UniformOutput', false), ''));
end


function info = addJointDistanceConstraint(problem, model, profile, mins)
% Path constraint: distance between the origins of each profile.jointDistancePairs
% frame pair, projected on the plane normal to profile.jointDistanceProjectionNormal
% (gait2354: horizontal plane), is at least mins(k). The upper bound is not used.
    import org.opensim.modeling.*
    maxDistance = 5;   % [m] MocoFrameDistanceConstraintPair requires one; never active
    pairs = profile.jointDistancePairs;
    constraint = MocoFrameDistanceConstraint();
    constraint.setName('joint_center_distance');
    for k = 1:size(pairs, 1)
        for j = 2:3
            if isempty(Frame.safeDownCast(model.getComponent(pairs{k, j})))
                error('moco_WoC_loop: 관절 중심 거리 제약의 %s 는 모델 frame이 아닙니다.', pairs{k, j});
            end
        end
        constraint.addFramePair(MocoFrameDistanceConstraintPair(pairs{k, 2}, pairs{k, 3}, ...
            mins(k), maxDistance));
    end
    normal = profile.jointDistanceProjectionNormal;
    constraint.setProjection('plane');
    constraint.setProjectionVector(Vec3(normal(1), normal(2), normal(3)));
    problem.addPathConstraint(constraint);
    info = struct('name', 'joint_center_distance', 'labels', {pairs(:, 1)'}, ...
        'frames', {pairs(:, 2:3)}, 'min', mins, 'max', maxDistance, 'projection', 'plane', ...
        'projectionNormal', normal, 'text', moco_WoC_jointDistance('text', profile, mins));
    fprintf('Joint center distance constraint: %s\n', info.text);
end


function d = reportGuessJointDistance(model, guessTraj, profile, mins)
% Planar joint center distances of the guess. A guess below a lower bound is
% reported (IPOPT starts from an infeasible point), not an error.
    import org.opensim.modeling.*
    statesTraj = StatesTrajectory.createFromStatesTable(model, guessTraj.exportToStatesTable(), ...
        true, true);
    d = moco_WoC_jointDistance('measure', model, statesTraj, profile);
    for k = 1:numel(d.labels)
        note = '';
        if d.min(k) < mins(k)
            note = ' -> guess violates the lower bound';
        end
        fprintf('  guess %s distance: min %.4f m at t = %.4f s (lower bound %.4g m)%s\n', ...
            d.labels{k}, d.min(k), d.time_of_min(k), mins(k), note);
    end
end


function bounds = constraintBounds(goal)
% [lower, upper] of each endpoint constraint bound of a MocoGoal, one row per
% goal output. MocoGoal.getConstraintInfo() is opaque in the MATLAB
% binding, so read its unnamed MocoConstraintInfo property instead.
    import org.opensim.modeling.*
    info = goal.getPropertyByName('MocoConstraintInfo').getValueAsObject(0);
    list = info.getPropertyByName('bounds');
    bounds = zeros(list.size(), 2);
    for k = 0:list.size()-1
        b = MocoBounds.safeDownCast(list.getValueAsObject(k));
        bounds(k+1, :) = [b.getLower(), b.getUpper()];
    end
end


function v = columnValues(table, label)
    col = table.getDependentColumn(label);
    v = zeros(col.size(), 1);
    for i = 0:col.size()-1
        v(i+1) = col.get(i);
    end
end


function level = stageLevel(stage)
% SimTK::Stage level (Topology = 1, Model = 2, Instance = 3, Time = 4, ...).
% The MATLAB binding has no level accessor, so count the steps down through
% the runtime stages (Model ... Report; Simbody LowestRuntime = Model);
% Topology or lower returns 1.
    level = 1;
    while stage.isInRuntimeRange()
        level = level + 1;
        stage = stage.prev();
    end
end


function val = getOpt(s, field, defaultVal)
    if isfield(s, field) && ~isempty(s.(field))
        val = s.(field);
    else
        val = defaultVal;
    end
end
