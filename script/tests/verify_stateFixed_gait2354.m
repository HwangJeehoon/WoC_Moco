function report = verify_stateFixed_gait2354(workDir, smoke)
% verify_stateFixed_gait2354
%
%   gait2354_afo_extraContact.osim stateFixed 경로를 점검한다. 결과는 workDir (기본: tempdir 아래
%   새 폴더)에만 쓰고, 모델·inputs·기존 결과는 바꾸지 않는다. 수렴할 때까지 풀지 않는다.
%
%   1. profile: 기본/주입 모델 이름 -> 'gait2354', 2D 모델 -> '2D'
%   2. 모델 초기화 (근육 변환 후): 좌표 19개, DeGrooteFregly2016 근육 54개 (변환 설정), AFO
%      PathActuator 2개 (AFO_controller가 정함), SmoothSphereHalfSpaceForce 12개 = profile 목록,
%      sphere가 그 발(calcn/toes)에 있고 floor half space에 연결, GRF 추출용 이름 1:1 매칭
%   3. guess: 상태(system order)/control(optimization control) 이름과 순서, t0 = 0,
%      pelvis_tx(t0) = 0, pelvis_tx 외 주기성, AFO control 없음
%   4. 문제 구성 (moco_WoC_loop, mocoSkipSolve): CoT + impulse range (speedFixed),
%      effort + meanForce equality (stateFixed) -> cost/constraint (loop 내부 검사), 주기성 pair =
%      pelvis_tx와 적분 상태를 뺀 모든 상태, control pair 없음, 좌표 bound = profile, 시간/거리 bound
%      (modeAsym x2), 적분기 입력 = 발당 6개, 대사 근육 54개, AFO는 optimization control 아님.
%      적분기(C++)의 발별 gated impulse rate = MATLAB 재계산 (6개 합산 후 gate).
%   5. 지원하지 않는 조합은 결과 폴더 전에 error (modeSym, modeWoC, lumbarControlBound,
%      propulsion weight, guess 없음; runner의 modeSym/lumbarControlBound)
%   6. guess GRF: moco_WoC_getResult GRF 파일 = 발당 6개 접촉력의 수동 합 (x, y, z),
%      evalGaitMetrics F_ap = 수동 합 x
%   7. smoke solve (smoke.mesh 구간, smoke.maxIterations 반복, CoT impulse range 1 case):
%      solver 상태, 결과 파일, summary 값, 저장된 GRF = 해의 6개 접촉력 수동 합
%
%   smoke (선택 struct): .run (default true), .mesh (default 20), .maxIterations (default 50)
%   실패하면 error.

    import org.opensim.modeling.*
    repo = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    addpath(genpath(fullfile(repo, 'src')));
    if nargin < 1 || isempty(workDir)
        workDir = fullfile(tempdir, ['verify_stateFixed_gait2354_' char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'))]);
    end
    if nargin < 2 || isempty(smoke), smoke = struct(); end
    smoke = withDefaults(smoke, struct('run', true, 'mesh', 20, 'maxIterations', 50));
    if isfolder(workDir), error('workDir가 이미 있습니다: %s', workDir); end
    mkdir(workDir);
    previousLevel = Logger.getLevel();
    loggerCleanup = onCleanup(@() Logger.setLevel(previousLevel));
    Logger.setLevelString('error');
    report = struct('workDir', workDir);
    modelFile = 'gait2354_afo_extraContact.osim';
    modelPath = fullfile(repo, 'models', modelFile);
    guessPath = fullfile(repo, 'inputs', 'guess_init_gait2354_stateFixed_k3067776.sto');
    toCell = @(v) arrayfun(@(k) char(v.get(k)), 0:v.size()-1, 'UniformOutput', false)';

    %% 1. profile
    profile = moco_WoC_modelProfile(modelFile);
    check(strcmp(profile.name, 'gait2354') && strcmp(moco_WoC_modelProfile( ...
        fullfile(workDir, 'x', 'gait2354_afo_extraContact_1.osim')).name, 'gait2354') && ...
        strcmp(moco_WoC_modelProfile('2D_gait_AFO_pc.osim').name, '2D'), ...
        'profile: gait2354 base and injected model names, 2D default');
    check(numel(profile.contactPaths.r) == 6 && numel(profile.contactPaths.l) == 6 && ...
        isequal(profile.supportedGaitModes, {'modeAsym'}) && isempty(profile.lumbarControlPaths), ...
        'profile: 6 contacts per foot, modeAsym only, no lumbar torque actuator');

    %% 2. 모델 초기화와 접촉 연결
    [~, model] = moco_WoC_modelProcessor(modelPath, profile);
    state = model.initSystem();
    counts = struct('DeGrooteFregly2016Muscle', 0, 'Thelen2003Muscle', 0, 'PathActuator', 0, ...
        'SmoothSphereHalfSpaceForce', 0, 'CoordinateActuator', 0);
    contactsInModel = {};
    list = model.getComponentsList();
    it = list.begin();
    while ~it.equals(list.end())
        comp = it.deref();
        cls = char(comp.getConcreteClassName());
        if isfield(counts, cls), counts.(cls) = counts.(cls) + 1; end
        if strcmp(cls, 'DeGrooteFregly2016Muscle')
            mus = DeGrooteFregly2016Muscle.safeDownCast(comp);
            check(mus.get_ignore_tendon_compliance() && mus.get_ignore_passive_fiber_force() && ...
                mus.get_active_force_width_scale() == 1.5, '', false);
        end
        if strcmp(cls, 'SmoothSphereHalfSpaceForce')
            f = SmoothSphereHalfSpaceForce.safeDownCast(comp);
            sph = ContactSphere.safeDownCast(f.getConnectee('sphere'));
            hs = ContactHalfSpace.safeDownCast(f.getConnectee('half_space'));
            contactsInModel(end+1, :) = {char(f.getAbsolutePathString()), ...
                char(sph.getFrame().findBaseFrame().getName()), char(hs.getName())}; %#ok<AGROW>
        end
        it.next();
    end
    check(model.getCoordinateSet().getSize() == 19 && counts.DeGrooteFregly2016Muscle == 54 && ...
        counts.Thelen2003Muscle == 0 && counts.PathActuator == 2 && counts.CoordinateActuator == 0 && ...
        counts.SmoothSphereHalfSpaceForce == 12, sprintf(['model: 19 coordinates, 54 DGF muscles ', ...
        '(ignore tendon compliance/passive force, width 1.5), 0 Thelen, 2 AFO PathActuators, 0 ', ...
        'CoordinateActuators, 12 contacts; mass %.4f kg'], model.getTotalMass(state)));
    prescribed = {};
    controllers = model.getControllerSet();
    for k = 0:controllers.getSize()-1
        socket = controllers.get(k).getSocket('actuators');
        for i = 0:socket.getNumConnectees()-1
            prescribed{end+1} = char(Component.safeDownCast(socket.getConnecteeAsObject(i)).getAbsolutePathString()); %#ok<AGROW>
        end
    end
    check(isequal(sort(prescribed), {'/forceset/AFO_l', '/forceset/AFO_r'}), ...
        'AFO_r/AFO_l controls are set by AFO_controller (not optimization controls)');
    listed = [profile.contactPaths.r, profile.contactPaths.l];
    check(isempty(setxor(listed, contactsInModel(:, 1))), 'contacts: model forces = profile list (12)');
    for k = 1:size(contactsInModel, 1)
        side = contactsInModel{k, 1}(end);
        check(any(strcmp(contactsInModel{k, 2}, {['calcn_' side], ['toes_' side]})) && ...
            strcmp(contactsInModel{k, 3}, 'floor'), '', false);
    end
    fprintf('    contact sockets: %s\n', strjoin(strcat(regexprep(contactsInModel(:, 1), '^/SmoothSphereHalfSpaceForce_', ''), ...
        '->', contactsInModel(:, 2), '/', contactsInModel(:, 3)), ', '));
    names = regexprep(listed, '^/', '');
    hits = cell2mat(cellfun(@(n) contains(contactsInModel(:, 1)', n), names', 'UniformOutput', false));
    check(all(sum(hits, 2) == 1) && all(sum(hits, 1) == 1), ...
        'contacts: each sphere on its own foot (calcn/toes) and floor; GRF name matching is 1:1');

    %% 3. guess
    guess = MocoTrajectory(guessPath);
    systemNames = toCell(opensimSimulation.createStateVariableNamesInSystemOrder(model));
    modelControls = toCell(opensimSimulation.createControlNamesFromModel(model));
    gs = toCell(guess.getStateNames());
    gc = toCell(guess.getControlNames());
    X = guess.getStatesTrajectoryMat();
    t = guess.getTimeMat();
    txName = [profile.pelvisCoordinatePath '/value'];
    tx = guess.getStateMat(txName);
    gap = abs(X(end, :) - X(1, :));
    gap(strcmp(gs, txName)) = 0;
    check(isequal(gs, systemNames) && isequal(gc, modelControls(~ismember(modelControls, prescribed))) && ...
        ~any(ismember(prescribed, gc)), sprintf(['guess: %d states in system order, %d controls = ', ...
        'optimization controls in model order, no AFO controls'], numel(gs), numel(gc)));
    check(t(1) == 0 && tx(1) == 0 && max(gap) == 0, sprintf(['guess: t0 = 0, pelvis_tx(t0) = 0, ', ...
        'duration %.6f s, stride %.6f m, max periodic gap (pelvis_tx excluded) %.3g'], t(end), tx(end), max(gap)));

    %% 4. 문제 구성 (solve 없음)
    moco_WoC_loadFixedEffortPropulsionPlugin();
    ctrlPath = fullfile(workDir, 'control_zero.sto');
    fid = fopen(ctrlPath, 'w');
    fprintf(fid, 'controls\nnRows=2\nnColumns=3\nendheader\ntime\tAFO_r\tAFO_l\n0\t0\t0\n100\t0\t0\n');
    fclose(fid);
    common = struct('mocoEffort', 0, 'mocoFinalTime', 0, 'mocoPropulsionGateSigma', 1, ...
        'mocoPropulsionGateThreshold', 5, 'gaitMode', 'modeAsym', 'mocoTimeBound', [0.25 0.8], ...
        'mocoDistBound', [0.2 1.5], 'mocoMeshIntervals', 20, 'mocoConvergenceTolerance', 1e-3, ...
        'mocoConstraintTolerance', 1e-3, 'mocoMaxIterations', 10, 'mocoSkipSolve', true);
    variants = {
        'cot_impulse_range', struct('mocoObjectiveMode', 'minEnergySpeedFixed', 'mocoEnergyMetric', 'metabolicCoT', ...
            'mocoSpeedTarget', 1.4, 'mocoPropulsionMetric', 'impulse', 'mocoPropulsionConstraintMode', 'range', ...
            'mocoPropulsionBounds', [30 40]), 'metabolic_cot_cost'
        'effort_meanforce_eq', struct('mocoObjectiveMode', 'minSpeedStateFixed', 'mocoEnergyMetric', 'effort', ...
            'mocoEnergyTarget', 0.3, 'mocoSpeedWeight', 1, 'mocoPropulsionMetric', 'meanForce', ...
            'mocoPropulsionTarget', 60), 'average_speed'};
    integrator = '/effortPropulsion';
    for v = 1:size(variants, 1)
        opts = common;
        f = fieldnames(variants{v, 2});
        for q = 1:numel(f), opts.(f{q}) = variants{v, 2}.(f{q}); end
        name = variants{v, 1};
        caseDir = fullfile(workDir, ['problem_' name]);
        mkdir(caseDir);
        [~, setup] = moco_WoC_loop(ctrlPath, guessPath, 1, caseDir, modelPath, opts);
        rep = setup.problem.createRep();
        costs = toCell(rep.createCostNames());
        constraints = toCell(rep.createEndpointConstraintNames());
        check(isequal(costs, variants(v, 3)) && strcmp(setup.profile.name, 'gait2354'), ...
            sprintf('%s: only cost %s; endpoint constraints {%s}', name, variants{v, 3}, strjoin(constraints, ', ')));
        % 주기성: pelvis_tx/value와 적분 상태를 뺀 모든 상태, control pair 없음
        pg = MocoPeriodicityGoal.safeDownCast(rep.getEndpointConstraint('periodicGoal'));
        pairs = pg.getPropertyByName('state_pairs');
        statePairs = cell(pairs.size(), 2);
        for p = 0:pairs.size()-1
            pair = pairs.getValueAsObject(p);
            statePairs(p+1, :) = {char(PropertyHelper.getValueString(pair.getPropertyByName('initial_variable'))), ...
                char(PropertyHelper.getValueString(pair.getPropertyByName('final_variable')))};
        end
        repStates = toCell(rep.createStateInfoNames());
        expectedPairs = repStates(~strcmp(repStates, txName) & ~startsWith(repStates, [integrator '/']));
        check(isequal(statePairs(:, 1), statePairs(:, 2)) && isempty(setxor(statePairs(:, 1), expectedPairs)) && ...
            pg.getPropertyByName('control_pairs').size() == 0, sprintf(['%s: periodicity on all %d states except ', ...
            'pelvis_tx/value and integral states (same side), no control pairs'], name, numel(expectedPairs)));
        % bounds: 좌표 = profile, pelvis_tx 0 -> [0.4, 3.0], 시간 [0, 0] -> [0.5, 1.6]
        nb = 0;
        cs = setup.model.getCoordinateSet();
        for r = 1:size(profile.coordinateBoundsDeg, 1) + size(profile.translationBounds, 1)
            if r <= size(profile.coordinateBoundsDeg, 1)
                cname = profile.coordinateBoundsDeg{r, 1}; b = profile.coordinateBoundsDeg{r, 2} * pi / 180;
            else
                cname = profile.translationBounds{r - size(profile.coordinateBoundsDeg, 1), 1};
                b = profile.translationBounds{r - size(profile.coordinateBoundsDeg, 1), 2};
            end
            if cs.contains(cname), targets = {cname}; else, targets = {[cname '_r'], [cname '_l']}; end
            for q = 1:numel(targets)
                info = rep.getStateInfo([char(cs.get(targets{q}).getAbsolutePathString()) '/value']);
                check(isequal(bounds2(info.getBounds()), b), '', false);
                nb = nb + 1;
            end
        end
        txInfo = rep.getStateInfo(txName);
        check(nb == 18 && isequal(bounds2(txInfo.getInitialBounds()), [0 0]) && ...
            max(abs(bounds2(txInfo.getFinalBounds()) - [0.4 3.0])) < 1e-12 && ...
            isequal(bounds2(rep.getTimeInitialBounds()), [0 0]) && ...
            max(abs(bounds2(rep.getTimeFinalBounds()) - [0.5 1.6])) < 1e-12, ...
            sprintf('%s: 18 coordinate bounds = profile, pelvis_tx 0 -> [0.4 3.0] m, time 0 -> [0.5 1.6] s', name));
        controls = toCell(rep.createControlInfoNames());
        check(~any(ismember(prescribed, controls)) && ~any(strcmp(controls, '/lumbarAct')) && ...
            numel(controls) == 54, sprintf('%s: 54 optimization controls (muscles), no AFO, no lumbarAct', name));
        % 적분기 입력 (발당 6개)과 대사 근육
        comp = setup.model.getComponent(integrator);
        for side = {'right_contact_forces', profile.contactPaths.r; 'left_contact_forces', profile.contactPaths.l}'
            input = comp.getInput(side{1});
            connected = arrayfun(@(i) char(input.getConnecteePath(i)), 0:input.getNumConnectees()-1, 'UniformOutput', false);
            check(isequal(connected, strcat(side{2}, '|sphere_force')), '', false);
        end
        if strcmp(opts.mocoEnergyMetric, 'metabolicCoT')
            check(moco_WoC_checkMetabolics(setup.model, '/metabolics') == 54, ...
                sprintf('%s: integrator inputs 6 + 6 contacts; 54 muscles in /metabolics', name));
        end
        nViol = size(setup.guessBounds, 1);
        fprintf('    %s: guess outside bounds in %d state bound(s)%s\n', name, nViol, ...
            strjoin(cellfun(@(n, w, g) sprintf('; %s (%s) %.3g', regexprep(n, '^/jointset/', ''), w, g), ...
            setup.guessBounds(:, 1), setup.guessBounds(:, 2), setup.guessBounds(:, 3), 'UniformOutput', false), ''));
        report.(name).guessBounds = setup.guessBounds;
        if v == 1
            % C++ 적분기의 발별 gated impulse/time rate (6개 합산 후 gate) = MATLAB 재계산
            gm = setup.guessMetrics;
            traj = MocoTrajectory.createFromStatesControlsTables(rep, setup.guess.exportToStatesTable(), ...
                setup.guess.exportToControlsTable());
            traj.generateControlsFromModelControllers(setup.model);
            patterns = StdVectorString();
            patterns.add('.*propulsive_impulse_rate');
            patterns.add('.*propulsive_time_rate');
            table = setup.study.analyze(traj, patterns);
            pir = colMat(table, [integrator '|propulsive_impulse_rate']);
            ptr = colMat(table, [integrator '|propulsive_time_rate']);
            perSphere = gatePerSphere(setup.model, setup.guess, profile, 1, 5);
            check(max(abs(pir - gm.gate_impulse_rate)) <= 1e-8 * max(abs(gm.gate_impulse_rate)) && ...
                max(abs(ptr - gm.gate_time_rate)) <= 1e-10, sprintf(['integrator (C++) gated rate = MATLAB ', ...
                'sum-then-gate over 6 spheres per foot: max diff %.3g N, %.3g; (gating each sphere instead ', ...
                'would give P_gate %.4g vs %.4g N*s)'], max(abs(pir - gm.gate_impulse_rate)), ...
                max(abs(ptr - gm.gate_time_rate)), trapz(gm.time, perSphere), trapz(gm.time, gm.gate_impulse_rate)));
        end
    end

    %% 5. 지원하지 않는 조합 (결과 폴더 전에 error)
    base = struct('mocoObjectiveMode', 'minEnergySpeedFixed', 'mocoEnergyMetric', 'metabolicCoT', ...
        'mocoSpeedTarget', 1.4, 'mocoPropulsionConstraintMode', 'range', 'mocoPropulsionBounds', [30 40], ...
        'gaitMode', 'modeAsym', 'mocoTimeBound', [0.25 0.8], 'mocoDistBound', [0.2 1.5], ...
        'guessInitSto', guessPath, 'resultsDir', fullfile(workDir, 'main_errors'));
    weighted = struct('mocoObjectiveMode', 'weighted', 'mocoEffort', 1, 'mocoFinalTime', 0.03, ...
        'mocoPropulsionWeight', 1, 'gaitMode', 'modeAsym', 'mocoTimeBound', [0.25 0.8], ...
        'mocoDistBound', [0.2 1.5], 'guessInitSto', guessPath, 'resultsDir', base.resultsDir);
    bad = {
        setfield(base, 'gaitMode', 'modeSym'), 'modeSym', 'modeOff' %#ok<SFLD>
        base, 'modeWoC', 'modeWoC'
        setfield(base, 'mocoLumbarControlBound', [-1 1]), 'lumbarControlBound', 'modeOff' %#ok<SFLD>
        rmfield(base, 'guessInitSto'), 'no guess', 'modeOff'
        weighted, 'weighted propulsion goal (2 contacts per foot)', 'modeOff'};
    for k = 1:size(bad, 1)
        expectError(@() WoC_moco_main(modelFile, 1, bad{k, 3}, 'should_not_exist', bad{k, 1}), ...
            sprintf('WoC_moco_main rejects %s', bad{k, 2}));
    end
    check(~isfolder(fullfile(workDir, 'main_errors', 'should_not_exist')), ...
        sprintf('WoC_moco_main: %d unsupported combinations fail before any result folder', size(bad, 1)));
    cfg = smokeCfg(workDir, guessPath, smoke);
    expectError(@() WoC_moco_runStateFixedCases(setfield(cfg, 'gaitMode', 'modeSym')), 'runner rejects modeSym');
    expectError(@() WoC_moco_runStateFixedCases(setfield(cfg, 'lumbarControlBound', [-1 1])), ... %#ok<SFLD>
        'runner rejects lumbarControlBound');
    check(~isfolder(cfg.resultsDir) || isempty(dir(fullfile(cfg.resultsDir, 'S*'))), ...
        'runner: unsupported combinations fail before any case folder');

    %% 6. guess GRF = 6개 접촉력 수동 합
    grfDir = fullfile(workDir, 'guess_grf');
    moco_WoC_getResult(guess, grfDir, struct('modelPath', modelPath, 'prefix', 'guess', 'gaitMode', 'modeAsym'));
    report.guessGRF = compareGrf(model, fullfile(grfDir, 'guess_kinematics.sto'), ...
        fullfile(grfDir, 'guess_GRF.sto'), profile, 'guess');
    gm = moco_WoC_evalGaitMetrics(modelPath, guessPath, 1, 1, 5, struct('metabolics', false));
    check(max(abs(gm.F_ap(:) - [report.guessGRF.manual.r(:, 1); report.guessGRF.manual.l(:, 1)])) <= 1e-9, ...
        'guess: evalGaitMetrics F_ap = manual 6-sphere x-force sum per foot');
    fprintf(['    guess on the new contact model: mean vertical GRF %.4f BW, P_gate %.4g N*s, net AP impulse ', ...
             'R %.4g / L %.4g N*s (a periodic solution needs ~0)\n'], report.guessGRF.meanVerticalBW, ...
             gm.P_gate_simpson, trapz(gm.time, gm.F_ap(:, 1)), trapz(gm.time, gm.F_ap(:, 2)));

    %% 7. smoke solve
    if smoke.run
        mkdir(cfg.resultsDir);
        tic;
        summary = WoC_moco_runStateFixedCases(cfg);
        report.smokeSeconds = toc;
        report.smokeSummary = summary;
        row = summary(1, :);
        fprintf(['    smoke (mesh %d, max %d iterations, %.0f s): status %s, converged %d, iterations %g, ', ...
                 'objective %.6g, verdict "%s"\n'], cfg.meshIntervals, cfg.maxIterations, report.smokeSeconds, ...
                 row.SolverStatus, row.Converged, row.Iterations, row.Objective, row.Verdict);
        mocoDir = fullfile(char(row.ResultDir), 'result_1', 'moco_result');
        prefix = 'moco_WoC_Solution_iter01';
        if ~isfile(fullfile(mocoDir, [prefix '_kinematics.sto'])), prefix = [prefix '_unseal']; end
        check(isfile(fullfile(mocoDir, [prefix '_kinematics.sto'])) && isfile(fullfile(mocoDir, [prefix '_GRF.sto'])) && ...
            isfile(fullfile(mocoDir, [prefix '_metabolic.sto'])) && isfinite(row.E_actual) && ...
            isfinite(row.P_gate_actual) && isfinite(row.SpeedCOM_mps) && row.ObjectiveTerms == "metabolic_cot_cost", ...
            sprintf(['smoke: files %s_{kinematics,GRF,metabolic}.sto, summary E_actual %.4g J/kg/m, P_gate %.4g N*s ', ...
            '(state %.4g), v_COM %.4g m/s'], prefix, row.E_actual, row.P_gate_actual, ...
            row.PropulsionConstraintValue, row.SpeedCOM_mps));
        params = fileread(fullfile(mocoDir, 'moco_WoC_Solution_iter01_parameters.csv'));
        check(contains(params, 'model_profile,"gait2354"') && contains(params, 'SmoothSphereHalfSpaceForce_s6_l') && ...
            contains(params, 'ModOpReplaceMusclesWithDeGrooteFregly2016'), ...
            'smoke: parameters.csv records the profile, the 12 contact forces and the muscle ops');
        report.smokeGRF = compareGrf(model, fullfile(mocoDir, [prefix '_kinematics.sto']), ...
            fullfile(mocoDir, [prefix '_GRF.sto']), profile, 'smoke solution');
        check(abs(row.Indep_P_gate - row.P_gate_trapz) <= 1e-6 * max(1, abs(row.P_gate_trapz)), ...
            sprintf('smoke: P_gate from the GRF file (%.6g) = P_gate from contact forces (%.6g, trapz)', ...
            row.Indep_P_gate, row.P_gate_trapz));
    end
    fprintf('\nverify_stateFixed_gait2354: all checks passed (%s)\n', workDir);
end


function cfg = smokeCfg(workDir, guessPath, smoke)
    cfg = struct('model', 'gait2354_afo_extraContact.osim', 'objectiveMode', 'minEnergySpeedFixed', ...
        'energyMetric', 'metabolicCoT', 'speedTarget', 1.4, 'speedTol', 1e-4, 'propulsionMetric', 'impulse', ...
        'propulsionConstraintMode', 'range', 'J_targets', [], 'J_bounds', [30 40], ...
        'gaitMode', 'modeAsym', 'optMode', 'modeOff', 'speedWeight', 1, ...
        'gateSigma', 1, 'gateThreshold', 5, 'meshIntervals', smoke.mesh, 'convergenceTolerance', 1e-3, ...
        'constraintTolerance', 1e-3, 'maxIterations', smoke.maxIterations, 'propulsionTol', 1e-2, ...
        'propulsionBoundTol', 1e-2, 'energyTol', 1e-5, 'continuation', false, 'runOptimizations', true, ...
        'resultsDir', fullfile(workDir, 'results'), 'Index', 'S', 'targetSource', 'verify_stateFixed_gait2354', ...
        'timeBound', [0.25 0.8], 'distBound', [0.2 1.5], 'runTag', 'gait2354_smoke_V1p4_S1');
    cfg.guessSto = {guessPath};
end


function out = compareGrf(model, kinPath, grfPath, profile, label)
% GRF 파일의 발별 힘 = 같은 궤적에서 발당 6개 SmoothSphereHalfSpaceForce의 getSphereForce 합
    import org.opensim.modeling.*
    traj = MocoTrajectory(kinPath);
    states = StatesTrajectory.createFromStatesTable(model, traj.exportToStatesTable(), false, true);
    n = states.getSize();
    sides = {'r', profile.contactPaths.r; 'l', profile.contactPaths.l};
    [grf, labels] = readStoFile(grfPath);
    out = struct();
    worst = 0;
    for s = 1:2
        forces = cellfun(@(p) SmoothSphereHalfSpaceForce.safeDownCast(model.getComponent(p)), sides{s, 2}, ...
            'UniformOutput', false);
        manual = zeros(n, 3);
        for k = 0:n-1
            st = states.get(k);
            model.realizeVelocity(st);
            for j = 1:numel(forces)
                f = forces{j}.getSphereForce(st).get(1);
                manual(k+1, :) = manual(k+1, :) + [f.get(0), f.get(1), f.get(2)];
            end
        end
        file = grf(:, cellfun(@(a) find(strcmp(labels, ['ground_force_' sides{s, 1} '_v' a])), {'x', 'y', 'z'}));
        check(size(file, 1) == n && max(abs(grf(:, 1) - traj.getTimeMat())) < 1e-9, '', false);
        err = max(abs(file - manual), [], 1);
        worst = max(worst, max(err ./ max(1, max(abs(manual), [], 1))));
        out.manual.(sides{s, 1}) = manual;
        out.maxAbsDiff.(sides{s, 1}) = err;
    end
    t = traj.getTimeMat();
    out.meanVerticalBW = trapz(t, out.manual.r(:, 2) + out.manual.l(:, 2)) / (t(end) - t(1)) / ...
        (model.getTotalMass(states.get(0)) * 9.80665);
    check(worst <= 1e-9, sprintf(['%s: GRF file (createExternalLoadsTableForGait) = manual sum of 6 sphere ', ...
        'forces per foot; max |diff| R %s N, L %s N'], label, mat2str(out.maxAbsDiff.r, 3), mat2str(out.maxAbsDiff.l, 3)));
end


function rate = gatePerSphere(model, guess, profile, sigma, F0)
% 비교용: 접촉력마다 gate를 따로 적용한 rate (구현은 발별 합산 후 gate)
    import org.opensim.modeling.*
    states = StatesTrajectory.createFromStatesTable(model, guess.exportToStatesTable(), false, true);
    paths = [profile.contactPaths.r, profile.contactPaths.l];
    forces = cellfun(@(p) SmoothSphereHalfSpaceForce.safeDownCast(model.getComponent(p)), paths, 'UniformOutput', false);
    rate = zeros(states.getSize(), 1);
    for k = 0:states.getSize()-1
        st = states.get(k);
        model.realizeVelocity(st);
        for j = 1:numel(forces)
            fx = forces{j}.getSphereForce(st).get(1).get(0);
            rate(k+1) = rate(k+1) + fx / (1 + exp(-(fx - F0) / sigma));
        end
    end
end


function v = colMat(table, label)
    col = table.getDependentColumn(label);
    v = arrayfun(@(i) col.get(i), (0:col.size()-1)');
end


function b = bounds2(bounds)
    b = [bounds.getLower(), bounds.getUpper()];
end


function s = withDefaults(s, d)
    for f = fieldnames(d)'
        if ~isfield(s, f{1}) || isempty(s.(f{1})), s.(f{1}) = d.(f{1}); end
    end
end


function check(cond, message, printOk)
    if nargin < 3, printOk = true; end
    if ~cond
        error('verify_stateFixed_gait2354:Failed', 'FAILED: %s', message);
    end
    if printOk && ~isempty(message)
        fprintf('[ok] %s\n', message);
    end
end


function expectError(fn, message)
    try
        fn();
    catch ME
        fprintf('[ok] %s (%s)\n', message, strtok(ME.message, newline));
        return;
    end
    error('verify_stateFixed_gait2354:Failed', 'FAILED (no error): %s', message);
end


function [data, labels] = readStoFile(path)
    fid = fopen(path);
    cleaner = onCleanup(@() fclose(fid));
    line = '';
    while ~strcmp(strtrim(line), 'endheader')
        line = fgetl(fid);
    end
    labels = strsplit(strtrim(fgetl(fid)), '\t');
    data = textscan(fid, repmat('%f', 1, numel(labels)), 'CollectOutput', true);
    data = data{1};
end
