function report = verify_passive_gait2354(workDir, opts)
% verify_passive_gait2354
%
%   gait2354 passive joint torque와 4항 목적함수 (moco_WoC_gaitObjective, MocoGaitObjectiveGoal)를
%   점검한다. 결과는 workDir (기본: tempdir 아래 새 폴더)에만 쓰고 모델·inputs·결과는 바꾸지 않는다.
%   최적화는 하지 않는다 (opts.goalSolve의 0-iteration solve는 guess에서 목적함수 값만 계산한다).
%
%   1. 모델 파일과 근육 변환 후 모델: ExpressionBasedCoordinateForce가 정확히 passive force 13개,
%      각각 spec의 좌표에 붙어 있고 힘을 적용한다. ID 제외 목록에 13개가 모두 있다.
%   2. 토크 식: 13개 모두 대표 q/qdot (하한 밖, 중간, 상한 밖 x qdot -2/0/3)에서
%      force 값 = k0 exp(k1 (q - theta_u)) + k2 exp(k3 (q - theta_l)) - 0.1 qdot. knee_angle_r은 표로 출력.
%   3. 두 스크립트 (gen_guess_gait2354_stateFixed.m, run_stateFixed_gait2354.m): 같은 모델 파일, run의
%      weight = spec 기본값, gen_guess의 case 행렬 (meshTolerance n x 2, objectiveWeights n x 4)이 유효,
%      gen_guess가 안내하는 복사 대상 = run의 guess, 같은 helper (addTerms/addGoal).
%   4. main 문제 (moco_WoC_loop, mocoSkipSolve, minEnergySpeedFixed + 4항 목적함수): cost는
%      gait_objective 하나 (loop 내부 검사 포함), 기존 E cost/constraint 없음, guess의 상태/control
%      이름과 순서 = 문제의 system order / optimization control, guess 평가 값 (weight, 항별 적분,
%      cost, objective, pelvis 변위, CoT)이 setup.objectiveGuess와 저장용 표에 있다.
%   5. weight 변경: w_met x2, w_pass = 0으로 평가하면 그 두 항만 바뀌고 적분 값은 같다.
%   6. (opts.goalSolve, 기본 true) 0-iteration solve: C++ goal 값 (solution.getObjective)
%      = MATLAB 재계산 objective, weight를 바꾼 문제의 goal 값 = 첫 문제 항별 cost로 만든 기대값.
%
%   opts (선택 struct): .goalSolve (default true), .goalMesh (default 10),
%                       .guessPath (default inputs/guess_init_gait2354_stateFixed_passive.sto,
%                       없으면 _track.sto)
%   플러그인을 빌드하고 MATLAB을 새로 시작한 뒤 실행한다. 실패하면 error.

    import org.opensim.modeling.*
    repo = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    addpath(genpath(fullfile(repo, 'src')));
    if nargin < 1 || isempty(workDir)
        workDir = fullfile(tempdir, ['verify_passive_gait2354_' char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'))]);
    end
    if nargin < 2 || isempty(opts), opts = struct(); end
    opts = withDefaults(opts, struct('goalSolve', true, 'goalMesh', 10, 'guessPath', ''));
    if isfolder(workDir), error('workDir가 이미 있습니다: %s', workDir); end
    mkdir(workDir);
    previousLevel = Logger.getLevel();
    loggerCleanup = onCleanup(@() Logger.setLevel(previousLevel));
    Logger.setLevelString('error');
    report = struct('workDir', workDir);
    modelFile = 'gait2354_afo_extraContact.osim';
    modelPath = fullfile(repo, 'models', modelFile);
    toCell = @(v) arrayfun(@(k) char(v.get(k)), 0:v.size()-1, 'UniformOutput', false)';
    S = moco_WoC_gaitObjective('spec');
    profile = moco_WoC_modelProfile(modelFile);

    %% 1. passive force 13개와 좌표
    raw = Model(modelPath);
    raw.initSystem();
    [~, model] = moco_WoC_modelProcessor(modelPath, profile);
    state = model.initSystem();
    for m = {raw, model; 'model file', 'processed model'}
        names = expressionForceNames(m{1});
        check(numel(S.passive) == 13 && isempty(setxor(names, {S.passive.force})), ...
            sprintf('%s: ExpressionBasedCoordinateForce = passive force 13개 {%s}', m{2}, strjoin(names, ', ')));
    end
    forces = model.getForceSet();
    cs = model.getCoordinateSet();
    for k = 1:numel(S.passive)
        f = forces.get(S.passive(k).force);
        coordinate = char(PropertyHelper.getValueString(f.getPropertyByName('coordinate')));
        check(strcmp(coordinate, S.passive(k).coordinate) && cs.contains(coordinate) && ...
            PropertyHelper.getValueBool(f.getPropertyByName('appliesForce')), ...
            sprintf('%s: coordinate %s (spec %s), appliesForce', S.passive(k).force, coordinate, ...
            S.passive(k).coordinate), false);
    end
    fprintf('[ok] 13 passive forces on {%s} (appliesForce)\n', strjoin({S.passive.coordinate}, ', '));
    check(all(ismember({S.passive.force}, profile.idExtraExcludedForces)), ...
        'ID: passive forces are excluded (id_with/withoutAssist stay net joint moments)');

    %% 2. 토크 식 (13개, 대표 q/qdot)
    qdots = [-2, 0, 3];
    worst = 0;
    for k = 1:numel(S.passive)
        p = S.passive(k);
        coord = cs.get(p.coordinate);
        q0 = coord.getValue(state);
        qs = [p.theta(1) - 0.05, mean(p.theta), p.theta(2) + 0.02];
        table = zeros(numel(qs) * numel(qdots), 4);
        row = 0;
        for q = qs
            for qd = qdots
                coord.setValue(state, q, false);
                coord.setSpeedValue(state, qd);
                model.realizeDynamics(state);
                value = forces.get(p.force).getRecordValues(state).get(0);
                expected = p.k(1) * exp(p.k(2) * (q - p.theta(2))) + ...
                           p.k(3) * exp(p.k(4) * (q - p.theta(1))) - S.passiveDamping * qd;
                err = abs(value - expected) / max(1, abs(expected));
                worst = max(worst, err);
                row = row + 1;
                table(row, :) = [q, qd, value, expected];
            end
        end
        coord.setValue(state, q0, false);
        coord.setSpeedValue(state, 0);
        if strcmp(p.coordinate, 'knee_angle_r')
            fprintf('  knee_angle_r passive torque (k = %s, theta = %s):\n', mat2str(p.k), mat2str(p.theta));
            fprintf('    %10s %8s %16s %16s\n', 'q [rad]', 'qdot', 'model [N*m]', 'formula [N*m]');
            fprintf('    %10.4f %8.2f %16.8g %16.8g\n', table');
            report.kneeTorque = table;
        end
    end
    check(worst <= 1e-9, sprintf('torque: 13 forces x 9 (q, qdot) = formula (max relative error %.3g)', worst));

    %% 3. 두 스크립트의 모델, weight, guess 경로, helper
    genText = fileread(fullfile(repo, 'script', 'gen_guess_gait2354_stateFixed.m'));
    runText = fileread(fullfile(repo, 'script', 'run_stateFixed_gait2354.m'));
    loopText = fileread(fullfile(repo, 'src', 'moco_WoC', 'moco_WoC_loop.m'));
    wRun = scriptWeights(runText);
    check(isequal(wRun, S.defaultWeights), sprintf(['run script: weights = default ', ...
        '(met %g, act %g, acc %g, pass %g)'], wRun.metabolicRate, wRun.activation, ...
        wRun.jointAcceleration, wRun.passiveTorque));
    % gen_guess는 case 조합 (meshTolerance 행 x objectiveWeights 행)이라 run과 weight가 같을 필요는 없다.
    genMesh = scriptMatrix(genText, 'meshTolerance');
    genWeights = scriptMatrix(genText, 'objectiveWeights');
    check(size(genMesh, 2) == 2 && ~isempty(genMesh) && all(isfinite(genMesh(:))) && ...
        all(genMesh(:, 1) >= 1 & genMesh(:, 1) == round(genMesh(:, 1))) && all(genMesh(:, 2) > 0) && ...
        size(genWeights, 2) == numel(S.weightNames) && ~isempty(genWeights) && ...
        all(isfinite(genWeights(:)) & genWeights(:) >= 0), ...
        sprintf('gen_guess: meshTolerance %s x objectiveWeights %s = %d cases', mat2str(genMesh), ...
        mat2str(genWeights), size(genMesh, 1) * size(genWeights, 1)));
    runRow = cellfun(@(n) wRun.(n), S.weightNames);
    fprintf('  (info) run weights %s among gen_guess objectiveWeights rows: %d\n', mat2str(runRow), ...
        ismember(runRow, genWeights, 'rows'));
    guessName = 'guess_init_gait2354_stateFixed_passive.sto';
    check(contains(genText, ['modelFile = ''' modelFile '''']) && contains(runText, ['cfg.model = ''' modelFile '''']) && ...
        contains(genText, guessName) && contains(runText, guessName), ...
        sprintf('scripts: same model %s; gen_guess copy target = run guess (%s)', modelFile, guessName));
    helperCalls = {'moco_WoC_gaitObjective(''addTerms''', 'moco_WoC_gaitObjective(''addGoal''', ...
        'moco_WoC_gaitObjective(''check'''};
    check(all(cellfun(@(c) contains(genText, c), helperCalls)) && ...
        all(cellfun(@(c) contains(loopText, c), helperCalls(1:2))) && ...
        contains(loopText, 'checks.gaitObjective = moco_WoC_gaitObjective(''check''') && ...
        contains(runText, 'cfg.objectiveWeights = objectiveWeights'), ...
        'scripts: gen_guess and moco_WoC_loop build the cost with the same helper (addTerms/addGoal/check)');

    %% 4. main 문제 구성 (solve 없음)
    guessPath = opts.guessPath;
    if isempty(guessPath)
        guessPath = fullfile(repo, 'inputs', guessName);
        if ~isfile(guessPath)
            guessPath = fullfile(repo, 'inputs', 'guess_init_gait2354_stateFixed_track.sto');
            warning('verify_passive_gait2354:NoPassiveGuess', ['%s 가 아직 없어 warm start (_track.sto)로 ', ...
                '문제 구성을 점검합니다.'], guessName);
        end
    end
    report.guessPath = guessPath;
    moco_WoC_loadFixedEffortPropulsionPlugin();
    ctrlPath = fullfile(workDir, 'control_zero.sto');
    fid = fopen(ctrlPath, 'w');
    fprintf(fid, 'controls\nnRows=2\nnColumns=3\nendheader\ntime\tAFO_r\tAFO_l\n0\t0\t0\n100\t0\t0\n');
    fclose(fid);
    w = S.defaultWeights;
    w2 = w;
    w2.metabolicRate = 2 * w.metabolicRate;
    w2.passiveTorque = 0;
    [setup, rep] = buildProblem(workDir, 'problem_default', ctrlPath, guessPath, modelPath, w, opts.goalMesh);
    costs = toCell(rep.createCostNames());
    constraints = toCell(rep.createEndpointConstraintNames());
    energyNames = {'effort_cost', 'metabolic_cot_cost', 'effort_constraint', 'metabolic_cot_constraint'};
    check(isequal(costs, {S.goalName}) && ~any(ismember(energyNames, [costs; constraints])) && ...
        all(ismember({'average_speed_constraint', 'propulsion_constraint'}, constraints)), ...
        sprintf('problem: only cost %s; endpoint constraints {%s}', S.goalName, strjoin(constraints, ', ')));
    check(isequal(setup.objectiveWeights, w) && isequal(setup.propulsionChecks.gaitObjective.weights, ...
        cellfun(@(n) w.(n), S.weightNames)) && strcmp(setup.propulsionChecks.gaitObjective.stage, 'Acceleration'), ...
        'problem: gait_objective weights = requested, stage Acceleration (w_acc > 0)');

    systemNames = toCell(opensimSimulation.createStateVariableNamesInSystemOrder(setup.model));
    modelControls = toCell(opensimSimulation.createControlNamesFromModel(setup.model));
    prescribed = prescribedActuators(setup.model);
    integratorStates = startsWith(systemNames, '/effortPropulsion/');
    fileGuess = MocoTrajectory(guessPath);
    gs = toCell(fileGuess.getStateNames());
    gc = toCell(fileGuess.getControlNames());
    optControls = modelControls(~ismember(modelControls, prescribed));
    check(isequal(gs, systemNames(~integratorStates)) && isequal(gc, optControls) && ...
        isequal(toCell(setup.guess.getStateNames()), systemNames), sprintf(['guess: %d states = problem ', ...
        'system order without the %d integrator states (matched guess = full system order), %d controls ', ...
        '= optimization controls'], numel(gs), nnz(integratorStates), numel(gc)));
    check(~any(startsWith(systemNames, [S.componentPath '/'])), ...
        sprintf('guess: %s adds no state (guess order unchanged)', S.componentPath));

    g = setup.objectiveGuess;
    recomputed = cellfun(@(n) g.weights.(n) * g.termIntegral.(n) / g.pelvisDisplacement, S.weightNames);
    tableKeys = g.table(:, 1);
    needKeys = [strcat('weight_', S.weightNames), strcat('cost_', S.weightNames), ...
        strcat('term_integral_', S.weightNames), {'objective', 'pelvis_displacement_m', 'CoT_J_per_kg_m'}];
    check(isequal(g.weights, w) && max(abs(recomputed - cellfun(@(n) g.cost.(n), S.weightNames))) <= ...
        1e-12 * max(1, g.objective) && abs(g.objective - sum(recomputed)) <= 1e-12 * max(1, g.objective) && ...
        g.pelvisDisplacement > 0 && isfinite(g.CoT) && g.CoT > 0 && all(ismember(needKeys, tableKeys)), ...
        sprintf(['guess evaluation: weights, term integrals, cost = w*int/d, objective %.6g, d_pelvis %.4f m, ', ...
        'CoT %.4f J/kg/m in setup.objectiveGuess and the saved table'], g.objective, g.pelvisDisplacement, g.CoT));
    report.objectiveGuess = g;

    %% 5. weight 변경 -> 해당 항만 변한다 (MATLAB 평가)
    g2 = moco_WoC_gaitObjective('evaluate', setup.study, setup.model, setup.guess, w2, profile, 'guess, w2');
    same = @(a, b) abs(a - b) <= 1e-12 * max(1, abs(b));
    check(all(cellfun(@(n) same(g2.termIntegral.(n), g.termIntegral.(n)), S.weightNames)) && ...
        same(g2.cost.metabolicRate, 2 * g.cost.metabolicRate) && g2.cost.passiveTorque == 0 && ...
        same(g2.cost.activation, g.cost.activation) && same(g2.cost.jointAcceleration, g.cost.jointAcceleration), ...
        'weights: w_met x2 doubles only the metabolic cost, w_pass = 0 removes only the passive cost');

    %% 6. C++ goal 값 = MATLAB 재계산 (0-iteration solve, 최적화 없음)
    if opts.goalSolve
        [obj1, r1] = zeroIterationObjective(setup, w, profile);
        [setup2, ~] = buildProblem(workDir, 'problem_w2', ctrlPath, guessPath, modelPath, w2, opts.goalMesh);
        [obj2, r2] = zeroIterationObjective(setup2, w2, profile);
        expected2 = 2 * r1.cost.metabolicRate + r1.cost.activation + r1.cost.jointAcceleration;
        check(abs(obj1 - r1.objective) <= 1e-6 * max(1, abs(obj1)), sprintf(['goal: C++ objective %.10g = ', ...
            'MATLAB recomputation %.10g (mesh %d, initial point)'], obj1, r1.objective, opts.goalMesh));
        check(abs(obj2 - r2.objective) <= 1e-6 * max(1, abs(obj2)) && abs(obj2 - expected2) <= 1e-6 * max(1, abs(obj2)), ...
            sprintf(['goal: w_met x2, w_pass = 0 -> C++ objective %.10g = recomputation %.10g = ', ...
            '2 c_met + c_act + c_acc of the first problem %.10g'], obj2, r2.objective, expected2));
        report.goalSolve = struct('objective', obj1, 'recomputed', r1, 'objectiveW2', obj2, 'recomputedW2', r2);
    end
    fprintf('\nverify_passive_gait2354: all checks passed (workDir %s)\n', workDir);
end


function [setup, rep] = buildProblem(workDir, name, ctrlPath, guessPath, modelPath, w, mesh)
    opts = struct('mocoEffort', 0, 'mocoFinalTime', 0, 'mocoPropulsionGateSigma', 1, ...
        'mocoPropulsionGateThreshold', 5, 'gaitMode', 'modeAsym', 'mocoTimeBound', [0.25 0.8], ...
        'mocoDistBound', [0.2 1.5], 'mocoMeshIntervals', mesh, 'mocoConvergenceTolerance', 1e-4, ...
        'mocoConstraintTolerance', 1e-4, 'mocoMaxIterations', 10, 'mocoSkipSolve', true, ...
        'mocoObjectiveMode', 'minEnergySpeedFixed', 'mocoEnergyMetric', 'effort', 'mocoSpeedTarget', 1.33, ...
        'mocoPropulsionMetric', 'impulse', 'mocoPropulsionConstraintMode', 'range', ...
        'mocoPropulsionBounds', [30 50], 'mocoJointDistanceMin', [0.10 0.08], 'mocoObjectiveWeights', w);
    caseDir = fullfile(workDir, name);
    mkdir(caseDir);
    [~, setup] = moco_WoC_loop(ctrlPath, guessPath, 1, caseDir, modelPath, opts);
    rep = setup.problem.createRep();
end


function [objective, r] = zeroIterationObjective(setup, w, profile)
% IPOPT max_iter 0: 초기점 (guess를 mesh에 보간, bound 안으로 민 점)의 목적함수만 계산한다.
    setup.solver.set_optim_max_iterations(0);
    solution = setup.study.solve();
    solution.unseal();
    objective = solution.getObjective();
    r = moco_WoC_gaitObjective('evaluate', setup.study, setup.model, solution, w, profile, 'initial point');
end


function names = expressionForceNames(model)
    forces = model.getForceSet();
    names = {};
    for k = 0:forces.getSize()-1
        if strcmp(char(forces.get(k).getConcreteClassName()), 'ExpressionBasedCoordinateForce')
            names{end+1} = char(forces.get(k).getName()); %#ok<AGROW>
        end
    end
end


function paths = prescribedActuators(model)
    import org.opensim.modeling.*
    paths = {};
    controllers = model.getControllerSet();
    for k = 0:controllers.getSize()-1
        socket = controllers.get(k).getSocket('actuators');
        for i = 0:socket.getNumConnectees()-1
            paths{end+1} = char(Component.safeDownCast(socket.getConnecteeAsObject(i)).getAbsolutePathString()); %#ok<AGROW>
        end
    end
end


function w = scriptWeights(text)
% 스크립트의 'objectiveWeights.<name> = <value>;' 줄 (주석 제외)
    tokens = regexp(text, '(?m)^\s*objectiveWeights\.(\w+)\s*=\s*([-+0-9.eE]+)\s*;', 'tokens');
    w = struct();
    for k = 1:numel(tokens)
        w.(tokens{k}{1}) = str2double(tokens{k}{2});
    end
    w = moco_WoC_gaitObjective('weights', w);
end


function M = scriptMatrix(text, name)
% 스크립트의 '<name> = [ ... ];' 행렬 (여러 줄, 줄 끝 주석과 ... 허용). 없거나 숫자 행렬이 아니면 [].
    M = [];
    body = regexp(text, ['(?m)^\s*' name '\s*=\s*\[([^\]]*)\]\s*;'], 'tokens', 'once');
    if isempty(body), return; end
    lines = regexprep(strsplit(strrep(body{1}, char(13), ''), newline), '%.*$', '');   % 줄 끝 주석
    matrixText = regexprep(strjoin(lines, newline), '\.\.\.[^\n]*\n', ' ');   % ... 다음 줄은 같은 행
    values = str2num(['[' matrixText ']']); %#ok<ST2NM>  줄바꿈 = 행 구분 (MATLAB 문법)
    if isnumeric(values) && ismatrix(values), M = values; end
end


function s = withDefaults(s, d)
    f = fieldnames(d);
    for k = 1:numel(f)
        if ~isfield(s, f{k}), s.(f{k}) = d.(f{k}); end
    end
end


function check(cond, message, printOk)
    if nargin < 3, printOk = true; end
    if ~cond
        error('verify_passive_gait2354:Failed', 'FAILED: %s', message);
    end
    if printOk && ~isempty(message)
        fprintf('[ok] %s\n', message);
    end
end
