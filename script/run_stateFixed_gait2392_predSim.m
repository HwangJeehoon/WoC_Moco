% run_stateFixed_gait2392_predSim.m
%
% PredSim (MATLAB + CasADi) version of the minEnergySpeedFixed run of
% run_stateFixed_gait2354.m with the J range constraint:
%   minimize the 4-term objective (objectiveWeights, the PredSim cost) at a
%   fixed average speed v0, subject to J_bounds(1) <= J <= J_bounds(2),
%   J = gated propulsive impulse of both feet over one gait cycle
%     = int [Fx_r g(Fx_r) + Fx_l g(Fx_l)] dt,  g(F) = 1 / (1 + exp(-(F - F0)/sigma)),
%   the same J as run_stateFixed_gait2354.m (Fx: forward GRF on each foot).
% Model and other settings: PredSim Falisse_et_al_2022 (gait2392-based,
% 92 muscles, with MTP joints) matched to predictsim_mtp Case 40
% (predsim_case40Settings), half gait cycle with left-right symmetry, so
% the constraint applies 2x the half-cycle impulse.
% The constraint is added by predsim_runJRange to copies of PredSim's
% run_pred_sim.m and OCP_formulation.m (PredSim itself is not modified).
% Initial guess: inputs/guess_init_gait2392_stateFixed_predSim.mot, a full
%   gait cycle .mot in the OpenSim 4 header (nRows, nColumns, inDegrees) that
%   PredSim reads; PredSim takes only the joint angles, here of the first half.
%   It now holds the converged predictsim_mtp Case 40 (MTP muscle torque)
%   motion.mot; the case40.mot of a gen_guess_gait2392_stateFixed_predSim.m
%   result can replace it as is.
% Cases: every v0 with every J_bounds row (v0 in the outer loop). Each case saves to
%   <resultsRoot>/<Index><number>_stateFixed_predsim_<batch time>_V<v0>_J<lower>-<upper>/
%     stateFixed.mat (PredSim R and stats), stateFixed.mot
% The summary is rewritten after every case:
%   <resultsRoot>/<Index>_stateFixed_predsim_summary/<batch time>/summary.csv
% PropulsionActual is J recomputed with the trapezoidal rule on the
% reconstructed gait cycle; PropulsionPass checks it against J_bounds within propulsionTol.
% To stop: delete script/delete_this_to_stop_optimization_<batch time>.txt.
% IPOPT stops at its next iteration (SolverStatus User_Requested_Stop),
% PredSim saves that iterate, and the remaining cases are skipped.

scriptDir = fileparts(mfilename('fullpath'));
repoRoot = fileparts(scriptDir);
addpath(fullfile(repoRoot, 'src', 'predsim'));
paths = predsim_setup();

%% User settings

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Result folder prefix
Index = 'PT';                   

% 4-term objective weights [metabolicRate activation jointAcceleration passiveTorque]
objectiveWeights = [500 2000 50000 1000];

% simulation setup
meshIntervals = 100;             % mesh intervals per half gait cycle
tolerance = 1e-4;                % IPOPT tol = constr_viol_tol

% stateFixed setup
v0_list = [1.2, 1.4];            % fixed average speed targets [m/s]
J_bounds = [30 50; 50 70];       % J range rows [lower upper] [N*s], one gait cycle
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% extra setup
armExcitationWeight = 1e6;
regularizationWeight = 0.001;
gateSigma = 1.0;                 % propulsion gate width sigma [N]
gateThreshold = 5.0;             % propulsion gate center F0 [N]
propulsionTol = 1e-2;            % J check tolerance [N*s]
mtpMuscleTorque = true;         % true adds the toe muscle torque to the MTP joints
guessPath = fullfile(repoRoot, 'inputs', 'guess_init_gait2392_stateFixed_predSim.mot');
resultsRoot = fullfile(repoRoot, 'results');

if ~isfile(guessPath)
    error('StateFixedPredSim:NoGuess', ['%s is missing. Copy case40.mot from a ', ...
        'gen_guess_gait2392_stateFixed_predSim.m result folder to this name.'], guessPath);
end
if size(J_bounds, 2) ~= 2 || any(~isfinite(J_bounds(:))) || any(J_bounds(:, 1) > J_bounds(:, 2))
    error('StateFixedPredSim:JBounds', 'J_bounds must stack finite [lower upper] rows.');
end
if isempty(v0_list) || any(~isfinite(v0_list) | v0_list <= 0)
    error('StateFixedPredSim:Speed', 'v0_list must hold positive speeds [m/s].');
end

%% Cases: v0 caseSpeed(k) (outer) x J range caseJ(k) (inner)
nJ = size(J_bounds, 1);
nCases = numel(v0_list) * nJ;
caseSpeed = repelem((1:numel(v0_list))', nJ);
caseJ = repmat((1:nJ)', numel(v0_list), 1);
fprintf('PredSim state-fixed: %d speeds x %d J ranges = %d cases (weights %s)\n', ...
    numel(v0_list), nJ, nCases, mat2str(objectiveWeights));

resultsRoot = char(java.io.File(resultsRoot).getCanonicalPath());
batchTime = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
summaryDir = fullfile(resultsRoot, [Index '_stateFixed_predsim_summary'], batchTime);
if isfolder(summaryDir)
    error('StateFixedPredSim:Exists', 'Summary folder already exists: %s', summaryDir);
end
mkdir(summaryDir);
summaryPath = fullfile(summaryDir, 'summary.csv');
stopFile = predsim_createStopFile(scriptDir, batchTime);

rows = cell(nCases, 1);
for k = 1:nCases
    v0 = v0_list(caseSpeed(k));
    bounds = J_bounds(caseJ(k), :);
    row = struct('Case', k, 'SpeedTarget_mps', v0, 'PropulsionLower', bounds(1), ...
        'PropulsionUpper', bounds(2), 'ResultFolder', "", 'SolverStatus', "", 'Success', false, ...
        'NumIterations', NaN, 'Objective', NaN, 'CoT', NaN, 'StrideLength_m', NaN, 'Speed_mps', NaN, ...
        'PropulsionActual', NaN, 'PropulsionPass', false, 'Message', "");
    fprintf('\n===== case %d/%d: v0 %g m/s, J in %s N*s =====\n', k, nCases, v0, mat2str(bounds));
    try
        resultDir = fullfile(resultsRoot, sprintf('%s%03d_stateFixed_predsim_%s_V%s_J%g-%g', Index, ...
            nextResultNumber(resultsRoot, Index), batchTime, strrep(sprintf('%g', v0), '.', 'p'), bounds));
        if isfolder(resultDir)
            error('StateFixedPredSim:Exists', 'Result folder already exists: %s', resultDir);
        end
        if numel(resultDir) > 200
            % Windows can silently skip writing files past MAX_PATH.
            error('StateFixedPredSim:PathLength', 'The result folder path is %d characters: %s', ...
                numel(resultDir), resultDir);
        end
        [S, osimPath] = predsim_case40Settings(paths, meshIntervals, tolerance, objectiveWeights, ...
            armExcitationWeight, regularizationWeight, mtpMuscleTorque);
        S.misc.forward_velocity = v0;
        S.solver.IG_selection = guessPath;
        S.solver.IG_selection_gaitCyclePercent = 100;
        S.WoC = struct('J_bounds', bounds, 'gateSigma', gateSigma, 'gateThreshold', gateThreshold, ...
            'impulseScale', 1 + strcmp(S.misc.gaitmotion_type, 'HalfGaitCycle'));
        S.misc.save_folder = resultDir;
        S.misc.result_filename = 'stateFixed';
        S.solver.nlpsol_options.iteration_callback = predsim_StopCallback(stopFile);
        mkdir(resultDir);
        row.ResultFolder = string(resultDir);
        fprintf('Model: %s\nGuess: %s\nResults: %s\n', osimPath, guessPath, resultDir);

        predsim_syncSubjectFiles(paths, S.subject.name);
        predsim_buildExternalFunction(S, osimPath);
        predsim_runJRange(S, osimPath, fullfile(summaryDir, 'code'));
        row = predsim_readResult(row, fullfile(resultDir, [S.misc.result_filename '.mat']), ...
            gateSigma, gateThreshold);
        row.PropulsionPass = row.PropulsionActual >= bounds(1) - propulsionTol && ...
            row.PropulsionActual <= bounds(2) + propulsionTol;
        fprintf('%s, %d iterations, J_obj = %.8g, J = %.5g N*s, v = %.4g m/s\n', row.SolverStatus, ...
            row.NumIterations, row.Objective, row.PropulsionActual, row.Speed_mps);
    catch err
        row.Message = string(regexprep(err.message, '\s+', ' '));
        warning('StateFixedPredSim:CaseFailed', 'Case %d/%d failed; continuing with the next case:\n%s', ...
            k, nCases, getReport(err, 'extended', 'hyperlinks', 'off'));
    end
    rows{k} = row;
    summary = struct2table([rows{1:k}], 'AsArray', true);
    writetable(summary, summaryPath);
    if ~isfile(stopFile)
        fprintf('\nThe stop file was deleted: stopped after case %d of %d.\n', k, nCases);
        break
    end
end
if isfile(stopFile)
    delete(stopFile);
end

fprintf('\n===== PredSim state-fixed summary (%s) =====\n', summaryPath);
disp(summary(:, {'Case', 'SpeedTarget_mps', 'Speed_mps', 'PropulsionLower', 'PropulsionUpper', ...
    'PropulsionActual', 'PropulsionPass', 'SolverStatus', 'Success', 'NumIterations', 'Objective', 'CoT'}));
failedCases = find(strlength(summary.Message) > 0)';
if ~isempty(failedCases)
    warning('StateFixedPredSim:CasesFailed', 'Cases stopped by an error: %s (see Message in %s)', ...
        mat2str(failedCases), summaryPath);
end


function n = nextResultNumber(resultsRoot, prefix)
% One more than the largest <prefix><number>_ folder in resultsRoot.
    n = 1;
    if ~isfolder(resultsRoot), return; end
    d = dir(resultsRoot);
    d = d([d.isdir]);
    tokens = regexp({d.name}, ['^' prefix '(\d+)_'], 'tokens', 'once');
    numbers = cellfun(@(t) str2double(t{1}), tokens(~cellfun(@isempty, tokens)));
    if ~isempty(numbers)
        n = max(numbers) + 1;
    end
end
