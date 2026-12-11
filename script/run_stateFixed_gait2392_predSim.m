% run_stateFixed_gait2392_predSim.m
%
% PredSim (MATLAB + CasADi) version of the minEnergySpeedFixed run of
% run_stateFixed_gait2354.m with the J range constraint:
%   minimize the 4-term objective (objectiveWeights, the PredSim cost) at a
%   fixed average speed v0, subject to J_bounds(1) <= J <= J_bounds(2), over
%   one full gait cycle (no left-right symmetry), as run_stateFixed_gait2354.m:
%   propulsionMetric 'impulse':   J = I = int [Fx_r g(Fx_r) + Fx_l g(Fx_l)] dt  [N*s]
%   propulsionMetric 'meanForce': J = I / T, T = int [g(Fx_r) + g(Fx_l)] dt     [N]
%   g(F) = 1 / (1 + exp(-(F - F0)/sigma)), Fx: forward GRF on each foot,
%   the same J as run_stateFixed_gait2354.m.
% Model and other settings: PredSim Falisse_et_al_2022 (gait2392-based,
% 92 muscles, with MTP joints) matched to predictsim_mtp Case 40
% (predsim_case40Settings), except that the full gait cycle doubles the
% Case 40 half-cycle final time bounds. The joint position bounds and the
% muscle geometry fit range come from inputs/predsim_joint_ranges.csv.
% The constraint is added by predsim_runJRange to copies of PredSim's
% run_pred_sim.m and OCP_formulation.m (PredSim itself is not modified).
% Initial guess: inputs/guess_init_gait2392_stateFixed_predSim.mot, a .mot
%   in the OpenSim 4 header (nRows, nColumns, inDegrees) that PredSim reads;
%   PredSim takes only the joint angles, of the first gait cycle.
%   It now holds the converged predictsim_mtp Case 40 (MTP muscle torque)
%   motion.mot, one gait cycle (guessCyclePercent = 100). The case40.mot of
%   a gen_guess_gait2392_stateFixed_predSim.m result can replace it, but
%   PredSim writes two gait cycles there: set guessCyclePercent = 200.
%   predsim_runJRange keeps the stride of the guess and starts from the
%   final time stride / v0, with the joint velocities scaled to match.
% Cases: every v0 with every J_bounds row (v0 in the outer loop). Each case saves to
%   <resultsRoot>/<Index><number>_stateFixed_predsim_<batch time>_V<v0>_J<lower>-<upper>[_mpf]/
%   (_mpf: meanForce):
%     solution_full.mat      PredSim's result (R, stats, setup, model_info, w_opt)
%     solution_full_log.txt  PredSim's log (IPOPT output)
%     solution.mot           time, joint positions and muscle activations of one gait
%                            cycle, 0 to 100% (as an initial guess: guessCyclePercent = 101)
%     GRF.mot                time and force, point and torque of each foot (same time axis)
%     info.csv               Parameter, Value: settings, solver status and times,
%                            objective and its terms, CoT, speed, propulsion
%   The last three come from predsim_exportResult; info.csv is first written
%   before the solve, so the settings stay when a case fails. PredSim's own
%   solution_full.mot (two gait cycles, the columns of solution.mot) is
%   deleted once solution.mot is written.
% The summary is rewritten after every case:
%   <resultsRoot>/<Index>_stateFixed_predsim_summary/<batch time>/summary.csv
% PropulsiveImpulse_Ns (I) and MeanPropulsiveForce_N (I / T) are those of the
% solution, with the quadrature of the constraint; PropulsionActual is the
% one propulsionMetric constrains, and PropulsionPass checks it against
% J_bounds within propulsionTol.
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
Index = 'PS';                   

% 4-term objective weights [metabolicRate activation jointAcceleration passiveTorque]
objectiveWeights = [500 2000 50000 1000]; % init guess [500 2000 50000 1000]

% simulation setup
meshIntervals = 100;             % mesh intervals per full gait cycle
tolerance = 1e-4;                % IPOPT tol

% stateFixed setup
v0_list = [1.0, 1.6];            % fixed average speed targets [m/s], init guess 1.33 m/s
propulsionMetric = 'impulse';    % 'impulse': J = I [N*s], init guess 31.0 N*s | 'meanForce': J = I / T [N], init guess 51.3 N
J_bounds = [20 25; 25 30; 30 35; 35 40; 40 50];       % J range rows [lower upper], one gait cycle
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% extra setup
armExcitationWeight = 1e6;
regularizationWeight = 0.001;
gateSigma = 1.0;                 % propulsion gate width sigma [N]
gateThreshold = 5.0;             % propulsion gate center F0 [N]
propulsionTol = 1e-2;            % J check tolerance [N*s or N]
mtpMuscleTorque = true;         % true adds the toe muscle torque to the MTP joints
guessPath = fullfile(repoRoot, 'inputs', 'guess_init_gait2392_stateFixed_predSim.mot');
guessCyclePercent = 100;         % gait cycle percent in guessPath: 100 one cycle, 200 a PredSim .mot (two cycles)
resultsRoot = fullfile(repoRoot, 'results');

if ~isfile(guessPath)
    error('StateFixedPredSim:NoGuess', ['%s is missing. Copy case40.mot from a ', ...
        'gen_guess_gait2392_stateFixed_predSim.m result folder to this name and set ', ...
        'guessCyclePercent = 200.'], guessPath);
end
if ~isscalar(guessCyclePercent) || ~isfinite(guessCyclePercent) || guessCyclePercent < 100
    error('StateFixedPredSim:GuessCycle', ['guessCyclePercent must be 100 or more: the guess ', ...
        'has to hold a full gait cycle.']);
end
if size(J_bounds, 2) ~= 2 || any(~isfinite(J_bounds(:))) || any(J_bounds(:, 1) > J_bounds(:, 2))
    error('StateFixedPredSim:JBounds', 'J_bounds must stack finite [lower upper] rows.');
end
if isempty(v0_list) || any(~isfinite(v0_list) | v0_list <= 0)
    error('StateFixedPredSim:Speed', 'v0_list must hold positive speeds [m/s].');
end
switch propulsionMetric
    case 'impulse'
        metricTag = '';
        metricUnit = 'N*s';
    case 'meanForce'
        metricTag = '_mpf';
        metricUnit = 'N';
    otherwise
        error('StateFixedPredSim:Metric', 'propulsionMetric must be ''impulse'' or ''meanForce''.');
end

%% Cases: v0 caseSpeed(k) (outer) x J range caseJ(k) (inner)
nJ = size(J_bounds, 1);
nCases = numel(v0_list) * nJ;
caseSpeed = repelem((1:numel(v0_list))', nJ);
caseJ = repmat((1:nJ)', numel(v0_list), 1);
fprintf('PredSim state-fixed: %d speeds x %d J ranges = %d cases (J = %s, weights %s)\n', ...
    numel(v0_list), nJ, nCases, propulsionMetric, mat2str(objectiveWeights));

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
        'PropulsiveImpulse_Ns', NaN, 'MeanPropulsiveForce_N', NaN, ...
        'PropulsionActual', NaN, 'PropulsionPass', false, 'Message', "");
    fprintf('\n===== case %d/%d: v0 %g m/s, J (%s) in %s %s =====\n', k, nCases, v0, ...
        propulsionMetric, mat2str(bounds), metricUnit);
    madeResultDir = false;   % only a folder this case made gets an info.csv on failure
    S = [];
    % Settings of this case that PredSim's S does not hold, for info.csv.
    runParams = {'script', [mfilename '.m']; 'batch_time', batchTime; 'case', k; ...
        'n_cases', nCases; 'propulsion_tol', propulsionTol};
    try
        resultDir = fullfile(resultsRoot, sprintf('%s%03d_stateFixed_predsim_%s_V%s_J%g-%g%s', Index, ...
            nextResultNumber(resultsRoot, Index), batchTime, strrep(sprintf('%g', v0), '.', 'p'), bounds, ...
            metricTag));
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
        % One full gait cycle. predsim_case40Settings gives the Case 40
        % half-cycle final time bounds [lower, upper] as [lower, 2*upper];
        % PredSim uses them as is for a full cycle, so the lower one doubles.
        S.misc.gaitmotion_type = 'FullGaitCycle';
        S.bounds.t_final.lower = 2 * S.bounds.t_final.lower;
        S.misc.forward_velocity = v0;
        S.solver.IG_selection = guessPath;
        S.solver.IG_selection_gaitCyclePercent = guessCyclePercent;
        S.WoC = struct('metric', propulsionMetric, 'J_bounds', bounds, 'gateSigma', gateSigma, ...
            'gateThreshold', gateThreshold, 'impulseScale', 1 + strcmp(S.misc.gaitmotion_type, 'HalfGaitCycle'));
        S.misc.save_folder = resultDir;
        S.misc.result_filename = 'solution_full';
        S.solver.nlpsol_options.iteration_callback = predsim_StopCallback(stopFile);
        mkdir(resultDir);
        madeResultDir = true;
        row.ResultFolder = string(resultDir);
        resultFile = fullfile(resultDir, [S.misc.result_filename '.mat']);
        predsim_exportResult(resultFile, runParams, S);   % info.csv with the settings only
        fprintf('Model: %s\nGuess: %s\nResults: %s\n', osimPath, guessPath, resultDir);

        predsim_syncSubjectFiles(paths, S.subject.name);
        predsim_buildExternalFunction(S, osimPath);
        predsim_runJRange(S, osimPath, fullfile(summaryDir, 'code'));
        predsim_syncSubjectFiles(paths, S.subject.name);   % keep a new muscle geometry fit
        row = predsim_readResult(row, resultFile, gateSigma, gateThreshold);
        if strcmp(propulsionMetric, 'meanForce')
            row.PropulsionActual = row.MeanPropulsiveForce_N;
        else
            row.PropulsionActual = row.PropulsiveImpulse_Ns;
        end
        row.PropulsionPass = row.PropulsionActual >= bounds(1) - propulsionTol && ...
            row.PropulsionActual <= bounds(2) + propulsionTol;
        fprintf('%s, %d iterations, J_obj = %.8g, I = %.5g N*s, I/T = %.5g N, v = %.4g m/s\n', ...
            row.SolverStatus, row.NumIterations, row.Objective, row.PropulsiveImpulse_Ns, ...
            row.MeanPropulsiveForce_N, row.Speed_mps);
        predsim_exportResult(resultFile, runParams, S);   % solution.mot, GRF.mot, info.csv
        predsimMot = fullfile(resultDir, [S.misc.result_filename '.mot']);
        if isfile(predsimMot)
            delete(predsimMot);   % two cycles of what solution.mot holds
        end
    catch err
        row.Message = string(regexprep(err.message, '\s+', ' '));
        warning('StateFixedPredSim:CaseFailed', 'Case %d/%d failed; continuing with the next case:\n%s', ...
            k, nCases, getReport(err, 'extended', 'hyperlinks', 'off'));
        if madeResultDir
            try
                % Whatever the result file holds, with the error in info.csv.
                predsim_exportResult(resultFile, runParams, S, row.Message);
            catch exportErr
                warning('StateFixedPredSim:ExportFailed', 'Case %d/%d: no info.csv written:\n%s', ...
                    k, nCases, exportErr.message);
            end
        end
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
fprintf('J = %s [%s]\n', propulsionMetric, metricUnit);
disp(summary(:, {'Case', 'SpeedTarget_mps', 'Speed_mps', 'PropulsionLower', 'PropulsionUpper', ...
    'PropulsionActual', 'PropulsionPass', 'PropulsiveImpulse_Ns', 'MeanPropulsiveForce_N', ...
    'SolverStatus', 'Success', 'NumIterations', 'Objective', 'CoT'}));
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
