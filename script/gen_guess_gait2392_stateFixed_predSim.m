% Solve predictsim_mtp Case 40 in PredSim (MATLAB + CasADi) and keep each
% solution as an initial guess for run_stateFixed_gait2392_predSim.m.
% PredSim's Falisse_et_al_2022 model and settings are matched to Case 40 by
% predsim_case40Settings (mesh, tolerance, weights, MTP, hot start, bounds),
% except the joint position bounds and muscle geometry fit range of
% inputs/predsim_joint_ranges.csv.
% PredSim still builds its own external function (opensimAD), muscle
% geometry polynomials, hot start and NLP scaling, so the numbers are close
% to, not identical with, the Python Case 40.
%
% Cases: every row of meshTolerance with every row of objectiveWeights,
% mesh/tolerance in the outer loop (2 rows x 2 rows = 4 cases). Each case
% saves to its own folder
%   <resultsRoot>/<resultIndex><number>_case40_predsim_<batch time>_m<mesh>_t<tol>_w<met>-<act>-<acc>-<pass>/
%     case40.mat (PredSim R and stats), case40.mot (two gait cycles of kinematics)
% If a case fails, the error goes to the summary and the next case runs.
% To stop: delete script/delete_this_to_stop_optimization_<batch time>.txt.
% IPOPT stops at its next iteration (SolverStatus User_Requested_Stop),
% PredSim saves that iterate, and the remaining cases are skipped.
% The summary is rewritten after every case:
%   <resultsRoot>/<resultIndex>_case40_predsim_summary/<batch time>/summary.csv
% To use a solution as the state-fixed guess, copy its case40.mot to
%   inputs/guess_init_gait2392_stateFixed_predSim.mot and set
%   guessCyclePercent = 200 in run_stateFixed_gait2392_predSim.m (case40.mot
%   holds two gait cycles). Use a converged solution (Success in the summary).
% The first run generates the external function with opensimAD (needs
% Visual Studio C++ and CMake) and fits the muscle geometry. Both are copied
% to models/predsim_Falisse_et_al_2022; commit them so that later runs and
% other users skip that step.

scriptDir = fileparts(mfilename('fullpath'));
repoRoot = fileparts(scriptDir);
addpath(fullfile(repoRoot, 'src', 'predsim'));
paths = predsim_setup();

%% User settings
% Cases = rows of meshTolerance x rows of objectiveWeights.
% meshTolerance row: [mesh intervals per half gait cycle, tolerance]. The
%   tolerance is used for both the IPOPT convergence (tol) and constraint
%   (constr_viol_tol) tolerances. Case 40 uses [100 1e-4].
meshTolerance = [100 1e-4];
% objectiveWeights row: [metabolicRate activation jointAcceleration passiveTorque].
%   Case 40 uses [500 2000 50000 1000].
objectiveWeights = [500 2000 50000 1000];
armExcitationWeight = 1e6;       % Case 40 armExcitationTerm, same for every case
regularizationWeight = 0.001;    % Case 40 controls weight, same for every case
mtpMuscleTorque = true;         % true adds the toe muscle torque to the MTP joints (Case 40: false)
resultsRoot = fullfile(repoRoot, 'results');
resultIndex = 'PS';              % Result folder prefix

if ~ischar(resultIndex) || isempty(regexp(resultIndex, '^[A-Za-z]+$', 'once'))
    error('Case40PredSim:Index', 'resultIndex must be a prefix of letters.');
end
if ~isnumeric(meshTolerance) || ~ismatrix(meshTolerance) || isempty(meshTolerance) || ...
        size(meshTolerance, 2) ~= 2 || any(~isfinite(meshTolerance(:))) || ...
        any(meshTolerance(:, 1) < 1) || any(meshTolerance(:, 1) ~= round(meshTolerance(:, 1))) || ...
        any(meshTolerance(:, 2) <= 0)
    error('Case40PredSim:MeshTolerance', ['meshTolerance must stack [mesh intervals, tolerance] rows ', ...
        '(positive integer mesh, positive finite tolerance).']);
end
if ~isnumeric(objectiveWeights) || ~ismatrix(objectiveWeights) || isempty(objectiveWeights) || ...
        size(objectiveWeights, 2) ~= 4 || any(~isfinite(objectiveWeights(:))) || any(objectiveWeights(:) < 0)
    error('Case40PredSim:Weights', ['objectiveWeights must stack [metabolicRate activation ', ...
        'jointAcceleration passiveTorque] rows of finite non-negative values.']);
end

%% Cases: mesh/tolerance row caseMesh(k) (outer) x weight row caseWeight(k) (inner)
nWeights = size(objectiveWeights, 1);
nCases = size(meshTolerance, 1) * nWeights;
caseMesh = repelem((1:size(meshTolerance, 1))', nWeights);
caseWeight = repmat((1:nWeights)', size(meshTolerance, 1), 1);
fprintf('PredSim Case 40: %d mesh/tolerance x %d weight sets = %d cases (MTP muscle torque %d)\n', ...
    size(meshTolerance, 1), nWeights, nCases, mtpMuscleTorque);
for k = 1:nCases
    fprintf('  case %d: mesh %d, tolerance %s, weights %s\n', k, meshTolerance(caseMesh(k), 1), ...
        formatTolerance(meshTolerance(caseMesh(k), 2)), mat2str(objectiveWeights(caseWeight(k), :)));
end

resultsRoot = char(java.io.File(resultsRoot).getCanonicalPath());
batchTime = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
summaryDir = fullfile(resultsRoot, [resultIndex '_case40_predsim_summary'], batchTime);
if isfolder(summaryDir)
    error('Case40PredSim:Exists', 'Summary folder already exists: %s', summaryDir);
end
mkdir(summaryDir);
summaryPath = fullfile(summaryDir, 'summary.csv');
stopFile = predsim_createStopFile(scriptDir, batchTime);
C = struct('paths', paths, 'armExcitationWeight', armExcitationWeight, ...
    'regularizationWeight', regularizationWeight, 'mtpMuscleTorque', mtpMuscleTorque, ...
    'resultsRoot', resultsRoot, 'resultIndex', resultIndex, 'batchTime', batchTime, 'nCases', nCases, ...
    'stopFile', stopFile, 'codeDir', fullfile(summaryDir, 'code'));

%% Solve every case and keep the summary current
rows = cell(nCases, 1);
for k = 1:nCases
    rows{k} = runCase(C, k, meshTolerance(caseMesh(k), 1), meshTolerance(caseMesh(k), 2), ...
        objectiveWeights(caseWeight(k), :));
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

fprintf('\n===== PredSim Case 40 summary (%s) =====\n', summaryPath);
disp(summary(:, {'Case', 'MeshIntervals', 'Tolerance', 'W_metabolicRate', 'W_activation', ...
    'W_jointAcceleration', 'W_passiveTorque', 'SolverStatus', 'Success', 'NumIterations', ...
    'Objective', 'CoT', 'StrideLength_m', 'Speed_mps'}));
failedCases = find(strlength(summary.Message) > 0)';
if ~isempty(failedCases)
    warning('Case40PredSim:CasesFailed', 'Cases stopped by an error: %s (see Message in %s)', ...
        mat2str(failedCases), summaryPath);
end


function row = runCase(C, k, meshIntervals, tolerance, w)
% Solve and save one case. An error is kept in row.Message so that the next
% case still runs.
    row = struct('Case', k, 'MeshIntervals', meshIntervals, 'Tolerance', tolerance, ...
        'W_metabolicRate', w(1), 'W_activation', w(2), 'W_jointAcceleration', w(3), ...
        'W_passiveTorque', w(4), 'ResultFolder', "", 'SolverStatus', "", 'Success', false, ...
        'NumIterations', NaN, 'Objective', NaN, 'CoT', NaN, 'StrideLength_m', NaN, 'Speed_mps', NaN, 'Message', "");
    caseTag = sprintf('m%d_t%s_w%s', meshIntervals, formatTolerance(tolerance), ...
        strjoin(arrayfun(@(v) sprintf('%g', v), w, 'UniformOutput', false), '-'));
    fprintf('\n===== case %d/%d: mesh %d, tolerance %s (convergence = constraint), weights %s =====\n', ...
        k, C.nCases, meshIntervals, formatTolerance(tolerance), mat2str(w));
    try
        resultDir = fullfile(C.resultsRoot, sprintf('%s%03d_case40_predsim_%s_%s', C.resultIndex, ...
            nextResultNumber(C.resultsRoot, C.resultIndex), C.batchTime, caseTag));
        if isfolder(resultDir)
            error('Case40PredSim:Exists', 'Result folder already exists: %s', resultDir);
        end
        if numel(resultDir) > 200
            % Windows can silently skip writing files past MAX_PATH.
            error('Case40PredSim:PathLength', 'The result folder path is %d characters: %s', ...
                numel(resultDir), resultDir);
        end
        [S, osimPath] = predsim_case40Settings(C.paths, meshIntervals, tolerance, w, ...
            C.armExcitationWeight, C.regularizationWeight, C.mtpMuscleTorque);
        S.misc.save_folder = resultDir;
        S.misc.result_filename = 'case40';
        S.solver.nlpsol_options.iteration_callback = predsim_StopCallback(C.stopFile);
        mkdir(resultDir);
        row.ResultFolder = string(resultDir);
        fprintf('Model: %s\nResults: %s\n', osimPath, resultDir);

        predsim_syncSubjectFiles(C.paths, S.subject.name);
        predsim_buildExternalFunction(S, osimPath);
        predsim_runPredSim(S, osimPath, C.codeDir);
        predsim_syncSubjectFiles(C.paths, S.subject.name);
        row = predsim_readResult(row, fullfile(resultDir, [S.misc.result_filename '.mat']));
        fprintf('%s, %d iterations, J = %.8g, CoT = %.5g J/kg/m\n', row.SolverStatus, ...
            row.NumIterations, row.Objective, row.CoT);
    catch err
        row.Message = string(regexprep(err.message, '\s+', ' '));
        warning('Case40PredSim:CaseFailed', 'Case %d/%d failed; continuing with the next case:\n%s', ...
            k, C.nCases, getReport(err, 'extended', 'hyperlinks', 'off'));
    end
end


function s = formatTolerance(tol)
% 1e-04 or 1.5e-05, used in folder names and messages.
    s = regexprep(sprintf('%.6e', tol), '\.?0+e', 'e');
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
