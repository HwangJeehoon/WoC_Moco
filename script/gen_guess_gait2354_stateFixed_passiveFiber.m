% Solve the MTP-on Case 40 model in OpenSim Moco and export WoC results.
% The model and the IK hot-start guess are copied from the local reference
% bundle to models/ and inputs/ on first use and loaded from there. Bounds
% and muscle parameters come from the bundle's case40_moco_inputs.json.
% Moco uses native OpenSim model dynamics.
%
% Cases: every row of meshTolerance with every row of objectiveWeights,
% mesh/tolerance in the outer loop (2 rows x 2 rows = 4 cases). Each case
% starts from the same model and guess and saves to its own folder
%   <resultsRoot>/<resultIndex><number>_case40_moco_<batch time>_m<mesh>_t<tol>_w<met>-<act>-<acc>-<pass>/
% If a case fails, the error goes to the summary and the next case runs.
% The summary is rewritten after every case:
%   <resultsRoot>/<resultIndex>_case40_moco_summary/<batch time>/summary.csv

import org.opensim.modeling.*
scriptDir = fileparts(mfilename('fullpath'));
repoRoot = fileparts(scriptDir);
addpath(genpath(fullfile(repoRoot, 'src')));

%% User settings
% Cases = rows of meshTolerance x rows of objectiveWeights.
% meshTolerance row: [mesh intervals per half stride, tolerance]. The
%   tolerance is used for both the convergence and constraint tolerances.
%   Case 40 uses [100 1e-4].
meshTolerance = [100 1e-4];
% objectiveWeights row: [metabolicRate activation jointAcceleration passiveTorque].
%   Case 40 uses [500 2000 50000 1000].
objectiveWeights = [500 2000 50000 1000];
armExcitationWeight = 1e6;       % Case 40 armExcitationTerm, same for every case
regularizationWeight = 0.001;    % Case 40 controls weight, same for every case
maxIterations = 3000;
resultsRoot = fullfile(repoRoot, 'results');
resultIndex = 'Q';               % Result folder prefix
source = fullfile(repoRoot, 'reference', 'predictsim_mtp_case40');
sourceModelPath = fullfile(repoRoot, 'models', 'predictsim_mtp_case40', ...
    'new_model_scaled_FK_contacts.osim');
guessPath = fullfile(repoRoot, 'inputs', 'guess_init_case40_moco.sto');

if ~ischar(resultIndex) || isempty(regexp(resultIndex, '^[A-Za-z]+$', 'once'))
    error('Case40:Index', 'resultIndex must be a prefix of letters.');
end
if ~isnumeric(meshTolerance) || ~ismatrix(meshTolerance) || isempty(meshTolerance) || ...
        size(meshTolerance, 2) ~= 2 || any(~isfinite(meshTolerance(:))) || ...
        any(meshTolerance(:, 1) < 1) || any(meshTolerance(:, 1) ~= round(meshTolerance(:, 1))) || ...
        any(meshTolerance(:, 2) <= 0)
    error('Case40:MeshTolerance', ['meshTolerance must stack [mesh intervals, tolerance] rows ', ...
        '(positive integer mesh, positive finite tolerance).']);
end
if ~isnumeric(objectiveWeights) || ~ismatrix(objectiveWeights) || isempty(objectiveWeights) || ...
        size(objectiveWeights, 2) ~= 4 || any(~isfinite(objectiveWeights(:))) || any(objectiveWeights(:) < 0)
    error('Case40:Weights', ['objectiveWeights must stack [metabolicRate activation ', ...
        'jointAcceleration passiveTorque] rows of finite non-negative values.']);
end

%% Cases: mesh/tolerance row caseMesh(k) (outer) x weight row caseWeight(k) (inner)
nWeights = size(objectiveWeights, 1);
nCases = size(meshTolerance, 1) * nWeights;
caseMesh = repelem((1:size(meshTolerance, 1))', nWeights);
caseWeight = repmat((1:nWeights)', size(meshTolerance, 1), 1);
fprintf('Moco Case 40: %d mesh/tolerance x %d weight sets = %d cases\n', ...
    size(meshTolerance, 1), nWeights, nCases);
for k = 1:nCases
    fprintf('  case %d: mesh %d, tolerance %s, weights %s\n', k, meshTolerance(caseMesh(k), 1), ...
        formatTolerance(meshTolerance(caseMesh(k), 2)), mat2str(objectiveWeights(caseWeight(k), :)));
end

%% Model folder, problem data and summary
% Copy the reference model folder once. Later runs use the copy as is.
sourceModelDir = fileparts(sourceModelPath);
if ~isfolder(sourceModelDir)
    copyfile(fullfile(source, 'OpenSimModel', 'new_model', 'Model'), sourceModelDir);
    fprintf('Copied the Case 40 model folder to %s\n', sourceModelDir);
end
data = jsondecode(fileread(fullfile(source, 'case40_moco_inputs.json')));
moco_WoC_loadFixedEffortPropulsionPlugin();
fprintf('Model: %s\nInitial guess: %s\n', sourceModelPath, guessPath);

resultsRoot = char(java.io.File(resultsRoot).getCanonicalPath());
batchTime = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
summaryDir = fullfile(resultsRoot, [resultIndex '_case40_moco_summary'], batchTime);
if isfolder(summaryDir)
    error('Case40:Exists', 'Summary folder already exists: %s', summaryDir);
end
mkdir(summaryDir);
summaryPath = fullfile(summaryDir, 'summary.csv');
C = struct('data', data, 'source', source, 'sourceModelPath', sourceModelPath, ...
    'guessPath', guessPath, 'armExcitationWeight', armExcitationWeight, ...
    'regularizationWeight', regularizationWeight, 'maxIterations', maxIterations, ...
    'resultsRoot', resultsRoot, 'resultIndex', resultIndex, 'batchTime', batchTime, ...
    'nCases', nCases, 'summaryPath', summaryPath, ...
    'grid', sprintf('meshTolerance %s x objectiveWeights %s = %d cases', ...
        mat2str(meshTolerance), mat2str(objectiveWeights), nCases));

%% Solve every case and keep the summary current
rows = cell(nCases, 1);
for k = 1:nCases
    rows{k} = runCase(C, k, meshTolerance(caseMesh(k), 1), meshTolerance(caseMesh(k), 2), ...
        objectiveWeights(caseWeight(k), :));
    summary = struct2table([rows{1:k}], 'AsArray', true);
    writetable(summary, summaryPath);
end

fprintf('\n===== Moco Case 40 summary (%s) =====\n', summaryPath);
disp(summary(:, {'Case', 'MeshIntervals', 'Tolerance', 'W_metabolicRate', 'W_activation', ...
    'W_jointAcceleration', 'W_passiveTorque', 'SolverStatus', 'Success', 'NumIterations', ...
    'Objective', 'CoT', 'PelvisSpeed', 'Duration_s'}));
failedCases = find(strlength(summary.Message) > 0)';
if ~isempty(failedCases)
    warning('Case40:CasesFailed', 'Cases stopped by an error: %s (see Message in %s)', ...
        mat2str(failedCases), summaryPath);
end


function row = runCase(C, k, meshIntervals, tolerance, w)
% Build, solve and save one case. An error is kept in row.Message so that
% the next case still runs.
    import org.opensim.modeling.*
    row = struct('Case', k, 'MeshIntervals', meshIntervals, 'Tolerance', tolerance, ...
        'W_metabolicRate', w(1), 'W_activation', w(2), 'W_jointAcceleration', w(3), ...
        'W_passiveTorque', w(4), 'ResultFolder', "", 'SolverStatus', "", 'Success', false, ...
        'NumIterations', NaN, 'Objective', NaN, 'CoT', NaN, 'PelvisSpeed', NaN, ...
        'Duration_s', NaN, 'SolverDuration_s', NaN, 'Message', "");
    caseTag = sprintf('m%d_t%s_w%s', meshIntervals, formatTolerance(tolerance), ...
        strjoin(arrayfun(@(v) sprintf('%g', v), w, 'UniformOutput', false), '-'));
    fprintf('\n===== case %d/%d: mesh %d, tolerance %s (convergence = constraint), weights %s =====\n', ...
        k, C.nCases, meshIntervals, formatTolerance(tolerance), mat2str(w));
    try
        % Same order as the goals of moco_WoC_predictsimStudy.
        weights = struct('metabolicRate', w(1), 'activation', w(2), ...
            'jointAcceleration', w(3), 'passiveTorque', w(4), ...
            'armExcitation', C.armExcitationWeight, 'regularization', C.regularizationWeight);
        options = weights;
        options.meshIntervals = meshIntervals;
        options.tolerance = tolerance;
        options.maxIterations = C.maxIterations;
        options.guessPath = C.guessPath;

        resultName = sprintf('%s%03d_case40_moco_%s_%s', C.resultIndex, ...
            nextResultNumber(C.resultsRoot, C.resultIndex), C.batchTime, caseTag);
        resultDir = fullfile(C.resultsRoot, resultName);
        if isfolder(resultDir)
            error('Case40:Exists', 'Result folder already exists: %s', resultDir);
        end
        outputDir = fullfile(resultDir, 'result_1', 'moco_result');
        prefix = 'moco_WoC_Solution_iter01';
        longestPath = fullfile(outputDir, [prefix '_unseal_kinematics_half.sto']);
        if numel(longestPath) >= 260
            % Windows can silently skip writing files past MAX_PATH.
            error('Case40:PathLength', 'Result paths reach %d characters: %s', ...
                numel(longestPath), longestPath);
        end
        mkdir(outputDir);
        row.ResultFolder = string(resultDir);

        % The study adds the objective terms to the model, so every case
        % builds its own model.
        [model, profile] = moco_WoC_predictsimModel(C.sourceModelPath, C.data);
        modelPath = fullfile(outputDir, 'case40_moco_model.osim');
        model.print(modelPath);
        [study, profile, goalNames] = moco_WoC_predictsimStudy(model, profile, C.data, options);

        params = {
            'reference_case', C.data.case
            'backend', 'OpenSim Moco CasADi/IPOPT'
            'model', modelPath
            'source_model', C.sourceModelPath
            'source', C.source
            'muscle_model', profile.muscleOpsText
            'initial_guess', C.guessPath
            'batch_case', sprintf('%d/%d', k, C.nCases)
            'batch_grid', C.grid
            'batch_summary', C.summaryPath
            'mesh_intervals_per_half_stride', meshIntervals
            'transcription_scheme', profile.transcriptionScheme
            'convergence_tolerance', tolerance
            'constraint_tolerance', tolerance
            'max_iterations', C.maxIterations
            'target_speed_mps', C.data.targetSpeed
            };
        weightValues = struct2cell(weights);
        for i = 1:numel(goalNames)
            params(end+1, :) = {['weight_' goalNames{i}], weightValues{i}}; %#ok<AGROW>
        end
        WoC_moco_saveParameters(fullfile(outputDir, [prefix '_parameters.csv']), params);
        fprintf('Results: %s\n', resultDir);

        solution = study.solve();
        success = solution.success();
        status = char(solution.getStatus());
        row.SolverStatus = string(status);
        row.Success = logical(success);
        if ~success
            warning('Case40:NotConverged', 'Case %d/%d did not converge (%s). Saving the last iterate.', ...
                k, C.nCases, status);
            solution.unseal();
            prefix = [prefix '_unseal'];
        end

        solverObjective = solution.getObjective();
        row.NumIterations = solution.getNumIterations();
        row.SolverDuration_s = solution.getSolverDuration();
        row.Objective = solverObjective;
        names = solution.getObjectiveTermNames();
        availableTerms = arrayfun(@(i) char(names.get(i)), 0:names.size()-1, 'UniformOutput', false);
        costs = nan(numel(goalNames), 1);
        for i = 1:numel(goalNames)
            if ismember(goalNames{i}, availableTerms)
                costs(i) = solution.getObjectiveTerm(goalNames{i});
            end
        end
        objectiveReport = [strcat('cost_', goalNames(:)), num2cell(costs)];
        objectiveReport = [objectiveReport; {
            'solver_objective', solverObjective
            'objective', sum(costs)
            'solver_status', status
            'solver_success', success
            'num_iterations', row.NumIterations
            'solver_duration_s', row.SolverDuration_s
            }];
        WoC_moco_saveParameters(fullfile(outputDir, [prefix '_objectiveTerms.csv']), objectiveReport);

        met = moco_WoC_getResult(solution, outputDir, struct('modelPath', modelPath, ...
            'prefix', prefix, 'gaitMode', 'modeSym', 'profile', profile));
        row.CoT = met.CoT_simpson;
        row.PelvisSpeed = met.v_avg;
        row.Duration_s = met.duration;
        fprintf('%s, %d iterations, J = %.8g, CoT = %.5g J/kg/m\n', ...
            status, row.NumIterations, solverObjective, met.CoT_simpson);
    catch err
        row.Message = string(regexprep(err.message, '\s+', ' '));
        warning('Case40:CaseFailed', 'Case %d/%d failed; continuing with the next case:\n%s', ...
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
    entries = dir(resultsRoot);
    names = {entries([entries.isdir]).name};
    tokens = regexpi(names, ['^' regexptranslate('escape', prefix) '(\d+)_'], 'tokens', 'once');
    tokens = tokens(~cellfun(@isempty, tokens));
    if ~isempty(tokens)
        n = max(cellfun(@(t) str2double(t{1}), tokens)) + 1;
    end
end
