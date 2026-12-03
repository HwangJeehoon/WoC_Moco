% Solve the MTP-on Case 40 model in OpenSim Moco and export WoC results.
% The model and the IK hot-start guess are copied from the local reference
% bundle to models/ and inputs/ on first use and loaded from there. Bounds
% and muscle parameters come from the bundle's case40_moco_inputs.json.
% Moco uses native OpenSim model dynamics.

import org.opensim.modeling.*
scriptDir = fileparts(mfilename('fullpath'));
repoRoot = fileparts(scriptDir);
addpath(genpath(fullfile(repoRoot, 'src')));

%% User settings
meshIntervals = 100;             % Number of intervals per half stride
tolerance = 1e-4;
maxIterations = 3000;
weights = struct('metabolicRate', 500, 'activation', 2000, ...
    'jointAcceleration', 50000, 'passiveTorque', 1000, ...
    'armExcitation', 1e6, 'regularization', 0.001);
resultsRoot = fullfile(repoRoot, 'results');
source = fullfile(repoRoot, 'reference', 'predictsim_mtp_case40');
sourceModelPath = fullfile(repoRoot, 'models', 'predictsim_mtp_case40', ...
    'new_model_scaled_FK_contacts.osim');
guessPath = fullfile(repoRoot, 'inputs', 'guess_init_case40_moco.sto');

%% Model, initial guess and Moco problem
% Copy the reference model folder once. Later runs use the copy as is.
sourceModelDir = fileparts(sourceModelPath);
if ~isfolder(sourceModelDir)
    copyfile(fullfile(source, 'OpenSimModel', 'new_model', 'Model'), sourceModelDir);
    fprintf('Copied the Case 40 model folder to %s\n', sourceModelDir);
end
data = jsondecode(fileread(fullfile(source, 'case40_moco_inputs.json')));
moco_WoC_loadFixedEffortPropulsionPlugin();
[model, profile] = moco_WoC_predictsimModel(sourceModelPath, data);
options = weights;
options.meshIntervals = meshIntervals;
options.tolerance = tolerance;
options.maxIterations = maxIterations;
options.guessPath = guessPath;

stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
resultDir = fullfile(resultsRoot, ['Q_case40_moco_' stamp]);
outputDir = fullfile(resultDir, 'result_1', 'moco_result');
if isfolder(resultDir)
    error('Case 40 result directory already exists: %s', resultDir);
end
mkdir(outputDir);
modelPath = fullfile(outputDir, 'case40_moco_model.osim');
model.print(modelPath);
[study, profile, goalNames] = moco_WoC_predictsimStudy(model, profile, data, options);

prefix = 'moco_WoC_Solution_iter01';
params = {
    'reference_case', data.case
    'backend', 'OpenSim Moco CasADi/IPOPT'
    'model', modelPath
    'source_model', sourceModelPath
    'source', source
    'muscle_model', profile.muscleOpsText
    'initial_guess', guessPath
    'mesh_intervals_per_half_stride', meshIntervals
    'transcription_scheme', profile.transcriptionScheme
    'tolerance', tolerance
    'max_iterations', maxIterations
    'target_speed_mps', data.targetSpeed
    };
w = struct2cell(weights);
for k = 1:numel(goalNames)
    params(end+1, :) = {['weight_' goalNames{k}], w{k}}; %#ok<SAGROW>
end
WoC_moco_saveParameters(fullfile(outputDir, [prefix '_parameters.csv']), params);
fprintf('Moco Case 40, %d intervals per half stride, %.3f m/s\n', meshIntervals, data.targetSpeed);
fprintf('Model: %s\nInitial guess: %s\n', sourceModelPath, guessPath);
fprintf('Results: %s\n', resultDir);

%% Solve and save the usual WoC trajectories and reports
solution = study.solve();
success = solution.success();
status = char(solution.getStatus());
if ~success
    warning('Case 40 did not converge (%s). Saving the last iterate.', status);
    solution.unseal();
    prefix = [prefix '_unseal'];
end

solverObjective = solution.getObjective();
numIterations = solution.getNumIterations();
solverDuration = solution.getSolverDuration();
names = solution.getObjectiveTermNames();
availableTerms = arrayfun(@(i) char(names.get(i)), 0:names.size()-1, 'UniformOutput', false);
costs = nan(numel(goalNames), 1);
for k = 1:numel(goalNames)
    if ismember(goalNames{k}, availableTerms)
        costs(k) = solution.getObjectiveTerm(goalNames{k});
    end
end
objectiveReport = [strcat('cost_', goalNames(:)), num2cell(costs)];
objectiveReport = [objectiveReport; {
    'solver_objective', solverObjective
    'objective', sum(costs)
    'solver_status', status
    'solver_success', success
    'num_iterations', numIterations
    'solver_duration_s', solverDuration
    }];
WoC_moco_saveParameters(fullfile(outputDir, [prefix '_objectiveTerms.csv']), objectiveReport);

met = moco_WoC_getResult(solution, outputDir, struct('modelPath', modelPath, ...
    'prefix', prefix, 'gaitMode', 'modeSym', 'profile', profile));
writetable(table(string(status), success, numIterations, solverObjective, ...
    met.CoT_simpson, met.v_avg, met.duration, solverDuration, ...
    'VariableNames', {'SolverStatus', 'Success', 'NumIterations', 'Objective', ...
    'CoT', 'PelvisSpeed', 'Duration_s', 'SolverDuration_s'}), ...
    fullfile(resultDir, 'summary.csv'));
fprintf('%s, %d iterations, J = %.8g, CoT = %.5g J/kg/m\n', ...
    status, numIterations, solverObjective, met.CoT_simpson);
