% export_stateFixed_predSim.m
%
% Write solution.mot, GRF.mot and info.csv (predsim_exportResult) into the
% result folders of run_stateFixed_gait2392_predSim that predate them: every
% <resultsRoot>/<Index><number>_stateFixed_predsim_<batch time>_... folder with
% a result file (solution_full.mat; solution.mat or stateFixed.mat in older
% folders).
% Skipped: folders that already have info.csv (unless overwrite is true) and
% folders whose result file holds no R (a case still running, or one stopped
% before PredSim's post-processing). Files already there, such as
% stateFixed.mot, are left as they are.
% info.csv gets batch_time from the folder name. The script, case number and
% propulsion_tol of the run are not in the result file, so those rows and
% propulsion_pass are left out, unless an earlier info.csv (overwrite = true)
% has them: its script, batch_time, case, n_cases and propulsion_tol are kept.

scriptDir = fileparts(mfilename('fullpath'));
repoRoot = fileparts(scriptDir);
addpath(fullfile(repoRoot, 'src', 'predsim'), fullfile(repoRoot, 'src', 'WoC_moco'));

%% User settings
Index = 'PS';                                % result folder prefix of the run
resultsRoot = fullfile(repoRoot, 'results');
overwrite = false;                           % true rewrites folders that have info.csv

%% Export
d = dir(resultsRoot);
d = d([d.isdir]);
tokens = regexp({d.name}, ['^' Index '\d+_stateFixed_predsim_(\d{8}_\d{6})_'], 'tokens', 'once');
isResult = ~cellfun(@isempty, tokens);
d = d(isResult);
tokens = tokens(isResult);
fprintf('%d %s result folders in %s\n', numel(d), Index, resultsRoot);

written = {};
skipped = {};
failed = {};
for i = 1:numel(d)
    folder = fullfile(resultsRoot, d(i).name);
    resultFile = fullfile(folder, {'solution_full.mat', 'solution.mat', 'stateFixed.mat'});
    resultFile = resultFile(isfile(resultFile));
    if isempty(resultFile)
        skipped{end + 1} = sprintf('%s: no result file', d(i).name); %#ok<SAGROW>
        continue
    end
    resultFile = resultFile{1};
    if isfile(fullfile(folder, 'info.csv')) && ~overwrite
        skipped{end + 1} = sprintf('%s: info.csv exists', d(i).name); %#ok<SAGROW>
        continue
    end
    % R.S holds the IPOPT stop callback (casadi.Callback), which warns when
    % read without CasADi.
    warnState = warning('off', 'all');
    vars = whos('-file', resultFile);
    warning(warnState);
    if ~ismember('R', {vars.name})
        skipped{end + 1} = sprintf('%s: no R in the result file', d(i).name); %#ok<SAGROW>
        continue
    end
    try
        runParams = {'batch_time', tokens{i}{1}};
        infoPath = fullfile(folder, 'info.csv');
        if isfile(infoPath)
            runParams = keptRunParams(infoPath, runParams);
        end
        predsim_exportResult(resultFile, runParams);
        written{end + 1} = d(i).name; %#ok<SAGROW>
        fprintf('written: %s\n', d(i).name);
    catch err
        failed{end + 1} = sprintf('%s: %s', d(i).name, err.message); %#ok<SAGROW>
    end
end

fprintf('\n%d written, %d skipped, %d failed\n', numel(written), numel(skipped), numel(failed));
if ~isempty(skipped)
    fprintf('Skipped:\n%s\n', strjoin(strcat({'  '}, skipped), newline));
end
if ~isempty(failed)
    warning('ExportStateFixedPredSim:Failed', 'Failed:\n%s', strjoin(strcat({'  '}, failed), newline));
end


function runParams = keptRunParams(infoPath, runParams)
% The runParams rows that run_stateFixed_gait2392_predSim wrote to an earlier
% info.csv (predsim_exportResult), numbers as numbers; runParams (the batch
% time from the folder name) stays for a row the file does not have.
    info = readtable(infoPath, 'Format', '%q%q', 'TextType', 'string', 'Delimiter', ',');
    keys = {'script', 'batch_time', 'case', 'n_cases', 'propulsion_tol'};
    numeric = {'case', 'n_cases', 'propulsion_tol'};
    kept = cell(0, 2);
    for key = keys
        value = info.Value(info.Parameter == key{1} & info.Value ~= "");
        if isempty(value)
            row = find(strcmp(runParams(:, 1), key{1}), 1);
            if ~isempty(row)
                kept(end + 1, :) = runParams(row, :); %#ok<AGROW>
            end
            continue
        end
        if ismember(key{1}, numeric)
            kept(end + 1, :) = {key{1}, str2double(value(1))}; %#ok<AGROW>
        else
            kept(end + 1, :) = {key{1}, char(value(1))}; %#ok<AGROW>
        end
    end
    runParams = kept;
end
