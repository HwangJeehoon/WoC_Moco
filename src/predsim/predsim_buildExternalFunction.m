function predsim_buildExternalFunction(S, osimPath)
% Run PredSim's osim2dll from a short copy of PredSim/opensimAD, so that a
% missing or outdated external function F_<model>.dll is generated there.
% runPredSim then finds a valid one in the subject folder and reuses it.
% opensimAD builds inside its own folder, and MSBuild stops with MSB6003
% (a .tlog folder it cannot find) once that build folder is longer than
% about 135 characters, as PredSim/opensimAD/buildExpressionGraph/F_<model>
% is in this repository. The copy is made once, in tempdir/predsim_oad.
% S goes through the steps of run_pred_sim and PreProcessing that come
% before osim2dll, so that the function has the outputs PredSim checks for.
    S = getDefaultSettings(S, osimPath);
    predsim = S.misc.main_path;
    addpath(fullfile(predsim, 'VariousFunctions'), fullfile(predsim, 'WearableDevices'), ...
        fullfile(predsim, 'PreProcessing'));
    S = updateExport3DPositionsVelocities(S, osimPath);
    S = finaliseOrthosisDefinitions(S, osimPath);

    root = fullfile(tempdir, 'predsim_oad');
    [~, osimName] = fileparts(osimPath);
    buildDir = fullfile(root, 'opensimAD', 'buildExternalFunction', ['F_' osimName]);
    if numel(buildDir) > 130
        error('predsim_buildExternalFunction:PathLength', ['The opensimAD build folder would be ', ...
            '%d characters long (%s), and MSBuild fails past about 135. Set the TEMP ', ...
            'environment variable to a shorter folder.'], numel(buildDir), buildDir);
    end
    % The CMakeLists.txt of buildExternalFunction is copied last.
    if ~isfile(fullfile(root, 'opensimAD', 'buildExternalFunction', 'CMakeLists.txt'))
        fprintf('Copying opensimAD to %s\n', root);
        source = fullfile(predsim, 'opensimAD');
        for d = {'utilities', 'opensimAD-install', 'InverseDynamics'}
            copyfile(fullfile(source, d{1}), fullfile(root, 'opensimAD', d{1}));
        end
        for d = {'buildExpressionGraph', 'buildExternalFunction'}
            mkdir(fullfile(root, 'opensimAD', d{1}));
            copyfile(fullfile(source, d{1}, 'CMakeLists.txt'), fullfile(root, 'opensimAD', d{1}));
        end
    end
    % generateF runs GenF.exe by its bare name, which cmd does not look for in
    % the current folder when NoDefaultCurrentDirectoryInExePath is set; the
    % copy runs .\GenF.exe instead.
    old = 'command = [''GenF.exe "'' fooPath';
    text = fileread(fullfile(predsim, 'opensimAD', 'utilities', 'generateF.m'));
    if numel(strfind(text, old)) ~= 1
        error('predsim_buildExternalFunction:GenF', 'Cannot find "%s" in opensimAD generateF.m.', old);
    end
    fid = fopen(fullfile(root, 'opensimAD', 'utilities', 'generateF.m'), 'w');
    fprintf(fid, '%s', strrep(text, old, 'command = [''.\GenF.exe "'' fooPath'));
    fclose(fid);

    here = pwd;
    restore = onCleanup(@() restoreState(here, fullfile(root, 'opensimAD', 'utilities')));
    S.misc.main_path = root;                  % osim2dll adds <main_path>/opensimAD/utilities
    S.OpenSimADOptions.verbose_mode = true;   % show the CMake and compiler output
    osim2dll(S, osimPath);
end


function restoreState(folder, utilities)
% opensimAD changes the current folder and puts its utilities on the path.
    cd(folder);
    if any(strcmpi(strsplit(path, pathsep), utilities))
        rmpath(utilities);
    end
end
