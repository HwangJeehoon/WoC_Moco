function predsim_buildExternalFunction(S, osimPath)
% Generate PredSim's external function F_<model>.dll with opensimAD from a
% short temporary copy of PredSim/opensimAD, if the subject folder does not
% have it yet; runPredSim then finds and reuses it.
% opensimAD builds inside its own folder, and MSBuild stops with MSB6003
% (a .tlog folder it cannot find) once that build folder is longer than
% about 135 characters, as PredSim/opensimAD/buildExpressionGraph/F_<model>
% is in this repository. The copy goes to tempdir/oad<time> and is kept.
    S = getDefaultSettings(S, osimPath);
    [~, osimName] = fileparts(osimPath);
    name = ['F_' osimName];
    if isfile(fullfile(S.misc.subject_path, [name '.dll'])) && ...
            isfile(fullfile(S.misc.subject_path, [name '_IO.mat']))
        return
    end

    source = fullfile(S.misc.main_path, 'opensimAD');
    root = fullfile(tempdir, ['oad' char(datetime('now', 'Format', 'yyMMddHHmmss'))]);
    buildDir = fullfile(root, 'opensimAD', 'buildExternalFunction', name);
    if numel(buildDir) > 130
        error('predsim_buildExternalFunction:PathLength', ['The opensimAD build folder would be ', ...
            '%d characters long (%s), and MSBuild fails past about 135. Set the TEMP ', ...
            'environment variable to a shorter folder.'], numel(buildDir), buildDir);
    end
    for d = {'utilities', 'opensimAD-install', 'InverseDynamics'}
        copyfile(fullfile(source, d{1}), fullfile(root, 'opensimAD', d{1}));
    end
    for d = {'buildExpressionGraph', 'buildExternalFunction'}
        mkdir(fullfile(root, 'opensimAD', d{1}));
        copyfile(fullfile(source, d{1}, 'CMakeLists.txt'), fullfile(root, 'opensimAD', d{1}));
    end

    fprintf('Generating %s with opensimAD in %s\n', name, root);
    addpath(fullfile(S.misc.main_path, 'PreProcessing'));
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
