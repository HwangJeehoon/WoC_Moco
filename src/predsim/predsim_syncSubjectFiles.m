function predsim_syncSubjectFiles(paths, subjectName)
% PredSim writes the opensimAD external function (F_*) and the muscle
% geometry fit (<subject>_*.casadi; PredSim reuses the fit when this file
% exists, and its large *_info.mat is not needed) to
% PredSim/Subjects/<subject>. Copies are kept in
% models/predsim_<subject> so that they can be committed: they are copied
% into the subject folder before a run (then no Visual Studio or CMake is
% needed) and new files are copied back after a run.
% The F_* files of the external function are copied as one set, and only
% when the source has a DLL that the target lacks or has in an older
% version, so that the files of a failed generation are not stored.
    subjectDir = fullfile(paths.predsim, 'Subjects', subjectName);
    storeDir = fullfile(paths.repoRoot, 'models', ['predsim_' subjectName]);
    copyExternalFunction(storeDir, subjectDir);
    copyExternalFunction(subjectDir, storeDir);
    copyMissing(storeDir, subjectDir);
    copyMissing(subjectDir, storeDir);
    if isempty(dir(fullfile(subjectDir, 'F_*.dll'))) && ~isfile(fullfile(paths.opensimAD, 'main_opensimAD.m'))
        error('predsim_syncSubjectFiles:NoOpenSimAD', ['%s has no external function and opensimAD ', ...
            'is missing. In the repository folder, run\n  git submodule update --init --recursive'], subjectDir);
    end
end


function copyExternalFunction(fromDir, toDir)
    from = dir(fullfile(fromDir, 'F_*.dll'));
    to = dir(fullfile(toDir, 'F_*.dll'));
    if isempty(from) || (~isempty(to) && max([to.datenum]) >= max([from.datenum]))
        return
    end
    if ~isfolder(toDir)
        mkdir(toDir);
    end
    files = dir(fullfile(fromDir, 'F_*'));
    files = files(~[files.isdir]);
    for k = 1:numel(files)
        copyfile(fullfile(files(k).folder, files(k).name), fullfile(toDir, files(k).name));
    end
end


function copyMissing(fromDir, toDir)
% The other *.casadi files (muscle geometry fit), when the target lacks them.
    files = dir(fullfile(fromDir, '*.casadi'));
    files = files(~[files.isdir] & ~startsWith({files.name}, 'F_'));
    for k = 1:numel(files)
        target = fullfile(toDir, files(k).name);
        if ~isfile(target)
            if ~isfolder(toDir)
                mkdir(toDir);
            end
            copyfile(fullfile(files(k).folder, files(k).name), target);
        end
    end
end
