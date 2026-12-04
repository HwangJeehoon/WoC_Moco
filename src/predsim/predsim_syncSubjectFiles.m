function predsim_syncSubjectFiles(paths, subjectName)
% PredSim writes the opensimAD external function (F_*) and the muscle
% geometry fit (*.mat) to PredSim/Subjects/<subject>. Copies are kept in
% models/predsim_<subject> so that they can be committed: missing files are
% copied into the subject folder before a run (then no Visual Studio or
% CMake is needed) and new files are copied back after a run.
    subjectDir = fullfile(paths.predsim, 'Subjects', subjectName);
    storeDir = fullfile(paths.repoRoot, 'models', ['predsim_' subjectName]);
    copyMissing(storeDir, subjectDir);
    copyMissing(subjectDir, storeDir);
    if isempty(dir(fullfile(subjectDir, 'F_*.dll'))) && ~isfile(fullfile(paths.opensimAD, 'main_opensimAD.m'))
        error('predsim_syncSubjectFiles:NoOpenSimAD', ['%s has no external function and opensimAD ', ...
            'is missing. In the repository folder, run\n  git submodule update --init --recursive'], subjectDir);
    end
end


function copyMissing(fromDir, toDir)
    files = [dir(fullfile(fromDir, 'F_*')); dir(fullfile(fromDir, '*.mat'))];
    files = files(~[files.isdir]);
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
