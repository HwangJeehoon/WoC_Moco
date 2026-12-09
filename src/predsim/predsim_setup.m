function paths = predsim_setup()
% Put the bundled CasADi and the PredSim submodule on the MATLAB path and
% check what PredSim needs. Every PredSim script calls this first.
%   paths.repoRoot, paths.casadi, paths.predsim, paths.opensimAD
    repoRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    paths.repoRoot = repoRoot;
    paths.casadi = fullfile(repoRoot, 'script', 'casadi-3.6.7-windows64-matlab2018b');
    paths.predsim = fullfile(repoRoot, 'PredSim');
    paths.opensimAD = fullfile(paths.predsim, 'opensimAD');

    if ~ispc
        error('predsim_setup:Platform', 'The bundled CasADi and the PredSim model DLLs need Windows.');
    end
    if ~isfile(fullfile(paths.casadi, 'casadiMEX.mexw64'))
        error('predsim_setup:NoCasADi', ['CasADi 3.6.7 for MATLAB is missing at %s.\n', ...
            'It is part of the repository; pull or clone the repository again.'], paths.casadi);
    end
    addpath(paths.casadi);
    casadiVersion = char(casadi.CasadiMeta.version());
    if ~strcmp(casadiVersion, '3.6.7')
        error('predsim_setup:CasADiVersion', ['CasADi %s from %s shadows the bundled CasADi 3.6.7.\n', ...
            'Remove the other CasADi from the MATLAB path and restart MATLAB.'], ...
            casadiVersion, fileparts(which('casadiMEX')));
    end

    if ~isfile(fullfile(paths.predsim, 'run_pred_sim.m'))
        error('predsim_setup:NoPredSim', ['PredSim is missing at %s. In the repository folder, run\n', ...
            '  git submodule update --init --recursive\n', ...
            '(or clone with git clone --recurse-submodules).'], paths.predsim);
    end
    addpath(paths.predsim, fullfile(paths.predsim, 'DefaultSettings'));
    % PredSim looks for Visual Studio in getDefaultSettings on every run, even
    % when the external function DLL already exists; stop here instead of in
    % the first case of a batch.
    try
        findVisualStudioInstallation();
    catch err
        error('predsim_setup:NoVisualStudio', ['PredSim needs Visual Studio with C++ ', ...
            '(Desktop development with C++, 2022 recommended) installed under C:\\Program Files; ', ...
            'see README.md.\n%s'], err.message);
    end

    toolboxes = {'signal', 'Signal Processing Toolbox'; 'stats', 'Statistics and Machine Learning Toolbox'};
    for i = 1:size(toolboxes, 1)
        if isempty(ver(toolboxes{i, 1}))
            error('predsim_setup:NoToolbox', 'PredSim needs the %s.', toolboxes{i, 2});
        end
    end
    if exist('org.opensim.modeling.Model', 'class') ~= 8
        error('predsim_setup:NoOpenSim', ['PredSim needs the OpenSim (4.3 or later) MATLAB API. Run ', ...
            'configureOpenSim.m from <OpenSim>\\Resources\\Code\\Matlab and restart MATLAB.']);
    end
end
