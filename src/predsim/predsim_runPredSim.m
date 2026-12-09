function predsim_runPredSim(S, osimPath, codeDir)
% Run PredSim as its runPredSim does, from a copy of run_pred_sim.m in
% codeDir with the edits of predsim_runPredSimEdits (the muscle geometry
% fit name ends in predsim_fitTag). PredSim itself stays unmodified.
    if ~isfolder(codeDir)
        mkdir(codeDir);
    end
    predsim_writeEdited(fullfile(S.misc.main_path, 'run_pred_sim.m'), ...
        fullfile(codeDir, 'run_pred_sim_woc.m'), predsim_runPredSimEdits('run_pred_sim_woc'));
    addpath(codeDir);
    rehash;
    org.opensim.modeling.Logger.setLevelString('off');   % as runPredSim does
    run_pred_sim_woc(S, osimPath);
end
