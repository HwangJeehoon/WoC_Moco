function predsim_runJRange(S, osimPath, codeDir)
% Run PredSim with the gated propulsive impulse range constraint
%   S.WoC.J_bounds(1) <= J <= S.WoC.J_bounds(2)
%   J = S.WoC.impulseScale * int [Fx_r g(Fx_r) + Fx_l g(Fx_l)] dt over the simulated phase
%   g(F) = 1 / (1 + exp(-(F - F0)/sigma)) = 0.5 + 0.5 tanh((F - F0)/(2 sigma))
%   Fx = forward ground reaction force on each foot (sum of its contact spheres),
%   F0 = S.WoC.gateThreshold, sigma = S.WoC.gateSigma.
% This is the J of run_stateFixed_gait2354.m (one gait cycle, both feet); for
% a half gait cycle, impulseScale = 2 by symmetry. The integral uses the
% same collocation quadrature as the PredSim cost.
% PredSim itself stays unmodified: run_pred_sim.m and OCP/OCP_formulation.m
% are copied to codeDir with the edits below (each must match exactly once)
% and the copies are run.
    predsim = S.misc.main_path;
    runEdits = {
        'function [varargout] = run_pred_sim(S,osim_path)', ...
        'function [varargout] = run_pred_sim_jrange(S,osim_path)'
        '    OCP_formulation(S,model_info,f_casadi);', ...
        '    OCP_formulation_jrange(S,model_info,f_casadi);'};
    ocpEdits = {
        'function [] = OCP_formulation(S,model_info,f_casadi)', ...
        'function [] = OCP_formulation_jrange(S,model_info,f_casadi)'
        'J           = 0; % Initialize cost function', ...
        sprintf('%s\n%s', 'J           = 0; % Initialize cost function', ...
            'Jprop       = 0; % WoC: gated propulsive impulse')
        '    [Tj] = F(F_ext_input);', ...
        strjoin({'    [Tj] = F(F_ext_input);'
            '    % WoC: gated propulsive impulse at this collocation point'
            '    Fx_rj = Tj(model_info.ExtFunIO.GRFs.right_total(1),1);'
            '    Fx_lj = Tj(model_info.ExtFunIO.GRFs.left_total(1),1);'
            '    Jprop = Jprop + B(j+1)*(Fx_rj*(0.5 + 0.5*tanh((Fx_rj - S.WoC.gateThreshold)/(2*S.WoC.gateSigma))) + ...'
            '        Fx_lj*(0.5 + 0.5*tanh((Fx_lj - S.WoC.gateThreshold)/(2*S.WoC.gateSigma))))*h;'}, newline)
        '        ineq_constr_distance{:}, ineq_constr_syn,J});', ...
        '        ineq_constr_distance{:}, ineq_constr_syn,J,Jprop});'
        '    coll_ineq_constr_distance{:}, coll_ineq_constr_syn,Jall] =...', ...
        '    coll_ineq_constr_distance{:}, coll_ineq_constr_syn,Jall,JpropAll] =...'
        'opti.minimize(Jall_sc);', ...
        strjoin({'opti.minimize(Jall_sc);'
            '% WoC: gated propulsive impulse range'
            'opti.subject_to(S.WoC.J_bounds(1) <= S.WoC.impulseScale*sum(JpropAll) <= S.WoC.J_bounds(2));'}, newline)};

    if ~isfolder(codeDir)
        mkdir(codeDir);
    end
    writeEdited(fullfile(predsim, 'run_pred_sim.m'), fullfile(codeDir, 'run_pred_sim_jrange.m'), runEdits);
    writeEdited(fullfile(predsim, 'OCP', 'OCP_formulation.m'), ...
        fullfile(codeDir, 'OCP_formulation_jrange.m'), ocpEdits);
    addpath(codeDir);
    rehash;
    org.opensim.modeling.Logger.setLevelString('off');   % as runPredSim does
    run_pred_sim_jrange(S, osimPath);
end


function writeEdited(source, target, edits)
    text = strrep(fileread(source), sprintf('\r\n'), newline);
    for i = 1:size(edits, 1)
        if numel(strfind(text, edits{i, 1})) ~= 1
            error('predsim_runJRange:Edit', 'Cannot apply the J range edit at "%s" in %s.', ...
                strtrim(edits{i, 1}), source);
        end
        text = strrep(text, edits{i, 1}, edits{i, 2});
    end
    fid = fopen(target, 'w');
    fprintf(fid, '%s', text);
    fclose(fid);
end
