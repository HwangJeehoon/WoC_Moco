function predsim_runJRange(S, osimPath, codeDir)
% Run PredSim with a gated propulsion range constraint on one gait cycle:
%   I = S.WoC.impulseScale * int [Fx_r g(Fx_r) + Fx_l g(Fx_l)] dt   gated propulsive impulse [N*s]
%   T = S.WoC.impulseScale * int [g(Fx_r) + g(Fx_l)] dt              gate time [s]
%   S.WoC.metric = 'impulse':    S.WoC.J_bounds(1) <= I <= S.WoC.J_bounds(2)
%   S.WoC.metric = 'meanForce':  S.WoC.J_bounds(1) <= I / T <= S.WoC.J_bounds(2)  [N],
%                                imposed as J_bounds(1)*T <= I <= J_bounds(2)*T (T > 0)
%   g(F) = 1 / (1 + exp(-(F - F0)/sigma)) = 0.5 + 0.5 tanh((F - F0)/(2 sigma))
%   Fx = forward ground reaction force on each foot (sum of its contact spheres),
%   F0 = S.WoC.gateThreshold, sigma = S.WoC.gateSigma.
% These are the impulse and mean propulsive force (Iplus / Tplus) of
% run_stateFixed_gait2354.m. The integrals run over the simulated phase:
% impulseScale = 1 for a full gait cycle, 2 for a half gait cycle by
% symmetry. They use the same collocation quadrature as the PredSim cost.
% R.WoC.propulsiveImpulse and R.WoC.gateTime in the result file hold I and T
% of the solution, evaluated with that quadrature.
% PredSim itself stays unmodified: run_pred_sim.m and OCP/OCP_formulation.m
% are copied to codeDir with the edits below (each must match exactly once)
% and the copies are run.
    if ~ismember(S.WoC.metric, {'impulse', 'meanForce'})
        error('predsim_runJRange:Metric', 'S.WoC.metric must be ''impulse'' or ''meanForce''.');
    end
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
        strjoin({'J           = 0; % Initialize cost function'
            'Jprop       = 0; % WoC: gated propulsive impulse'
            'Tprop       = 0; % WoC: gate time'}, newline)
        '    [Tj] = F(F_ext_input);', ...
        strjoin({'    [Tj] = F(F_ext_input);'
            '    % WoC: gated propulsive impulse and gate time at this collocation point'
            '    Fx_rj = Tj(model_info.ExtFunIO.GRFs.right_total(1),1);'
            '    Fx_lj = Tj(model_info.ExtFunIO.GRFs.left_total(1),1);'
            '    g_rj = 0.5 + 0.5*tanh((Fx_rj - S.WoC.gateThreshold)/(2*S.WoC.gateSigma));'
            '    g_lj = 0.5 + 0.5*tanh((Fx_lj - S.WoC.gateThreshold)/(2*S.WoC.gateSigma));'
            '    Jprop = Jprop + B(j+1)*(Fx_rj*g_rj + Fx_lj*g_lj)*h;'
            '    Tprop = Tprop + B(j+1)*(g_rj + g_lj)*h;'}, newline)
        '        ineq_constr_distance{:}, ineq_constr_syn,J});', ...
        '        ineq_constr_distance{:}, ineq_constr_syn,J,Jprop,Tprop});'
        '    coll_ineq_constr_distance{:}, coll_ineq_constr_syn,Jall] =...', ...
        '    coll_ineq_constr_distance{:}, coll_ineq_constr_syn,Jall,JpropAll,TpropAll] =...'
        'opti.minimize(Jall_sc);', ...
        strjoin({'opti.minimize(Jall_sc);'
            '% WoC: gated propulsion range on the impulse or the mean propulsive force'
            'WoC_impulse = S.WoC.impulseScale*sum(JpropAll);'
            'WoC_gateTime = S.WoC.impulseScale*sum(TpropAll);'
            'if strcmp(S.WoC.metric, ''meanForce'')'
            '    opti.subject_to(WoC_impulse - S.WoC.J_bounds(1)*WoC_gateTime >= 0);'
            '    opti.subject_to(WoC_impulse - S.WoC.J_bounds(2)*WoC_gateTime <= 0);'
            'else'
            '    opti.subject_to(S.WoC.J_bounds(1) <= WoC_impulse <= S.WoC.J_bounds(2));'
            'end'
            'f_WoC_prop = Function(''f_WoC_prop'', {opti.x}, {[WoC_impulse; WoC_gateTime]});'}, newline)
        'R.time.mesh_GC = t_mesh_GC;', ...
        strjoin({'R.time.mesh_GC = t_mesh_GC;'
            '% WoC: impulse [N*s] and gate time [s] of the solution over one gait cycle'
            'WoC_prop = full(f_WoC_prop(w_opt));'
            'R.WoC.propulsiveImpulse = WoC_prop(1);'
            'R.WoC.gateTime = WoC_prop(2);'}, newline)};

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
