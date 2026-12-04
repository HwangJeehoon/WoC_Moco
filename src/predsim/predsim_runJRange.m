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
% symmetry. They use the same collocation quadrature as the PredSim cost,
% and are accumulated in cumulative variables, one constraint row per mesh
% interval, so that no constraint row spans the whole gait cycle.
% R.WoC.propulsiveImpulse and R.WoC.gateTime in the result file hold I and T
% of the solution, evaluated with that quadrature.
% The initial guess from a .mot file keeps its stride and gets the final
% time stride / S.misc.forward_velocity, with its joint velocities and
% accelerations scaled to that duration.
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
        '    guess = getGuess_DI_opti(S,model_info,scaling,d);', ...
        strjoin({'    guess = getGuess_DI_opti(S,model_info,scaling,d);'
            '    % WoC: keep the stride of the IG file and start from the final time'
            '    % stride / S.misc.forward_velocity, so that the guess meets the speed constraint.'
            '    % getGuess_DI_opti takes the final time from a speed table made for a'
            '    % half gait cycle, while Qdots and Qdotdots come from the time axis of'
            '    % the file: they scale with the new duration (r and r^2).'
            '    WoC_IG = getIK(S.solver.IG_selection,model_info);'
            '    WoC_nIG = round(size(WoC_IG.allfilt,1)*(50 + 50*strcmp(S.misc.gaitmotion_type,''FullGaitCycle''))/S.solver.IG_selection_gaitCyclePercent);'
            '    WoC_tIG = N*(WoC_IG.time(WoC_nIG) - WoC_IG.time(1))/(N-1); % duration of the guess on the file time axis'
            '    WoC_bf = model_info.ExtFunIO.jointi.base_forward;'
            '    WoC_stride = (guess.Qs(end,WoC_bf) - guess.Qs(1,WoC_bf))*scaling.Qs(WoC_bf);'
            '    WoC_tf0 = guess.tf;'
            '    guess.tf = WoC_stride/S.misc.forward_velocity;'
            '    WoC_r = WoC_tIG/guess.tf;'
            '    guess.Qdots = WoC_r*guess.Qdots;'
            '    guess.Qdots_col = WoC_r*guess.Qdots_col;'
            '    guess.Qdotdots = WoC_r^2*guess.Qdotdots;'
            '    guess.Qdotdots_col = WoC_r^2*guess.Qdotdots_col;'
            '    fprintf([''WoC guess: final time %.4f s (stride %.4f m / %.4g m/s; PredSim table %.4f s), '', ...'
            '        ''velocities x%.4f from the file duration %.4f s\n''], guess.tf, WoC_stride, ...'
            '        S.misc.forward_velocity, WoC_tf0, WoC_r, WoC_tIG);'}, newline)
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
            '% WoC: gated propulsion range on the impulse or the mean propulsive force.'
            '% Cumulative variables, z(1) = 0 and z(k+1) - z(k) = integral over mesh'
            '% interval k, keep each constraint row within one interval; a single row'
            '% summing all intervals, with tf in every constraint, makes the constraint'
            '% Jacobian many times slower to evaluate. They come after all PredSim'
            '% variables and start at the cumulative integrals of the initial guess.'
            'WoC_nx0 = opti.nx;'
            'WoC_init = opti.debug.value([JpropAll; TpropAll], opti.initial());'
            'WoC_Zimp = opti.variable(1,N+1);'
            'opti.set_initial(WoC_Zimp, [0, cumsum(WoC_init(1,:))]);'
            'opti.subject_to(WoC_Zimp(1) == 0);'
            'opti.subject_to(WoC_Zimp(2:end) - WoC_Zimp(1:end-1) == JpropAll);'
            'WoC_impulse = S.WoC.impulseScale*WoC_Zimp(end);'
            'if strcmp(S.WoC.metric, ''meanForce'')'
            '    WoC_Ztime = opti.variable(1,N+1);'
            '    opti.set_initial(WoC_Ztime, [0, cumsum(WoC_init(2,:))]);'
            '    opti.subject_to(WoC_Ztime(1) == 0);'
            '    opti.subject_to(WoC_Ztime(2:end) - WoC_Ztime(1:end-1) == TpropAll);'
            '    WoC_gateTime = S.WoC.impulseScale*WoC_Ztime(end);'
            '    opti.subject_to(WoC_impulse - S.WoC.J_bounds(1)*WoC_gateTime >= 0);'
            '    opti.subject_to(WoC_impulse - S.WoC.J_bounds(2)*WoC_gateTime <= 0);'
            'else'
            '    opti.subject_to(S.WoC.J_bounds(1) <= WoC_impulse <= S.WoC.J_bounds(2));'
            'end'
            'f_WoC_prop = Function(''f_WoC_prop'', {opti.x}, ...'
            '    {S.WoC.impulseScale*[sum(JpropAll); sum(TpropAll)]});'}, newline)
        'if starti - 1 ~= length(w_opt)', ...
        'if starti - 1 ~= WoC_nx0 % WoC: the cumulative variables follow'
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
