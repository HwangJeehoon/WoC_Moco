function predsim_exportResult(resultFile, runParams, S, message)
% Write the result files of a PredSim run into the folder of its result file
% (<folder>/<name>.mat, PredSim's S.misc.save_folder and result_filename):
%   solution.mot  time, joint positions (deg; m for the pelvis translations)
%                 and muscle activations of one gait cycle (the columns of
%                 PredSim's <name>.mot, PostProcess_write_motion_file, which
%                 holds two cycles). Its rows are the mesh points from 0 to
%                 100% of the cycle (R.time.mesh_GC): R holds the cycle
%                 without the last one, so the last row is the first one with
%                 pelvis_tx moved forward by the stride length. Tab-separated
%                 without PredSim's padding of the labels and numbers to 20
%                 characters and its tab at the end of every line, so other
%                 tools read the labels as they are and find no empty last
%                 column. As a PredSim initial guess, set
%                 S.solver.IG_selection_gaitCyclePercent = 101 so that PredSim
%                 leaves out the last row, as it expects.
%   GRF.mot       time and, for each foot, force, point (centre of pressure)
%                 and torque in ground on the time axis of solution.mot, with
%                 the labels and column order of Moco's GRF tables
%                 (ground_force_r_vx, ..., ground_torque_l_z). PredSim's GRM is
%                 the moment about the ground origin and its COP is zero where
%                 the vertical force is below R.ground_reaction.threshold; the
%                 torque here is the moment about the point, GRM - COP x GRF,
%                 so force, point and torque give the same load in every frame
%                 (only the vertical torque is left where the COP is set). In
%                 the last row the point moves forward by the stride length,
%                 as pelvis_tx does in solution.mot.
%   info.csv      Parameter, Value (WoC_moco_saveParameters, as Moco's
%                 *_parameters.csv): the run (result folder, runParams), its
%                 settings, then the solver (status, iterations, times), the
%                 objective (total and every term, absolute and in percent of
%                 the total) and the gait (CoT, speed, propulsion). Every value
%                 is quoted text and some hold commas; read it with
%                   readtable(f, 'Format', '%q%q', 'TextType', 'string', 'Delimiter', ',')
%                 or pandas.read_csv(f, keep_default_na=False).
% runParams: N x 2 cell {name, value} of run settings that R.S does not hold,
%   written after the result folder, e.g. {'script', ...; 'propulsion_tol', tol}.
%   With propulsion_tol, propulsion_pass checks the propulsion against the
%   J bounds as the summary does.
% S: PredSim settings, used when the result file does not hold R (before the
%   solve, or after a failure); otherwise R.S is used.
% message: text written as 'message' (an error, for example).
% Without R in the result file only info.csv is written.
    if nargin < 2 || isempty(runParams), runParams = cell(0, 2); end
    if nargin < 3, S = []; end
    if nargin < 4, message = ''; end
    if exist('WoC_moco_saveParameters', 'file') ~= 2
        addpath(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'WoC_moco'));
    end
    folder = fileparts(resultFile);
    if ~isfolder(folder)
        error('predsim_exportResult:NoFolder', 'The result folder does not exist: %s', folder);
    end

    res = struct();
    if isfile(resultFile)
        % R.S can hold the IPOPT stop callback (casadi.Callback), which warns
        % when read without CasADi; it is not used here.
        warnState = warning('off', 'all');
        restoreWarn = onCleanup(@() warning(warnState));
        vars = whos('-file', resultFile);
        vars = intersect({vars.name}, {'R', 'stats', 'model_info'});
        res = load(resultFile, vars{:});
        clear restoreWarn
    end
    hasR = isfield(res, 'R');
    if hasR
        settings = res.R.S;
    else
        settings = S;
        if isempty(message)
            if isfile(resultFile)
                message = sprintf('%s holds no R: the post-processing did not finish.', resultFile);
            else
                message = 'Written before the solve: there is no result file yet.';
            end
        end
    end

    [~, resultName] = fileparts(folder);
    params = [{'result_name', resultName; 'result_folder', folder; ...
               'saved_at', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'))}; ...
              runParams; settingsRows(settings)];
    if ~isempty(message)
        params(end + 1, :) = {'message', regexprep(char(message), '\s+', ' ')};
    end
    if isfield(res, 'stats')
        params = [params; solverRows(res.stats)];
    end
    if hasR
        params = [params; objectiveRows(res.R)];
        if isfield(res, 'stats')
            params = [params; gaitRows(resultFile, res.R, runParams)];
        end
        t = cycleTime(res.R);
        writeSolutionMot(fullfile(folder, 'solution.mot'), res.R, res.model_info, t);
        writeGrfMot(fullfile(folder, 'GRF.mot'), res.R, t);
    end
    infoPath = fullfile(folder, 'info.csv');
    checkPathLength(infoPath);
    WoC_moco_saveParameters(infoPath, params);
end


function rows = settingsRows(S)
% Run settings from PredSim's S (R.S after the solve). Missing fields are
% written empty, so results of older runs keep the same rows.
    name = getField(S, 'subject.name');
    mainPath = getField(S, 'misc.main_path');
    model = '';
    modelPath = '';
    if ~isempty(name)
        model = [name '.osim'];
        if ~isempty(mainPath)
            modelPath = fullfile(mainPath, 'Subjects', name, model);
        end
    end
    metric = char(getField(S, 'WoC.metric'));
    jBounds = getField(S, 'WoC.J_bounds');
    switch metric
        case 'impulse'
            unit = 'N*s';
            definition = ['I = impulse_scale * int [Fx_r g(Fx_r) + Fx_l g(Fx_l)] dt, ', ...
                'g(F) = 0.5 + 0.5 tanh((F - F0) / (2 sigma)), Fx: forward GRF of each foot'];
        case 'meanForce'
            unit = 'N';
            definition = ['I / T, I = impulse_scale * int [Fx_r g(Fx_r) + Fx_l g(Fx_l)] dt, ', ...
                'T = impulse_scale * int [g(Fx_r) + g(Fx_l)] dt, ', ...
                'g(F) = 0.5 + 0.5 tanh((F - F0) / (2 sigma)), Fx: forward GRF of each foot'];
        otherwise
            unit = '';
            definition = '';
    end
    % PredSim's Falisse_et_al_2022 settings set mtp_type '2022paper' (passive
    % MTP torque); predsim_case40Settings empties it to add the toe muscle torque.
    mtpType = getField(S, 'subject.mtp_type');
    rows = {
        'model', model
        'model_path', modelPath
        'predsim_git_hash', getField(S, 'misc.git.local_hash')
        'computer', getField(S, 'misc.computername')
        'external_function', getField(S, 'misc.external_function')
        'gait_motion_type', getField(S, 'misc.gaitmotion_type')
        'speed_target_mps', getField(S, 'misc.forward_velocity')
        'propulsion_metric', metric
        'propulsion_unit', unit
        'propulsion_lower', element(jBounds, 1)
        'propulsion_upper', element(jBounds, 2)
        'propulsion_definition', definition
        'gate_sigma_N', getField(S, 'WoC.gateSigma')
        'gate_threshold_N', getField(S, 'WoC.gateThreshold')
        'impulse_scale', getField(S, 'WoC.impulseScale')
        'weight_metabolic_energy', getField(S, 'weights.E')
        'exponent_metabolic_energy', getField(S, 'weights.E_exp')
        'weight_muscle_activation', getField(S, 'weights.a')
        'exponent_muscle_activation', getField(S, 'weights.a_exp')
        'weight_actuator_excitation', getField(S, 'weights.e_torqAct')
        'weight_joint_accelerations', getField(S, 'weights.q_dotdot')
        'weight_limit_torques', getField(S, 'weights.pass_torq')
        'limit_torques_include_damping', getField(S, 'weights.pass_torq_includes_damping')
        'weight_slack_controls', getField(S, 'weights.slack_ctrl')
        'mesh_intervals', getField(S, 'solver.N_meshes')
        'ipopt_tol', tenToMinus(getField(S, 'solver.tol_ipopt'))
        'ipopt_constr_viol_tol', tenToMinus(getField(S, 'solver.constr_viol_tol_ipopt'))
        'ipopt_max_iter', getField(S, 'solver.max_iter')
        'linear_solver', getField(S, 'solver.linear_solver')
        'n_threads', getField(S, 'solver.N_threads')
        'parallel_mode', getField(S, 'solver.parallel_mode')
        'final_time_bounds_s', bounds(S, 'bounds.t_final')
        'activation_bounds', bounds(S, 'bounds.activation_all_muscles')
        'mtp_type', mtpType
        'mtp_muscle_torque', ifNotEmpty(isfield(getField(S, 'subject'), 'mtp_type'), isempty(mtpType))
        'damping_coefficient_all_dofs', getField(S, 'subject.damping_coefficient_all_dofs')
        'damping_coefficient_selected_dofs', cellText(getField(S, 'subject.set_damping_coefficient_selected_dofs'))
        'stiffness_coefficient_all_dofs', getField(S, 'subject.stiffness_coefficient_all_dofs')
        'stiffness_coefficient_selected_dofs', cellText(getField(S, 'subject.set_stiffness_coefficient_selected_dofs'))
        'muscle_geometry_fit', getField(S, 'misc.msk_geom_name')
        'muscle_geometry_fit_threshold_lMT_m', getField(S, 'misc.threshold_lMT_fit')
        'muscle_geometry_fit_threshold_dM_m', getField(S, 'misc.threshold_dM_fit')
        'metabolic_model', getField(S, 'metabolicE.model')
        'metabolic_tanh_b', getField(S, 'metabolicE.tanh_b')
        'guess_file', getField(S, 'solver.IG_selection')
        'guess_cycle_percent', getField(S, 'solver.IG_selection_gaitCyclePercent')
        };
end


function rows = solverRows(stats)
% IPOPT status, final iterate and times [s] (wall clock, and CPU for the total).
    it = getField(stats, 'iterations');
    rows = {
        'solver_status', getField(stats, 'return_status')
        'solver_success', logical(getField(stats, 'success'))
        'iterations', getField(stats, 'iter_count')
        'objective_total', lastValue(it, 'obj')
        'final_inf_pr', lastValue(it, 'inf_pr')
        'final_inf_du', lastValue(it, 'inf_du')
        'time_wall_total_s', getField(stats, 't_wall_total')
        'time_proc_total_s', getField(stats, 't_proc_total')
        'time_wall_nlp_f_s', getField(stats, 't_wall_nlp_f')
        'time_wall_nlp_g_s', getField(stats, 't_wall_nlp_g')
        'time_wall_nlp_grad_f_s', getField(stats, 't_wall_nlp_grad_f')
        'time_wall_nlp_jac_g_s', getField(stats, 't_wall_nlp_jac_g')
        'time_wall_callback_s', getField(stats, 't_wall_callback_fun')
        };
end


function rows = objectiveRows(R)
% PredSim's objective terms (R.objective): absolute values, which sum to the
% IPOPT objective, then their percent of that sum.
    if ~isfield(R, 'objective')
        rows = cell(0, 2);
        return
    end
    o = R.objective;
    names = regexprep(lower(strtrim(cellstr(o.labels(:)))), '[^a-z0-9]+', '_');
    rows = [strcat('objective_abs_', names), num2cell(o.absoluteValues(:)); ...
            strcat('objective_rel_', names, '_pct'), num2cell(o.relativeValues(:))];
end


function rows = gaitRows(resultFile, R, runParams)
% Gait results: CoT, stride and speed as predsim_readResult gives them for the
% summary, PredSim's spatiotemporal values and the propulsion of the J constraint.
    warnState = warning('off', 'all');
    restoreWarn = onCleanup(@() warning(warnState));
    hasGate = isfield(R, 'S') && isfield(R.S, 'WoC') && isfield(R.S.WoC, 'gateSigma');
    if hasGate
        r = predsim_readResult(struct(), resultFile, R.S.WoC.gateSigma, R.S.WoC.gateThreshold);
    else
        r = predsim_readResult(struct(), resultFile);
    end
    clear restoreWarn
    sp = R.spatiotemp;
    rows = {
        'body_mass_kg', R.misc.body_mass
        'cot_J_per_kg_m', r.CoT
        'stride_length_m', r.StrideLength_m
        'speed_mps', r.Speed_mps
        'gait_cycle_time_s', R.time.mesh_GC(end) - R.time.mesh_GC(1)
        'stride_frequency_Hz', getField(sp, 'stride_freq')
        'stance_r_pct', getField(sp, 'stance_r')
        'swing_r_pct', getField(sp, 'swing_r')
        'stance_l_pct', getField(sp, 'stance_l')
        'swing_l_pct', getField(sp, 'swing_l')
        'double_support_pct', getField(sp, 'double_support')
        'step_width_cop_m', getField(sp, 'step_width_COP')
        };
    if hasGate
        actual = r.PropulsiveImpulse_Ns;
        if strcmp(R.S.WoC.metric, 'meanForce')
            actual = r.MeanPropulsiveForce_N;
        end
        rows = [rows; {
            'propulsive_impulse_Ns', r.PropulsiveImpulse_Ns
            'gate_time_s', r.PropulsiveImpulse_Ns / r.MeanPropulsiveForce_N
            'mean_propulsive_force_N', r.MeanPropulsiveForce_N
            'propulsion_actual', actual}];
        tolRow = find(strcmp(runParams(:, 1), 'propulsion_tol'), 1);
        if ~isempty(tolRow)
            tol = runParams{tolRow, 2};
            jBounds = R.S.WoC.J_bounds;
            rows(end + 1, :) = {'propulsion_pass', ...
                actual >= jBounds(1) - tol && actual <= jBounds(2) + tol};
        end
    end
end


function t = cycleTime(R)
% Mesh times of one gait cycle, 0 to 100%. R holds the cycle without the last
% one, which is the first mesh point a stride further on (periodicity).
    t = R.time.mesh_GC(:);
    if numel(t) ~= size(R.kinematics.Qs, 1) + 1
        error('predsim_exportResult:Size', 'R has %d rows but the gait cycle has %d times.', ...
            size(R.kinematics.Qs, 1), numel(t));
    end
end


function writeSolutionMot(path, R, model_info, t)
    q = R.kinematics.Qs([1:end, 1], :);
    iForward = model_info.ExtFunIO.jointi.base_forward;
    q(end, iForward) = q(end, iForward) + R.spatiotemp.dist_trav;
    labels = [{'time'}, model_info.ExtFunIO.coord_names.all(:)', ...
        strcat(model_info.muscle_info.muscle_names(:)', '/activation')];
    writeMot(path, labels, [t, q, R.muscles.a([1:end, 1], :)], 'yes');
end


function writeGrfMot(path, R, t)
    g = R.ground_reaction;
    shift = [R.spatiotemp.dist_trav, 0, 0];
    [Fr, Pr, Tr] = footLoad(g.GRF_r, g.COP_r, g.GRM_r, shift);
    [Fl, Pl, Tl] = footLoad(g.GRF_l, g.COP_l, g.GRM_l, shift);
    xyz = {'x', 'y', 'z'};
    labels = [{'time'}, ...
        strcat('ground_force_r_v', xyz), strcat('ground_force_r_p', xyz), ...
        strcat('ground_force_l_v', xyz), strcat('ground_force_l_p', xyz), ...
        strcat('ground_torque_r_', xyz), strcat('ground_torque_l_', xyz)];
    writeMot(path, labels, [t, Fr, Pr, Fl, Pl, Tr, Tl], 'no');
end


function [F, P, T] = footLoad(force, cop, moment, shift)
% Force, point and the torque about the point, with the first row repeated a
% stride further on to close the cycle.
    torque = moment - cross(cop, force, 2);
    F = force([1:end, 1], :);
    P = cop([1:end, 1], :);
    P(end, :) = P(end, :) + shift;
    T = torque([1:end, 1], :);
end


function writeMot(path, labels, data, inDegrees)
% OpenSim motion file with the header PredSim writes (the file name, version,
% nRows, nColumns, inDegrees), tab-separated, 10 significant digits.
    if numel(labels) ~= size(data, 2)
        error('predsim_exportResult:Labels', '%d labels for %d columns: %s', ...
            numel(labels), size(data, 2), path);
    end
    checkPathLength(path);
    [~, name, ext] = fileparts(path);
    fid = fopen(path, 'w');
    if fid < 0
        error('predsim_exportResult:Open', 'Cannot write %s', path);
    end
    closeFile = onCleanup(@() fclose(fid));
    fprintf(fid, '%s\nversion=1\nnRows=%d\nnColumns=%d\ninDegrees=%s\nendheader\n', ...
        [name ext], size(data, 1), size(data, 2), inDegrees);
    fprintf(fid, '%s\n', strjoin(labels, char(9)));
    fprintf(fid, [strjoin(repmat({'%.10g'}, 1, size(data, 2)), char(9)) '\n'], data.');
end


function checkPathLength(path)
% Windows can silently skip writing a file past MAX_PATH.
    if numel(path) >= 260
        error('predsim_exportResult:PathLength', 'The path is %d characters: %s', numel(path), path);
    end
end


function v = getField(s, path)
% s.(path) for a dotted path, or [] when a field is missing.
    v = s;
    for name = strsplit(path, '.')
        if ~isstruct(v) || ~isscalar(v) || ~isfield(v, name{1})
            v = [];
            return
        end
        v = v.(name{1});
    end
end


function v = lastValue(s, name)
    v = element(getField(s, name), 'end');
end


function v = element(x, i)
% x(i), or [] when x has no such element; i = 'end' for the last one.
    v = [];
    if strcmp(i, 'end')
        i = numel(x);
    end
    if i >= 1 && numel(x) >= i
        v = x(i);
    end
end


function v = tenToMinus(x)
% PredSim stores the IPOPT tolerances as -log10(tolerance).
    v = [];
    if ~isempty(x)
        v = 10^(-x);
    end
end


function v = bounds(S, path)
    v = [getField(S, [path '.lower']), getField(S, [path '.upper'])];
end


function v = ifNotEmpty(known, value)
    v = [];
    if known
        v = value;
    end
end


function s = cellText(c)
% {'mtp_angle', 1.9} as 'mtp_angle 1.9'.
    s = '';
    if iscell(c) && ~isempty(c)
        parts = cellfun(@(x) char(string(x)), c(:)', 'UniformOutput', false);
        s = strjoin(parts, ' ');
    end
end
