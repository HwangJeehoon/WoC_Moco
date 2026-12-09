function [S, osimPath] = predsim_case40Settings(paths, meshIntervals, tolerance, w, ...
        armExcitationWeight, regularizationWeight, mtpMuscleTorque)
% PredSim settings for predictsim_mtp Case 40 (Falisse et al. 2022 MTP model,
% 1.33 m/s, half gait cycle), matched to Case 40 where PredSim allows it:
%   model      PredSim Falisse_et_al_2022.osim (gait2392-based, 92 muscles,
%              MTP joints; the Case 40 model with the locked forearms
%              welded, as opensimAD requires)
%   mesh, tol  half gait cycle with left-right symmetry, meshIntervals per
%              half gait cycle; IPOPT tol = constr_viol_tol = tolerance
%   weights    w = [metabolicRate activation jointAcceleration passiveTorque],
%              plus the arm excitation and regularization (slack_ctrl) weights
%   MTP        stiffness 25, damping 1.9. Passive MTP ('2022paper') as in
%              Case 40; mtpMuscleTorque = true adds the toe muscle torque.
%   hot start  inputs/IK_average_walking_HGC_mtp.mot (half gait cycle), as
%              inputs/IK_average_walking_HGC_mtp_predsim.mot
%   bounds     Case 40 position, velocity, acceleration and final time bounds
%              from inputs/case40_moco_inputs.json (pelvis_tx keeps PredSim's),
%              except the position bounds of inputs/predsim_joint_ranges.csv,
%              which also sets the muscle geometry fit range
%              (predsim_applyJointRanges): the Case 40 ones, such as the
%              knee's -175 to 97 deg, reach far outside any fit range. The
%              knee fit stops at the model's +10 deg: fitting past it made
%              the fit worse near full extension.
%   fit        muscle geometry polynomials with 2 mm RMSE thresholds
%              The Case 40 final time bounds are for the half gait cycle;
%              PredSim's S.bounds.t_final are for a full gait cycle and it
%              halves only the upper one for a half gait cycle, so the upper
%              one is doubled here. For a full gait cycle, double the lower one.
%   threads    10, as Case 40
% S.misc.save_folder and S.misc.result_filename are left to the caller.
    S = initializeSettings('Falisse_et_al_2022');
    osimPath = fullfile(S.misc.main_path, 'Subjects', S.subject.name, [S.subject.name '.osim']);
    if mtpMuscleTorque
        S.subject.mtp_type = '';
    end
    S.subject.set_damping_coefficient_selected_dofs = {'mtp_angle', 1.9};
    S.misc.gaitmotion_type = 'HalfGaitCycle';

    % run_pred_sim reads this field; runPredSim would otherwise fill it.
    S.solver.CasADi_path = paths.casadi;
    S.solver.N_meshes = meshIntervals;
    S.solver.tol_ipopt = -log10(tolerance);
    S.solver.constr_viol_tol_ipopt = -log10(tolerance);
    S.solver.N_threads = 10;
    % IK_average_walking_HGC_mtp.mot with the OpenSim 4 header (nRows,
    % nColumns, inDegrees) that PredSim's read_motionFile_v40 needs.
    S.solver.IG_selection = fullfile(paths.repoRoot, 'inputs', 'IK_average_walking_HGC_mtp_predsim.mot');
    S.solver.IG_selection_gaitCyclePercent = 50;

    S.weights.E = w(1);
    S.weights.a = w(2);
    S.weights.q_dotdot = w(3);
    S.weights.pass_torq = w(4);
    S.weights.e_torqAct = armExcitationWeight;
    S.weights.slack_ctrl = regularizationWeight;

    data = jsondecode(fileread(fullfile(paths.repoRoot, 'inputs', 'case40_moco_inputs.json')));
    names = cellstr(string(data.coordinateNames(:)))';
    keep = ~strcmp(names, 'pelvis_tx');
    % PredSim reads rotational bounds in degrees; the JSON stores radians.
    toDegrees = repmat(1 + (180/pi - 1) * ~ismember(names, {'pelvis_tx', 'pelvis_ty', 'pelvis_tz'}), 2, 1);
    S.bounds.Qs = boundCell(names(keep), data.positionBounds(:, keep) .* toDegrees(:, keep));
    S.bounds.Qdots = boundCell(names(keep), data.velocityBounds(:, keep) .* toDegrees(:, keep));
    S.bounds.Qdotdots = boundCell(names(keep), data.accelerationBounds(:, keep) .* toDegrees(:, keep));
    % Keep the Case 40 pelvis_ty bounds instead of the IG pelvis height factors.
    S.bounds.factor_IG_pelvis_ty.lower = [];
    S.bounds.factor_IG_pelvis_ty.upper = [];
    S.bounds.t_final.lower = data.finalTimeBounds(1);
    S.bounds.t_final.upper = 2 * data.finalTimeBounds(2);   % PredSim halves it (half gait cycle)

    % Muscle geometry fit range and the OCP position bounds inside it. The fit
    % RMSE thresholds are 2 mm instead of PredSim's 3 mm: at the 3 mm default
    % the tendon-force-weighted knee torque of saved solutions was off by up to
    % about 1-4 N*m from OpenSim.
    S = predsim_applyJointRanges(S, fullfile(paths.repoRoot, 'inputs', 'predsim_joint_ranges.csv'));
    S.misc.threshold_lMT_fit = 0.002;   % [m]
    S.misc.threshold_dM_fit = 0.002;    % [m]
end


function c = boundCell(names, b)
% {name1, lower1, upper1, name2, ...} as S.bounds.Qs expects.
    c = reshape([names; num2cell(b(1, :)); num2cell(b(2, :))], 1, []);
end
