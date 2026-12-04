function row = predsim_readResult(row, resultFile, gateSigma, gateThreshold)
% Fill a summary row from a PredSim result file: solver status, success,
% iterations, objective (the IPOPT objective PredSim minimizes), metabolic
% CoT (over the whole gait cycle, see below), stride length, average speed
% and, if gateSigma and gateThreshold are given, the gated propulsive impulse
% I [N*s] and mean propulsive force I/T [N]
% of one gait cycle (row.PropulsiveImpulse_Ns, row.MeanPropulsiveForce_N).
% I and T come from R.WoC, which predsim_runJRange evaluates with the
% quadrature of its constraint. Without R.WoC they are recomputed on the
% reconstructed gait cycle with the trapezoidal rule:
%   I = trapz(t, Fx_r g(Fx_r) + Fx_l g(Fx_l)),  T = trapz(t, g(Fx_r) + g(Fx_l)),
%   g(F) = 0.5 + 0.5 tanh((F - F0)/(2 sigma)).
    res = load(resultFile, 'stats', 'R');
    row.SolverStatus = string(res.stats.return_status);
    row.Success = logical(res.stats.success);
    row.NumIterations = res.stats.iter_count;
    row.Objective = res.stats.iterations.obj(end);
    row.StrideLength_m = res.R.spatiotemp.dist_trav;
    t = res.R.time.mesh_GC(:);
    % CoT over the whole gait cycle. PredSim's R.metabolics.Bhargava2004.COT
    % integrates Edot over mesh_GC(1:end-1) and so leaves out the last mesh
    % interval; R holds Edot without the last mesh point, which equals the
    % first by periodicity, so the first value closes the cycle.
    Edot = res.R.metabolics.Bhargava2004.Edot_incl_basal(:);
    if numel(Edot) + 1 ~= numel(t)
        error('predsim_readResult:EdotSize', 'Edot has %d values but the gait cycle has %d times.', ...
            numel(Edot), numel(t));
    end
    row.CoT = trapz(t, [Edot; Edot(1)]) / res.R.misc.body_mass / row.StrideLength_m;
    row.Speed_mps = row.StrideLength_m / (t(end) - t(1));
    if nargin > 2
        if isfield(res.R, 'WoC')
            impulse = res.R.WoC.propulsiveImpulse;
            gateTime = res.R.WoC.gateTime;
        else
            % R holds the mesh points of the cycle without its last one, which
            % equals the first by periodicity, so the first row closes the cycle.
            Fx = [res.R.ground_reaction.GRF_r(:, 1), res.R.ground_reaction.GRF_l(:, 1)];
            Fx = [Fx; Fx(1, :)];
            if size(Fx, 1) ~= numel(t)
                error('predsim_readResult:GRFSize', 'GRF has %d rows but the gait cycle has %d times.', ...
                    size(Fx, 1) - 1, numel(t));
            end
            gate = 0.5 + 0.5 * tanh((Fx - gateThreshold) / (2 * gateSigma));
            impulse = trapz(t, sum(Fx .* gate, 2));
            gateTime = trapz(t, sum(gate, 2));
        end
        row.PropulsiveImpulse_Ns = impulse;
        row.MeanPropulsiveForce_N = impulse / gateTime;
    end
end
