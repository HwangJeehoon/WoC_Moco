function row = predsim_readResult(row, resultFile, gateSigma, gateThreshold)
% Fill a summary row from a PredSim result file: solver status, success,
% iterations, objective (the IPOPT objective PredSim minimizes), metabolic
% CoT, stride length, average speed and, if gateSigma and gateThreshold are
% given, the gated propulsive impulse I [N*s] and mean propulsive force I/T [N]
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
    row.CoT = res.R.metabolics.Bhargava2004.COT;
    row.StrideLength_m = res.R.spatiotemp.dist_trav;
    t = res.R.time.mesh_GC(:);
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
