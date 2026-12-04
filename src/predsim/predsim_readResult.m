function row = predsim_readResult(row, resultFile, gateSigma, gateThreshold)
% Fill a summary row from a PredSim result file: solver status, success,
% iterations, objective (the IPOPT objective PredSim minimizes), metabolic
% CoT, stride length, average speed and, if gateSigma and gateThreshold are given, the
% gated propulsive impulse J over the reconstructed gait cycle
%   J = trapz(t, Fx_r g(Fx_r) + Fx_l g(Fx_l)),  g(F) = 0.5 + 0.5 tanh((F - F0)/(2 sigma)).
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
        Fx = [res.R.ground_reaction.GRF_r(:, 1), res.R.ground_reaction.GRF_l(:, 1)];
        if size(Fx, 1) ~= numel(t)
            error('predsim_readResult:GRFSize', 'GRF has %d rows but the gait cycle has %d times.', ...
                size(Fx, 1), numel(t));
        end
        gate = 0.5 + 0.5 * tanh((Fx - gateThreshold) / (2 * gateSigma));
        row.PropulsionActual = trapz(t, sum(Fx .* gate, 2));
    end
end
