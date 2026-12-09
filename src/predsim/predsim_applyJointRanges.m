function S = predsim_applyJointRanges(S, csvPath)
% Apply the joint ranges of csvPath (inputs/predsim_joint_ranges.csv) to the
% PredSim settings S. Rotations are in degrees, as PredSim reads them.
%   lower, upper          range of the muscle geometry polynomial fit. The
%                         file replaces PredSim's default_msk_geom_bounds.csv
%                         (S.misc.default_msk_geom_bounds); coordinates it does
%                         not list fall back to the .osim range.
%   ocp_lower, ocp_upper  OCP position bounds (S.bounds.Qs). Leave both empty
%                         to keep the bounds S already has (the Case 40 ones).
% Every coordinate of S.bounds.Qs except pelvis_*, arm_* and elbow_* (not
% spanned by muscles) needs a row, and its OCP bounds must lie inside its fit
% range, since the polynomials extrapolate outside it.
% PredSim reuses a fit by its file name, which does not hold the fit range;
% the run_pred_sim copies of predsim_runPredSim and predsim_runJRange append
% predsim_fitTag to it, so that a new fit range gets a new fit.
    if ~isfile(csvPath)
        error('predsim_applyJointRanges:NoFile', 'Joint range file not found: %s', csvPath);
    end
    columns = {'name', 'lower', 'upper', 'ocp_lower', 'ocp_upper'};
    opts = detectImportOptions(csvPath, 'Delimiter', ',');
    missing = setdiff(columns, opts.VariableNames);
    if ~isempty(missing)
        error('predsim_applyJointRanges:Columns', '%s lacks the columns %s.', csvPath, strjoin(missing, ', '));
    end
    opts = setvartype(opts, 'name', 'char');
    opts = setvartype(opts, columns(2:end), 'double');
    T = readtable(csvPath, opts);
    names = T.name(:)';
    fit = [T.lower(:)'; T.upper(:)'];
    ocp = [T.ocp_lower(:)'; T.ocp_upper(:)'];
    if numel(unique(names)) ~= numel(names)
        error('predsim_applyJointRanges:Duplicate', '%s lists a coordinate more than once.', csvPath);
    end
    if any(~isfinite(fit(:))) || any(fit(1, :) >= fit(2, :))
        error('predsim_applyJointRanges:Fit', 'The fit ranges in %s must be finite with lower < upper.', csvPath);
    end
    if any(xor(isnan(ocp(1, :)), isnan(ocp(2, :)))) || any(ocp(1, :) >= ocp(2, :))
        error('predsim_applyJointRanges:OCP', ['Give both OCP bounds (lower < upper) or neither ', ...
            'in each row of %s.'], csvPath);
    end

    % Muscle geometry fit
    S.misc.default_msk_geom_bounds = csvPath;
    S.misc.msk_geom_bounds = [];

    % OCP position bounds, {name1, lower1, upper1, name2, ...}
    q = S.bounds.Qs;
    for i = find(~isnan(ocp(1, :)))
        k = find(strcmp(q(1:3:end), names{i}));
        if isempty(k)
            q(end+1:end+3) = {names{i}, ocp(1, i), ocp(2, i)};
        else
            q(3*k-1:3*k) = {ocp(1, i), ocp(2, i)};
        end
    end
    S.bounds.Qs = q;

    % OCP bounds inside the fit range
    qNames = q(1:3:end);
    qBounds = [cell2mat(q(2:3:end)); cell2mat(q(3:3:end))];
    for i = 1:numel(names)
        k = strcmp(qNames, names{i});
        if ~any(k)
            error('predsim_applyJointRanges:NoBound', ['%s has no OCP bounds in S.bounds.Qs; give ', ...
                'ocp_lower and ocp_upper in %s.'], names{i}, csvPath);
        end
        if qBounds(1, k) < fit(1, i) || qBounds(2, k) > fit(2, i)
            error('predsim_applyJointRanges:Outside', ['The OCP bounds [%g, %g] of %s leave its ', ...
                'fit range [%g, %g] (%s).'], qBounds(1, k), qBounds(2, k), names{i}, fit(1, i), ...
                fit(2, i), csvPath);
        end
    end
    unfitted = qNames(~ismember(qNames, names) & ~startsWith(qNames, {'pelvis_', 'arm_', 'elbow_'}));
    if ~isempty(unfitted)
        error('predsim_applyJointRanges:NoFitRange', '%s has no row for %s.', csvPath, strjoin(unfitted, ', '));
    end
end
