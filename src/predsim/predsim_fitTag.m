function tag = predsim_fitTag(S)
% '_fit' and 8 hex digits of an MD5 hash of the settings that shape the
% muscle geometry fit, apart from the model and the polynomial orders that
% PredSim's fit name <model>_f_lMT_vMT_dM_poly_<orders> already holds:
%   - the fit range: name, lower and upper of S.misc.default_msk_geom_bounds,
%     and S.misc.msk_geom_bounds;
%   - S.misc.threshold_lMT_fit, threshold_dM_fit, msk_geom_n_samples and
%     reduce_coeff_fit.
% PredSim reuses a fit by its file name only. The run_pred_sim copies of
% predsim_runPredSimEdits append this tag to the name, so that a fit made with
% other settings is never reused. S must hold PredSim's defaults
% (getDefaultSettings has run).
    csvPath = S.misc.default_msk_geom_bounds;
    if ~isfile(csvPath)
        % PredSim's own table, found on the path once PreProcessing is added
        csvPath = fullfile(S.misc.main_path, 'PreProcessing', S.misc.default_msk_geom_bounds);
    end
    if isempty(csvPath) || ~isfile(csvPath)
        error('predsim_fitTag:NoFile', 'Fit range file not found: %s', S.misc.default_msk_geom_bounds);
    end
    T = readtable(csvPath, 'Delimiter', ',', 'TextType', 'char');
    [names, order] = sort(T.name(:)');
    key = [names; num2cell(T.lower(order)'); num2cell(T.upper(order)')];
    text = [sprintf('%s:%.10g:%.10g\n', key{:}), ...
        sprintf('msk_geom_bounds:%s\n', jsonencode(S.misc.msk_geom_bounds)), ...
        sprintf('threshold_lMT_fit:%.10g\nthreshold_dM_fit:%.10g\nmsk_geom_n_samples:%.10g\nreduce_coeff_fit:%.10g\n', ...
            S.misc.threshold_lMT_fit, S.misc.threshold_dM_fit, S.misc.msk_geom_n_samples, ...
            double(S.misc.reduce_coeff_fit))];
    md5 = java.security.MessageDigest.getInstance('MD5');
    hash = typecast(md5.digest(uint8(text)), 'uint8');
    hash = lower(reshape(dec2hex(hash, 2)', 1, []));
    tag = ['_fit' hash(1:8)];
end
