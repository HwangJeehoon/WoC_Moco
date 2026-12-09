function edits = predsim_runPredSimEdits(functionName)
% Edits of PredSim's run_pred_sim.m for a copy named functionName, as rows
% {old text, new text} for predsim_writeEdited:
%   - the function is renamed to functionName;
%   - right after getDefaultSettings names the muscle geometry fit,
%     predsim_fitTag(S) (a hash of the fit range and fit settings) is
%     appended to that name, so that a fit made with other settings is not
%     reused;
%   - the random number generator is seeded (rng(0, 'twister')) there, since
%     the fit samples its poses at random (lhsdesign): a fit regenerated with
%     the same settings and MATLAB version is the same on every machine.
% Only the first getDefaultSettings call is edited; the other two belong to
% PredSim's load_prev_opti_vars and rerun modes, which these scripts do not use.
    edits = {
        'function [varargout] = run_pred_sim(S,osim_path)', ...
        sprintf('function [varargout] = %s(S,osim_path)', functionName)
        'S = getDefaultSettings(S,osim_path);', ...
        strjoin({'S = getDefaultSettings(S,osim_path);'
            '% WoC: the fit name holds a hash of the fit range and fit settings,'
            '% and a fixed seed makes the random fit samples (lhsdesign) repeatable.'
            'S.misc.msk_geom_name = [S.misc.msk_geom_name predsim_fitTag(S)];'
            'rng(0, ''twister'');'}, newline)};
end
