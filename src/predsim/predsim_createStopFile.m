function stopFile = predsim_createStopFile(folder, batchTime)
% Create <folder>/delete_this_to_stop_optimization_<batchTime>.txt.
% Deleting it stops the running IPOPT solve at its next iteration through
% predsim_StopCallback (PredSim still saves and post-processes that
% iterate), and the PredSim scripts then skip the cases not yet started.
% The scripts delete the file when they finish.
    stopFile = fullfile(folder, ['delete_this_to_stop_optimization_' batchTime '.txt']);
    fid = fopen(stopFile, 'w');
    if fid < 0
        error('predsim_createStopFile:Open', 'Cannot create %s', stopFile);
    end
    fprintf(fid, ['Delete this file to stop the PredSim run started at %s. IPOPT stops at its ', ...
        'next iteration, PredSim saves that iterate, and the remaining cases are skipped.\n'], batchTime);
    fclose(fid);
    fprintf('To stop the run, delete %s\n', stopFile);
end
