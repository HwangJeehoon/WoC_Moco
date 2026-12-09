function predsim_writeEdited(source, target, edits)
% Write the text of source to target with each edits{i, 1} replaced by
% edits{i, 2}. Line endings are read as LF. Each edits{i, 1} must occur
% exactly once, so that another PredSim version stops here instead of
% running a copy without the edit.
    text = strrep(fileread(source), sprintf('\r\n'), newline);
    for i = 1:size(edits, 1)
        if numel(strfind(text, edits{i, 1})) ~= 1
            error('predsim_writeEdited:Edit', 'Cannot apply the edit at "%s" in %s.', ...
                strtrim(edits{i, 1}), source);
        end
        text = strrep(text, edits{i, 1}, edits{i, 2});
    end
    fid = fopen(target, 'w');
    if fid < 0
        error('predsim_writeEdited:Open', 'Cannot write %s.', target);
    end
    fprintf(fid, '%s', text);
    fclose(fid);
end
