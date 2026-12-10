% plot_stateFixed_predSim.m
%
% run_stateFixed_gait2392_predSim 결과 (PredSim, v0 고정, J 구간 제약)를
% plot_stateFixed.m의 minEnergySpeedFixed 그림과 같은 모양으로 그린다.
% (PredSim의 objective는 metabolic rate, activation, 관절 가속도, passive torque 등의 가중합이라
% CoT 자체를 최소화한 값이 아니다. 그래서 축과 제목은 "Metabolic CoT"로 쓴다.)
%   첫 번째 그림: x = v0 (SpeedTarget_mps), y = metabolic CoT [J/kg/m], 점 색 = J 구간.
%     connectBy = 'v0'이면 같은 v0의 J 점들을 회색 선으로, 'J'이면 같은 J 구간의 점을 v0 순서로
%     J 색 선으로 잇는다. 각 점 옆에 해가 고른 J (PropulsionActual)를 적고, 구간 경계에 붙었으면
%     "(lower)"/"(upper)"를 덧붙인다. 글자가 겹치면 벌리고 옮긴 글자는 가는 선으로 점과 잇는다.
%   두 번째 그림: v0마다 한 행에 J 구간별 오른발 AP-GRF (R.ground_reaction.GRF_r의 fore-aft)를
%     한 보행주기 시간축(s) 위에 겹치고, 범례에 J 구간 -> 고른 J와 CoT를 적는다.
%   세 번째 그림: x = 해가 고른 J (PropulsionActual), y = metabolic CoT, 점 색 = v0 (같은 v0는
%     같은 색, 주황 ramp). 같은 v0의 점을 J 순서로 잇고, 각 점 위에 IPOPT objective 값을 적는다.
%     J 구간 경계를 세로 점선과 번갈아 옅은 띠(J1, J2, ...)로 표시한다.
%   네 번째 그림: 세 번째 그림과 같은 모양으로 y = IPOPT objective (PredSim cost, 이동 거리당),
%     각 점 위에 metabolic CoT 값을 적는다.
% 수렴하지 않았거나 (Success = 0) J가 구간을 벗어난 (PropulsionPass = 0) case는 속이 빈 마커와
% 점선으로 그린다 (데이터는 그린다).
% CoT는 결과 파일에서 predsim_readResult로 다시 계산한다 (마지막 mesh 구간까지 넣은 한 보행주기;
% a1f6dad 이전 요약의 CoT는 PredSim 값이라 약 1% 낮다). 요약의 값은 CoT_summary 열에 남긴다.
% J 지표 (impulse / meanForce)는 결과 폴더 이름의 _mpf로 구분하고, 한 그림에 섞이면 멈춘다.
%
% 데이터: <resultsDir>/<Index>_stateFixed_predsim_summary/<batch>/summary.csv,
%         <resultsDir>/<ResultFolder 마지막 폴더 이름>/stateFixed.mat (R, stats)
% 그림:   <plotsDir>/<시각>/ (png, fig, 그린 데이터 csv; 기존 폴더는 덮어쓰지 않는다)
clc; clear; close all;
thisScriptDir = fileparts(mfilename('fullpath'));
addpath(fullfile(thisScriptDir, '..', 'src', 'predsim'));   % predsim_readResult

%% ===== 사용자 입력 =====
resultsDir = fullfile(thisScriptDir, '..', 'results');
plotsDir = fullfile(resultsDir, 'stateFixed_predsim_plots');
Index = 'PS';   % run_stateFixed_gait2392_predSim의 Index (요약 폴더 <Index>_stateFixed_predsim_summary)
% 한 그림에 모을 실행 묶음 (요약 폴더 이름 = batch 시각). 같은 (v0, J 구간)이 두 묶음에 있으면 멈춘다.
%   impulse, J = [20 25; 25 30; 30 35; 35 40; 40 50] N*s, v0 = 1.2, 1.4: 20261204_200838
%   (20261204_190251은 Ctrl+C로 멈춘 v0 = 1.2, J 20-25 한 case로 200838과 겹친다)
%   v0 = 0.8 (+ 옛 fit의 1.0 세 case): 20261207_165810 | v0 = 1.0 (새 fit), 1.6: 20261209_152150
%   combined_v0p8-1p4_20261210: 0.8 (165810), 1.0 (152150), 1.2, 1.4 (200838)을 모은 요약
%   (출처는 그 폴더의 sources.txt; 1.0만 새 근육 geometry fit과 CSV 관절 경계로 풀었다)
batches = {'combined_v0p8-1p4_20261210'};
connectBy = 'v0';   % 'v0': 같은 v0의 J 점들을 회색 선으로 | 'J': 같은 J 구간의 점을 v0 순서로 J 색 선으로

%% ===== 그림과 저장 =====
[data, grf] = readRuns(resultsDir, Index, batches);
spec = metricSpec(data);
outDir = fullfile(plotsDir, char(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
if exist(outDir, 'dir'), error('plot_stateFixed_predSim:Exists', '이미 있는 폴더입니다: %s', outDir); end
mkdir(outDir);
names = {['CoT_vs_speed_predsim_' spec.metricTag], ['apgrf_r_predsim_' spec.metricTag], ...
    ['CoT_vs_J_predsim_' spec.metricTag], ['Objective_vs_J_predsim_' spec.metricTag]};
figs = {plotCoTvsSpeed(data, spec, connectBy), plotApGrf(data, grf, spec), ...
    plotVsJ(data, spec, data.CoT, 'Metabolic CoT (J kg^{-1} m^{-1})', compose("%.2f", data.Objective), ...
        'label: IPOPT objective', ['PredSim Metabolic CoT vs ' spec.jName], 'northeast'), ...
    plotVsJ(data, spec, data.Objective, 'PredSim Objective (IPOPT)', compose("%.3f", data.CoT), ...
        'label: Metabolic CoT (J/kg/m)', ['PredSim Objective vs ' spec.jName], 'eastoutside')};
for i = 1:numel(figs)
    exportgraphics(figs{i}, fullfile(outDir, [names{i} '.png']), 'Resolution', 150);
    savefig(figs{i}, fullfile(outDir, [names{i} '.fig']));
end
writetable(data, fullfile(outDir, [names{1} '_data.csv']));
fprintf('\n##### %s (%s) #####\n', strjoin(batches, ', '), spec.jName);
disp(data(:, {'Folder', 'SpeedTarget_mps', 'PropulsionLower', 'PropulsionUpper', 'Status', ...
    'Speed_mps', 'Objective', 'CoT', 'CoT_summary', 'PropulsionActual', 'BoundHit'}));
fprintf('저장: %s\n', outDir);


function [data, grf] = readRuns(resultsDir, Index, batches)
% 묶음들의 summary.csv를 모아 (v0, J 구간) 순으로 정렬하고, case마다 결과 파일에서 CoT를 다시
% 계산하고 오른발 AP-GRF를 읽는다 (grf{i} = [시간, Fx], 한 보행주기를 첫 값으로 닫는다).
    cols = {'Case', 'SpeedTarget_mps', 'PropulsionLower', 'PropulsionUpper', 'ResultFolder', ...
        'SolverStatus', 'Success', 'NumIterations', 'Objective', 'CoT', 'StrideLength_m', 'Speed_mps', ...
        'PropulsionActual', 'PropulsionPass'};
    textCols = {'ResultFolder', 'SolverStatus', 'Message'};
    parts = cell(numel(batches), 1);
    for b = 1:numel(batches)
        f = fullfile(resultsDir, [Index '_stateFixed_predsim_summary'], batches{b}, 'summary.csv');
        if ~isfile(f), error('plot_stateFixed_predSim:NoSummary', '요약 파일이 없습니다: %s', f); end
        opts = detectImportOptions(f, 'TextType', 'string');
        opts = setvartype(opts, intersect(textCols, opts.VariableNames), 'string');   % 빈 Message 열도 string
        t = readtable(f, opts);
        missing = setdiff(cols, t.Properties.VariableNames);
        if ~isempty(missing)
            error('plot_stateFixed_predSim:MissingColumn', '%s에 열이 없습니다: %s', f, strjoin(missing, ', '));
        end
        t = t(:, cols);
        t.Batch = repmat(string(batches{b}), height(t), 1);
        parts{b} = t;
    end
    data = vertcat(parts{:});
    if isempty(data), error('plot_stateFixed_predSim:NoRows', '요약에 case가 없습니다.'); end
    data.Success = logical(data.Success);
    data.PropulsionPass = logical(data.PropulsionPass);

    % 결과 폴더는 요약의 절대 경로가 아니라 resultsDir 아래의 같은 이름으로 찾는다
    % (다른 PC나 옮긴 results에서도 읽히게).
    data.Folder = strings(height(data), 1);
    for i = 1:height(data)
        [~, name, ext] = fileparts(strip(data.ResultFolder(i), 'right', filesep));
        data.Folder(i) = name + ext;
    end
    data.Metric = repmat("impulse", height(data), 1);
    data.Metric(endsWith(data.Folder, '_mpf')) = "meanForce";

    % J 구간 수준과 같은 (v0, J 구간)의 중복
    data.Level = round(data.SpeedTarget_mps, 10);
    [~, ~, data.J] = unique([data.PropulsionLower, data.PropulsionUpper], 'rows');
    data.JText = compose("\\in [%g, %g]", data.PropulsionLower, data.PropulsionUpper);
    [~, firstIdx, grp] = unique([data.Level, data.J], 'rows');
    if numel(firstIdx) < height(data)
        dup = data(ismember(grp, find(accumarray(grp, 1) > 1)), :);
        disp(dup(:, {'Batch', 'Folder', 'Level', 'PropulsionLower', 'PropulsionUpper'}));
        error('plot_stateFixed_predSim:Duplicate', '같은 v0, J 구간의 case가 여러 묶음에 있습니다. batches를 줄여주세요.');
    end
    data = sortrows(data, {'Level', 'J'});

    % 상태: OK, 미수렴이면 solver 상태, J가 구간 밖이면 'J out of range'
    data.Ok = data.Success & data.PropulsionPass;
    data.Status = repmat("OK", height(data), 1);
    data.Status(~data.PropulsionPass) = "J out of range";
    data.Status(~data.Success) = data.SolverStatus(~data.Success);
    % 고른 J가 구간 경계에 붙었는지 (경계 폭의 0.1% 안)
    tol = 1e-3 * (data.PropulsionUpper - data.PropulsionLower);
    data.BoundHit = strings(height(data), 1);
    data.BoundHit(abs(data.PropulsionActual - data.PropulsionLower) <= tol) = "lower";
    data.BoundHit(abs(data.PropulsionActual - data.PropulsionUpper) <= tol) = "upper";

    % 결과 파일: 한 보행주기 CoT와 오른발 AP-GRF
    data.CoT_summary = data.CoT;
    grf = cell(height(data), 1);
    for i = 1:height(data)
        f = fullfile(resultsDir, data.Folder(i), 'stateFixed.mat');
        if ~isfile(f)
            warning('plot_stateFixed_predSim:NoResult', '결과 파일이 없어 요약의 CoT를 씁니다: %s', f);
            continue;
        end
        % R.S에 저장된 IPOPT 멈춤 callback (casadi.Callback)은 CasADi 없이 불러오면 경고를
        % 내므로 (ID 없음) 불러오는 동안만 경고를 끈다. 그림에는 쓰지 않는다.
        warnState = warning('off', 'all');
        restoreWarn = onCleanup(@() warning(warnState));
        row = predsim_readResult(struct(), f);
        res = load(f, 'R');
        clear restoreWarn
        data.CoT(i) = row.CoT;
        t = res.R.time.mesh_GC(:);
        Fx = res.R.ground_reaction.GRF_r(:, 1);
        % R은 보행주기의 마지막 mesh 점 없이 저장된다 (주기성으로 첫 점과 같다).
        if numel(Fx) + 1 ~= numel(t)
            error('plot_stateFixed_predSim:GRFSize', 'GRF가 %d행인데 보행주기 시간은 %d개입니다: %s', ...
                numel(Fx), numel(t), f);
        end
        grf{i} = [t - t(1), [Fx; Fx(1)]];
    end
end


function spec = metricSpec(data)
% J 지표의 이름, 단위, 파일 태그. impulse 결과와 meanForce 결과가 섞이면 멈춘다.
    metric = unique(data.Metric);
    if numel(metric) > 1
        error('plot_stateFixed_predSim:MixedMetric', ...
            'impulse 결과와 meanForce 결과가 섞여 있습니다. batches를 나누세요.');
    end
    if metric == "meanForce"
        spec.jName = 'Mean Propulsive Force'; spec.jUnit = 'N'; spec.metricTag = 'mpf';
    else
        spec.jName = 'Propulsive Impulse'; spec.jUnit = 'N\cdots'; spec.metricTag = 'impulse';
    end
    spec.targetText = sprintf('Range(J) : %s', spec.jName);
end


function fig = plotCoTvsSpeed(data, spec, connectBy)
% x = v0, y = CoT, 점 색 = J 구간 (plot_stateFixed의 plotMinEnergy와 같은 규칙).
    [ink, jColor, J_levels] = plotColors(data);
    nJ = numel(J_levels);
    v0_levels = unique(data.Level);
    ok = data.Ok;

    fig = figure('Color', 'w', 'Position', [100 100 680 440]);
    ax = axes(fig); hold(ax, 'on');
    styleAxes(ax, ink);

    % 선을 먼저 그리고 점을 위에 올린다 (data는 v0, J 순으로 정렬되어 있다).
    switch connectBy
        case 'v0'
            for v = 1:numel(v0_levels)
                rows = data.Level == v0_levels(v);
                plot(ax, data.Level(rows), data.CoT(rows), '-', 'Color', ink(3, :), ...
                    'LineWidth', 2, 'HandleVisibility', 'off');
            end
        case 'J'
            for j = 1:nJ
                rows = data.J == J_levels(j);
                plot(ax, data.Level(rows), data.CoT(rows), '-', 'Color', jColor(j, :), ...
                    'LineWidth', 2, 'HandleVisibility', 'off');
            end
        otherwise
            error('plot_stateFixed_predSim:ConnectBy', 'connectBy는 ''v0'' 또는 ''J''입니다: %s', connectBy);
    end

    hJ = gobjects(nJ, 1);
    for j = 1:nJ
        rows = find(data.J == J_levels(j));
        hJ(j) = plot(ax, NaN, NaN, 'o', 'MarkerSize', 10, ...
            'LineWidth', 1.5, 'MarkerEdgeColor', 'w', 'MarkerFaceColor', jColor(j, :), ...
            'DisplayName', sprintf('J%d %s %s', j, data.JText(rows(1)), spec.jUnit));
        plot(ax, data.Level(rows(ok(rows))), data.CoT(rows(ok(rows))), 'o', 'MarkerSize', 10, ...
            'LineWidth', 1.5, 'MarkerEdgeColor', 'w', 'MarkerFaceColor', jColor(j, :), ...
            'HandleVisibility', 'off');
        plot(ax, data.Level(rows(~ok(rows))), data.CoT(rows(~ok(rows))), 'o', 'MarkerSize', 9, ...
            'LineWidth', 1.5, 'MarkerEdgeColor', jColor(j, :), 'MarkerFaceColor', 'w', ...
            'HandleVisibility', 'off');
    end
    hLegend = hJ;
    if any(~ok)
        hLegend(end + 1) = plot(ax, NaN, NaN, 'o', 'MarkerSize', 9, 'LineWidth', 1.5, ...
            'MarkerEdgeColor', ink(2, :), 'MarkerFaceColor', 'w', 'DisplayName', 'Not converged / J out of range');
    end
    legend(ax, hLegend, 'Location', 'best', 'Box', 'off');

    xlabel(ax, 'Velocity (m/s)');
    ylabel(ax, 'Metabolic CoT (J kg^{-1} m^{-1})');
    xticks(ax, v0_levels);
    vPad = max(0.1 * (max(v0_levels) - min(v0_levels)), 0.05);
    xlim(ax, [min(v0_levels) - vPad, max(v0_levels) + vPad]);
    e = data.CoT(isfinite(data.CoT));
    if ~isempty(e)
        ePad = max(0.15 * (max(e) - min(e)), 0.02 * max(abs(e)));
        ylim(ax, [min(e) - ePad, max(e) + ePad]);
    end
    % 같은 v0 열의 글자는 세로로 벌린다
    labelChosenJ(ax, data.Level, data.CoT, data.Level, chosenJText(data, spec), 'y', ink);
    title(ax, ['PredSim Metabolic CoT - ' spec.targetText], 'Color', ink(1, :), 'FontSize', 14);
end


function fig = plotVsJ(data, spec, y, yLabel, labels, labelNote, titleText, legendLoc)
% x = 해가 고른 J, y (case마다 한 값: CoT 또는 objective), 점 색 = v0. 같은 v0의 점을 J 순서로
% v0 색 선으로 잇고, 각 점 위에 labels를 적는다 (같은 v0 안에서 가로로 벌린다). labelNote는
% 범례 끝에 글자의 뜻으로 적고, 범례는 legendLoc (점과 글자가 없는 구석)에 둔다.
    ink = plotColors(data);
    v0_levels = unique(data.Level);
    vColor = speedColors(numel(v0_levels));
    ok = data.Ok;

    width = 720 + 220 * endsWith(legendLoc, 'outside');   % 축 밖 범례 자리
    fig = figure('Color', 'w', 'Position', [100 100 width 460]);
    ax = axes(fig); hold(ax, 'on');
    styleAxes(ax, ink);

    hV = gobjects(numel(v0_levels), 1);
    for v = 1:numel(v0_levels)
        rows = find(data.Level == v0_levels(v));
        [~, order] = sort(data.PropulsionActual(rows));
        rows = rows(order);
        plot(ax, data.PropulsionActual(rows), y(rows), '-', 'Color', vColor(v, :), ...
            'LineWidth', 2, 'HandleVisibility', 'off');
        hV(v) = plot(ax, NaN, NaN, 'o', 'MarkerSize', 10, 'LineWidth', 1.5, ...
            'MarkerEdgeColor', 'w', 'MarkerFaceColor', vColor(v, :), ...
            'DisplayName', sprintf('v_0 = %g m/s', v0_levels(v)));
        plot(ax, data.PropulsionActual(rows(ok(rows))), y(rows(ok(rows))), 'o', 'MarkerSize', 10, ...
            'LineWidth', 1.5, 'MarkerEdgeColor', 'w', 'MarkerFaceColor', vColor(v, :), ...
            'HandleVisibility', 'off');
        plot(ax, data.PropulsionActual(rows(~ok(rows))), y(rows(~ok(rows))), 'o', 'MarkerSize', 9, ...
            'LineWidth', 1.5, 'MarkerEdgeColor', vColor(v, :), 'MarkerFaceColor', 'w', ...
            'HandleVisibility', 'off');
    end
    hLegend = hV;
    if any(~ok)
        hLegend(end + 1) = plot(ax, NaN, NaN, 'o', 'MarkerSize', 9, 'LineWidth', 1.5, ...
            'MarkerEdgeColor', ink(2, :), 'MarkerFaceColor', 'w', 'DisplayName', 'Not converged / J out of range');
    end
    hLegend(end + 1) = plot(ax, NaN, NaN, 'LineStyle', 'none', 'Marker', 'none', ...
        'DisplayName', labelNote);

    xlabel(ax, sprintf('%s (%s)', spec.jName, spec.jUnit));
    ylabel(ax, yLabel);
    % x 범위는 모든 J 구간을 다 보이게 잡는다.
    ranges = unique([data.PropulsionLower, data.PropulsionUpper], 'rows');
    bounds = unique(ranges(:));
    x = [data.PropulsionActual(isfinite(data.PropulsionActual)); bounds];
    xPad = max(0.03 * (max(x) - min(x)), 0.5);
    xlim(ax, [min(x) - xPad, max(x) + xPad]);
    xticks(ax, bounds);
    e = y(isfinite(y));
    if ~isempty(e)
        ePad = max(0.15 * (max(e) - min(e)), 0.02 * max(abs(e)));
        ylim(ax, [min(e) - ePad, max(e) + ePad]);
    end
    % 범례를 글자보다 먼저 둔다: 축 밖 범례는 축 폭을 줄이므로, 글자 간격은 줄어든 폭으로 잡아야
    % 겹치지 않는다 (축 안 범례는 축 위치에 붙어 있어 xlim, ylim이 바뀌어도 그대로다).
    legend(ax, hLegend, 'Location', legendLoc, 'Box', 'off');
    labelChosenJ(ax, data.PropulsionActual, y, data.Level, labels, 'x', ink);
    drawJRanges(ax, ranges, ink);
    title(ax, titleText, 'Color', ink(1, :), 'FontSize', 14);
end


function drawJRanges(ax, ranges, ink)
% J 구간 grid: 구간 경계마다 회색 점선, 구간마다 번갈아 옅은 회색 띠, 띠 아래쪽에 구간 이름
% (J1, J2, ...: 첫 번째 그림의 범례와 같은 번호). 세로 grid는 경계선으로 바꾸고, 띠와 경계선은
% 데이터 아래로 보낸다. 축 범위가 정해진 뒤에 부른다.
    xl = xlim(ax); yl = ylim(ax);
    ax.XGrid = 'off';
    h = gobjects(0);
    for k = 1:size(ranges, 1)
        if mod(k, 2) == 1
            h(end + 1) = patch(ax, ranges(k, [1 2 2 1]), yl([1 1 2 2]), [0.5 0.5 0.5], ...
                'FaceAlpha', 0.08, 'EdgeColor', 'none', 'HandleVisibility', 'off'); %#ok<AGROW>
        end
        text(ax, mean(ranges(k, :)), yl(1) + 0.02 * diff(yl), sprintf('J%d', k), 'FontSize', 9, ...
            'Color', ink(3, :), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom');
    end
    for b = unique(ranges(:))'
        h(end + 1) = xline(ax, b, ':', 'Color', ink(3, :), 'LineWidth', 1, 'HandleVisibility', 'off'); %#ok<AGROW>
    end
    uistack(h, 'bottom');
    xlim(ax, xl); ylim(ax, yl);
end


function vColor = speedColors(n)
% v0 색: 주황 ordinal ramp (J 색인 파랑과 구분되게, 느린 속도가 옅다).
    ramp = hex2rgb({'#f4b26b', '#ec9a4c', '#e0802f', '#cc6a1f', '#b05617', '#8f4512'});
    vColor = ramp(round(linspace(1, size(ramp, 1), n)), :);
    if n == 1, vColor = ramp(3, :); end
end


function fig = plotApGrf(data, grf, spec)
% v0별 한 행에 J 구간별 오른발 AP-GRF를 겹친다. x축은 보행주기 시작부터의 시간 [s],
% 같은 시간축, 같은 힘 축으로 맞춰 행끼리 비교할 수 있게 한다.
    [ink, jColor, J_levels] = plotColors(data);
    v0_levels = unique(data.Level);

    fig = figure('Color', 'w', 'Position', [100 100 760 140 + 330 * numel(v0_levels)]);
    tl = tiledlayout(fig, numel(v0_levels), 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    axs = gobjects(numel(v0_levels), 1);
    tMax = -Inf;
    for v = 1:numel(v0_levels)
        axs(v) = nexttile(tl); hold(axs(v), 'on');
        styleAxes(axs(v), ink);
        yline(axs(v), 0, 'Color', ink(2, :), 'HandleVisibility', 'off');
        for j = 1:numel(J_levels)
            row = find(data.Level == v0_levels(v) & data.J == J_levels(j));
            if isempty(row) || isempty(grf{row}), continue; end
            style = '-'; note = '';
            if ~data.Ok(row), style = '--'; note = sprintf(' (%s)', data.Status(row)); end
            plot(axs(v), grf{row}(:, 1), grf{row}(:, 2), 'Color', jColor(j, :), 'LineWidth', 2, ...
                'LineStyle', style, 'DisplayName', sprintf('J%d %s %s \\rightarrow %.1f %s - CoT %.3f J/kg/m%s', ...
                j, data.JText(row), spec.jUnit, data.PropulsionActual(row), spec.jUnit, data.CoT(row), note));
            tMax = max(tMax, grf{row}(end, 1));
        end
        title(axs(v), sprintf('v_0 = %g m/s', v0_levels(v)), 'Color', ink(1, :), 'FontWeight', 'normal');
        legend(axs(v), 'Location', 'southeast', 'Box', 'off', 'FontSize', 8);
        % 시간 눈금 숫자는 맨 아래 행에만 둔다 (세로 grid는 모든 행에 남는다).
        if v < numel(v0_levels), xticklabels(axs(v), {}); end
    end
    linkaxes(axs, 'xy');
    if isfinite(tMax), xlim(axs(1), [0, tMax]); end
    xlabel(tl, 'Time (s)', 'Color', ink(2, :), 'FontSize', 13);
    ylabel(tl, 'Force (N)', 'Color', ink(2, :), 'FontSize', 13);
    title(tl, ['PredSim Right apGRF - ' spec.targetText], 'Color', ink(1, :), 'FontSize', 14);
end


function labels = chosenJText(data, spec)
% 해가 고른 J 값과 단위. 구간 경계에 붙었으면 그 경계를 덧붙인다.
    labels = compose("%.1f %s", data.PropulsionActual, string(spec.jUnit));
    hit = data.BoundHit ~= "";
    labels(hit) = labels(hit) + " (" + data.BoundHit(hit) + ")";
end


function labelChosenJ(ax, x, y, group, labels, spreadDim, ink)
% 점 (x, y)마다 labels를 쓴다. spreadDim 'y': 점 오른쪽에 쓰고 같은 group(v0 열) 안에서 세로로
% 벌린다 | 'x': 점 위에 쓰고 같은 group 안에서 가로로 벌린다. 원래 자리에서 옮긴 글자는
% 가는 회색 선으로 점과 잇고, 글자가 축 밖으로 나가면 축 범위를 넓힌다. (plot_stateFixed와 같다)
    keep = isfinite(x) & isfinite(y);
    x = x(keep); y = y(keep); group = group(keep); labels = labels(keep);
    if isempty(x), return; end
    xl = xlim(ax); yl = ylim(ax);
    h = gobjects(numel(x), 1);
    if spreadDim == 'y'
        off = 0.035 * diff(xl);
        for i = 1:numel(x)
            h(i) = text(ax, x(i) + off, y(i), labels(i), 'FontSize', 9, 'Color', ink(2, :), ...
                'HorizontalAlignment', 'left', 'VerticalAlignment', 'middle');
        end
    else
        off = 0.06 * diff(yl);
        for i = 1:numel(x)
            h(i) = text(ax, x(i), y(i) + off, labels(i), 'FontSize', 9, 'Color', ink(2, :), ...
                'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom');
        end
    end
    groups = unique(group);
    for g = 1:numel(groups)
        idx = find(group == groups(g));
        if spreadDim == 'y', anchor = y(idx); else, anchor = x(idx); end
        [anchor, order] = sort(anchor);
        idx = idx(order);
        ext = vertcat(h(idx).Extent);   % [left bottom width height], data 단위
        if spreadDim == 'y', sz = ext(:, 4); else, sz = ext(:, 3); end
        pos = spreadLabels(anchor, sz);
        for k = 1:numel(idx)
            p = h(idx(k)).Position;
            if spreadDim == 'y'
                p(2) = pos(k);
            else
                p(1) = pos(k);
            end
            h(idx(k)).Position = p;
            if abs(pos(k) - anchor(k)) > 0.25 * sz(k)
                if spreadDim == 'y'
                    plot(ax, x(idx(k)) + [0.35, 0.9] * off, [anchor(k), pos(k)], '-', ...
                        'Color', ink(3, :), 'LineWidth', 0.75, 'HandleVisibility', 'off');
                else
                    plot(ax, [anchor(k), pos(k)], y(idx(k)) + [0.35, 0.9] * off, '-', ...
                        'Color', ink(3, :), 'LineWidth', 0.75, 'HandleVisibility', 'off');
                end
            end
        end
    end
    ext = vertcat(h.Extent);
    xlim(ax, [min(xl(1), min(ext(:, 1))), max(xl(2), max(ext(:, 1) + ext(:, 3)) + 0.01 * diff(xl))]);
    ylim(ax, [min(yl(1), min(ext(:, 2))), max(yl(2), max(ext(:, 2) + ext(:, 4)))]);
end


function pos = spreadLabels(anchor, sz)
% 오름차순 anchor에 크기 sz인 글자를 겹치지 않게 둔다 (간격은 두 글자 크기 평균의 1.1배).
% 겹치는 글자들은 한 묶음으로 쌓아 그 점들의 가운데에 두고, 묶음끼리 다시 겹치면 합친다.
    pos = anchor(:); sz = sz(:);
    first = (1:numel(pos))'; last = first;   % 묶음마다 시작/끝 index
    merged = true;
    while merged
        merged = false;
        for c = 1:numel(first) - 1
            if pos(first(c + 1)) - pos(last(c)) < 0.55 * (sz(last(c)) + sz(first(c + 1)))
                k = (first(c):last(c + 1))';
                stack = [0; cumsum(0.55 * (sz(k(1:end - 1)) + sz(k(2:end))))];
                pos(k) = stack - mean(stack) + mean(anchor(k));
                last(c) = last(c + 1);
                first(c + 1) = [];
                last(c + 1) = [];
                merged = true;
                break;
            end
        end
    end
end


function [ink, jColor, J_levels] = plotColors(data)
% 글자/축 색과 J 색. J 색은 파랑 ordinal ramp (흰 배경에서 가장 옅은 색도 보이도록 step 250부터 650까지).
    ink = hex2rgb({'#0b0b0b', '#52514e', '#a3a29e'});
    ramp = hex2rgb({'#86b6ef', '#6da7ec', '#5598e7', '#3987e5', '#2a78d6', ...
                    '#256abf', '#1c5cab', '#184f95', '#104281'});
    J_levels = unique(data.J);
    jColor = ramp(round(linspace(1, size(ramp, 1), numel(J_levels))), :);
    if isscalar(J_levels), jColor = ramp(5, :); end
end


function styleAxes(ax, ink)
    set(ax, 'Box', 'off', 'TickDir', 'out', 'XColor', ink(2, :), 'YColor', ink(2, :), ...
        'GridColor', [0.85 0.85 0.85], 'GridAlpha', 1, 'FontSize', 10);
    grid(ax, 'on');
end


function rgb = hex2rgb(hex)
    rgb = cell2mat(cellfun(@(h) sscanf(h(2:end), '%2x%2x%2x')' / 255, hex(:), ...
        'UniformOutput', false));
end
