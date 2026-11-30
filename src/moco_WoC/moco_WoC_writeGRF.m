function grfPath = moco_WoC_writeGRF(solutionPath, modelPath, grfPath)
% moco_WoC_writeGRF  저장된 Moco 해(.sto)에서 발별 GRF를 사후 계산해 .sto로 저장한다.
%
%   grfPath = moco_WoC_writeGRF(solutionPath, modelPath)
%   grfPath = moco_WoC_writeGRF(solutionPath, modelPath, grfPath)
%
%   moco_WoC_getResult 2단계와 같은 방법을 쓴다: moco_WoC_modelProcessor 모델, 발별 접촉력
%   목록 profile.contactPaths (2D heel/front, gait2354 s1-s6), opensimMoco.createExternalLoadsTableForGait.
%   해를 그대로 쓰므로 modeSym 반주기 해에서는 반주기 GRF가 나온다.
%
%   solutionPath : MocoTrajectory .sto (예: inputs/guess_init_gait2354_stateFixed_track.sto)
%   modelPath    : 해를 푼 .osim 경로
%   grfPath      : (선택) 출력 경로. 기본값은 solutionPath 이름 뒤에 _GRF.sto.
%                  이미 있으면 덮어쓰지 않고 오류를 낸다.

    import org.opensim.modeling.*

    if nargin < 2
        error('Usage: moco_WoC_writeGRF(solutionPath, modelPath, [grfPath])');
    end
    if nargin < 3 || isempty(grfPath)
        [folder, name] = fileparts(solutionPath);
        grfPath = fullfile(folder, [name '_GRF.sto']);
    end
    if ~isfile(solutionPath)
        error('moco_WoC_writeGRF:NoSolution', '해 파일이 없습니다: %s', solutionPath);
    end
    if isfile(grfPath)
        error('moco_WoC_writeGRF:Exists', '이미 있습니다 (덮어쓰지 않음): %s', grfPath);
    end

    [~, model, profile] = moco_WoC_modelProcessor(modelPath);
    state = model.initSystem();

    % createExternalLoadsTableForGait는 접촉력 경로에 이름이 포함되는지로 고르므로,
    % 이름마다 모델 접촉력이 정확히 하나 맞고 한 접촉력이 두 이름에 맞지 않는지 확인한다.
    names_r = regexprep(profile.contactPaths.r, '^/', '');
    names_l = regexprep(profile.contactPaths.l, '^/', '');
    checkContactNameMatches(model, [names_r, names_l]);
    contact_r = StdVectorString();
    contact_l = StdVectorString();
    for k = 1:numel(names_r), contact_r.add(names_r{k}); end
    for k = 1:numel(names_l), contact_l.add(names_l{k}); end

    % 모델에 없는 상태 열(minSpeedStateFixed 적분 상태 등)은 무시하고, 누락 열은 허용하지 않는다.
    traj = MocoTrajectory(solutionPath);
    statesTraj = StatesTrajectory.createFromStatesTable(model, traj.exportToStatesTable(), false, true);
    grf = opensimMoco.createExternalLoadsTableForGait(model, statesTraj, contact_r, contact_l);
    STOFileAdapter.write(grf, grfPath);
    if ~isfile(grfPath)
        error('moco_WoC_writeGRF:NotWritten', ['GRF 파일이 생기지 않았습니다 (경로 %d자, ', ...
            'Windows 260자 제한 확인): %s'], strlength(grfPath), grfPath);
    end

    % 요약: 발별 수직 GRF의 시간 평균/최대 (체중 단위)
    timeCol = grf.getIndependentColumn();
    n = timeCol.size();
    t = zeros(n, 1);
    for i = 1:n, t(i) = double(timeCol.get(i - 1)); end
    BW = model.getTotalMass(state) * abs(model.getGravity().get(1));
    fprintf('moco_WoC_writeGRF: %s (%d rows, %.4f-%.4f s)\n', grfPath, n, t(1), t(end));
    for sd = 'rl'
        col = grf.getDependentColumn(sprintf('ground_force_%s_vy', sd));
        fy = zeros(n, 1);
        for i = 1:n, fy(i) = col.get(i - 1); end
        fprintf('  %s: mean vertical GRF %.3f BW, peak %.3f BW\n', sd, ...
            trapz(t, fy) / (t(end) - t(1)) / BW, max(fy) / BW);
    end
end


function checkContactNameMatches(model, names)
% 각 이름이 모델 SmoothSphereHalfSpaceForce 경로 하나에만 포함되고, 각 경로가 이름 하나에만
% 맞아야 한다 (부분 문자열 중복 매칭으로 접촉력을 두 번 더하거나 빠뜨리지 않게).
    paths = {};
    list = model.getComponentsList();
    it = list.begin();
    while ~it.equals(list.end())
        if strcmp(char(it.deref().getConcreteClassName()), 'SmoothSphereHalfSpaceForce')
            paths{end+1} = char(it.deref().getAbsolutePathString()); %#ok<AGROW>
        end
        it.next();
    end
    hits = false(numel(names), numel(paths));
    for i = 1:numel(names)
        hits(i, :) = contains(paths, names{i});
    end
    if any(sum(hits, 2) ~= 1) || any(sum(hits, 1) > 1)
        error('moco_WoC_writeGRF:ContactNames', '접촉력 이름 %s 가 모델 접촉력 경로와 1:1로 맞지 않습니다.', ...
            strjoin(names, ', '));
    end
end
