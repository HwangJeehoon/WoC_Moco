function met = moco_WoC_getResult(moco_WoC_Solution, outputDir, opts)
% moco_WoC_getResult
%
%   moco_WoC_loop에서 얻은 MocoTrajectory를 받아
%   kinematics .sto 및 GRF .sto를 저장하는 함수.
%
% 입력:
%   moco_WoC_Solution : MocoTrajectory (moco_WoC_loop 결과)
%   outputDir         : 결과를 저장할 디렉터리 경로
%   opts              : (선택) struct
%       .modelPath : GRF 생성에 사용할 osim 모델 경로
%                    (default = '2D_gait_AFO.osim')
%       .prefix    : 출력 파일 이름 prefix
%                    (default = 'moco_WoC_Solution')
%       .gaitMode  : 'modeSym'  - 반 걸음 결과를 createPeriodicTrajectory로
%                                 확장 → full + half 파일 모두 저장 (default)
%                   'modeAsym' - 결과가 이미 full stride
%                                 → full 파일만 저장 (half 저장 없음)
%       .profile   : (선택) moco_WoC_modelProfile 결과. GRF와 metabolic 모델을 이 profile의
%                    근육 변환으로 만든다 (default: modelPath 이름의 기본 profile)
%
% modeSym 저장 파일:
%   {prefix}_kinematics.sto      (full stride, createPeriodicTrajectory 결과)
%   {prefix}_kinematics_half.sto (half stride, 다음 iter의 initial guess용)
%   {prefix}_GRF.sto             (full stride 기준)
%   {prefix}_metabolic.sto       (Bhargava2004 대사 비용, full stride 기준)
%
% modeAsym 저장 파일:
%   {prefix}_kinematics.sto      (full stride = solve 결과 그대로)
%   {prefix}_GRF.sto             (full stride 기준)
%   {prefix}_metabolic.sto       (Bhargava2004 대사 비용, full stride 기준)

    import org.opensim.modeling.*

    if nargin < 2
        error('Usage: moco_WoC_getResult(moco_WoC_Solution, outputDir, [opts])');
    end
    if nargin < 3
        opts = struct();
    end

    if ~isfield(opts, 'modelPath') || isempty(opts.modelPath)
        error('moco_WoC_getResult: opts.modelPath 가 지정되지 않았습니다. GRF 추출에 사용할 .osim 절대경로를 반드시 전달하세요.');
    end
    modelPath = opts.modelPath;
    prefix    = getOpt(opts, 'prefix',    'moco_WoC_Solution');
    gaitMode  = getOpt(opts, 'gaitMode',  'modeSym');
    profileIn = getOpt(opts, 'profile',   []);

    if ~exist(outputDir, 'dir')
        mkdir(outputDir);
    end

    %----------------------------------------------------------
    % 1. gaitMode에 따른 trajectory 처리 및 kinematics 저장
    %----------------------------------------------------------
    kinStoPath = fullfile(outputDir, [prefix '_kinematics.sto']);

    if strcmpi(gaitMode, 'modeSym')
        % 반 걸음 → createPeriodicTrajectory → full stride
        if isstruct(profileIn) && isfield(profileIn, 'negatedCoordinateNames')
            addPatterns = StdVectorString();
            addPatterns.add('.*pelvis_tx/value');
            negatePatterns = StdVectorString();
            for k = 1:numel(profileIn.negatedCoordinateNames)
                negatePatterns.add(['.*/' profileIn.negatedCoordinateNames{k} '/.*']);
            end
            solution_full = opensimMoco.createPeriodicTrajectory( ...
                moco_WoC_Solution, addPatterns, negatePatterns, StdVectorString());
        else
            solution_full = opensimMoco.createPeriodicTrajectory(moco_WoC_Solution);
        end
        solution_half = moco_WoC_Solution;

        solution_full.write(kinStoPath);
        solution_half.write(fullfile(outputDir, [prefix '_kinematics_half.sto']));

    elseif strcmpi(gaitMode, 'modeAsym')
        % solve 결과가 이미 full stride → 그대로 저장
        solution_full = moco_WoC_Solution;

        solution_full.write(kinStoPath);

    else
        error('moco_WoC_getResult: 알 수 없는 gaitMode = ''%s''. modeSym 또는 modeAsym 이어야 합니다.', gaitMode);
    end

    %----------------------------------------------------------
    % 2. GRF 추출 및 저장 (항상 full stride 기준)
    %    최적화와 같은 근육 변환(moco_WoC_modelProcessor)과 같은 발별 접촉력 목록
    %    (moco_WoC_modelProfile: 2D heel/front, gait2354 s1-s6)을 쓴다.
    %----------------------------------------------------------
    [~, model, profile] = moco_WoC_modelProcessor(modelPath, profileIn);
    model.initSystem();

    % createExternalLoadsTableForGait는 접촉력 경로에 이름이 포함되는지로 고르므로,
    % 이름마다 모델 접촉력이 정확히 하나 맞고 한 접촉력이 두 이름에 맞지 않는지 확인한다.
    names_r = regexprep(profile.contactPaths.r, '^/', '');
    names_l = regexprep(profile.contactPaths.l, '^/', '');
    checkContactNameMatches(model, [names_r, names_l]);
    contact_r = StdVectorString();
    contact_l = StdVectorString();
    for k = 1:numel(names_r), contact_r.add(names_r{k}); end
    for k = 1:numel(names_l), contact_l.add(names_l{k}); end

    % minSpeedStateFixed 적분 상태처럼 modelPath 모델에 없는 상태 열은 무시한다
    % (MocoTrajectory 버전은 추가 열이 있으면 예외). 누락 열은 허용하지 않는다.
    statesTrajGRF = StatesTrajectory.createFromStatesTable( ...
        model, solution_full.exportToStatesTable(), false, true);
    externalForcesTableFlat = opensimMoco.createExternalLoadsTableForGait( ...
        model, statesTrajGRF, contact_r, contact_l);

    STOFileAdapter.write(externalForcesTableFlat, fullfile(outputDir, [prefix '_GRF.sto']));

    %----------------------------------------------------------
    % 3. Metabolic cost (Bhargava2004, full stride 기준)
    %    최적화의 CoT 제약과 같은 대사 모델(moco_WoC_addMetabolics), 이름 기반
    %    control 적용, COM 변위/총질량 정규화를 moco_WoC_evalGaitMetrics로 쓴다.
    %    (gate 파라미터는 대사량과 무관하다.)
    %----------------------------------------------------------
    met = moco_WoC_evalGaitMetrics(modelPath, kinStoPath, 1, 1.0, 5.0, struct('profile', {profileIn}));
    t            = met.time;
    nRow         = numel(t);
    met_rate_W   = met.metabolic_rate;
    act_rate_W   = met.metabolic_parts(:, 1);
    maint_rate_W = met.metabolic_parts(:, 2);
    short_rate_W = met.metabolic_parts(:, 3);
    mech_rate_W  = met.metabolic_parts(:, 4);

    total_energy_J = met.metabolic_energy_trapz;
    avg_rate_W     = total_energy_J / (t(end) - t(1));
    totalMass      = met.mass_kg;
    distance_m     = met.distance;   % pelvis_tx 변위 (기존 'Distance(m)' 정의)

    metOutName = [prefix '_metabolic.sto'];
    metOutPath = fullfile(outputDir, metOutName);
    fid = fopen(metOutPath, 'w');
    if fid < 0
        error('moco_WoC_getResult: metabolic .sto 파일을 열 수 없음: %s', metOutPath);
    end
    fprintf(fid, '%s\n',                                  metOutName(1:end-4));
    fprintf(fid, 'nRows=%d\n',                            nRow);
    fprintf(fid, 'nColumns=6\n');
    fprintf(fid, 'inDegrees=no\n');
    fprintf(fid, 'Body mass(kg)=%.4f\n',                  totalMass);
    fprintf(fid, 'Distance(m)=%.4f\n',                    distance_m);
    fprintf(fid, 'Total metabolic energy(J)=%.4f\n',      total_energy_J);
    fprintf(fid, 'Avg metabolic rate(W)=%.4f\n',          avg_rate_W);
    fprintf(fid, 'Total metabolic energy %s(J)=%.6f\n', ...
        met.integration_method, met.metabolic_energy_simpson);
    fprintf(fid, 'COM displacement(m)=%.6f\n',            met.com_displacement);
    fprintf(fid, 'CoT(J/kg/m)=%.6f\n',                    met.CoT_simpson);
    fprintf(fid, 'CoT trapz(J/kg/m)=%.6f\n',              met.CoT_trapz);
    fprintf(fid, 'CoT definition=int total_metabolic_rate dt / (body mass * COM displacement), full stride\n');
    fprintf(fid, 'Basal rate(W)=%.6f\n',                  met.basal_rate_W);
    fprintf(fid, 'Metabolic muscles=%d\n',                met.n_metabolic_muscles);
    fprintf(fid, 'Metabolics settings=%s\n',              strrep(met.metabolics_settings, '=', ':'));
    fprintf(fid, 'endheader\n');
    fprintf(fid, 'time\tmet_rate_W\tact_rate_W\tmaint_rate_W\tshort_rate_W\tmech_rate_W\n');
    for k = 1:nRow
        fprintf(fid, '%.6f\t%.6f\t%.6f\t%.6f\t%.6f\t%.6f\n', ...
            t(k), met_rate_W(k), act_rate_W(k), maint_rate_W(k), short_rate_W(k), mech_rate_W(k));
    end
    fclose(fid);

    fprintf('moco_WoC_getResult: metabolic 저장 완료 → %s\n', metOutPath);
end


function checkContactNameMatches(model, names)
% 각 이름이 모델 SmoothSphereHalfSpaceForce 경로 하나에만 포함되고, 각 경로가 이름 하나에만
% 맞아야 한다 (부분 문자열 중복 매칭으로 접촉력을 두 번 더하거나 빠뜨리지 않게).
    import org.opensim.modeling.*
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
        error('moco_WoC_getResult: 접촉력 이름 %s 가 모델 접촉력 경로와 1:1로 맞지 않습니다.', strjoin(names, ', '));
    end
end


%% ---- 옵션 읽기용 헬퍼 ----
function val = getOpt(s, field, defaultVal)
    if isfield(s, field) && ~isempty(s.(field))
        val = s.(field);
    else
        val = defaultVal;
    end
end
