function out = moco_WoC_jointDistance(action, varargin)
% moco_WoC_jointDistance
%
%   좌우 관절 중심 거리 하한 (profile.jointDistancePairs, opts.mocoJointDistanceMin)의
%   값 검사, 설명 문구, 궤적에서의 실제 거리 측정을 한 곳에 둔다. 거리는 frame 원점 사이
%   벡터를 profile.jointDistanceProjectionNormal에 수직인 평면(gait2354: 수평면)에 투영해
%   잰다 (moco_WoC_loop의 MocoFrameDistanceConstraint와 같은 정의).
%
%   mins = moco_WoC_jointDistance('check', profile, mins)
%       mins가 비어 있으면 [] (제약 없음). 아니면 profile 쌍 수와 같은 개수의 양의 유한값
%       [m]이어야 한다 (profile에 쌍이 없으면 에러).
%   text = moco_WoC_jointDistance('text', profile, mins)
%       예: 'knee tibia_r-tibia_l >= 0.1 m; ankle talus_r-talus_l >= 0.08 m; projected on the
%       plane normal to [0 1 0] (ground); enforced at mesh and mesh interior points'
%       mins가 비어 있으면 'none'.
%   d = moco_WoC_jointDistance('measure', model, statesTraj, profile)
%       model은 initSystem 이후 모델, statesTraj는 그 모델의 StatesTrajectory.
%       d.labels (1 x n), d.min [m] (1 x n), d.time_of_min [s] (1 x n),
%       d.time (nTime x 1), d.distance [m] (nTime x n). 쌍이 없으면 빈 값.

    switch action
        case 'check'
            out = checkMinimums(varargin{:});
        case 'text'
            out = describe(varargin{:});
        case 'measure'
            out = measure(varargin{:});
        otherwise
            error('moco_WoC_jointDistance: 알 수 없는 action %s', action);
    end
end


function mins = checkMinimums(profile, mins)
    if isempty(mins)
        mins = [];
        return;
    end
    nPairs = size(profile.jointDistancePairs, 1);
    if nPairs == 0
        error('%s profile에는 관절 중심 거리 제약 쌍이 없어 mocoJointDistanceMin을 쓸 수 없습니다.', ...
            profile.name);
    end
    if ~isnumeric(mins) || numel(mins) ~= nPairs || any(~isfinite(mins(:))) || any(mins(:) <= 0)
        error('mocoJointDistanceMin은 비어 있거나 %d개 (%s 순서)의 양의 유한값 [m]이어야 합니다.', ...
            nPairs, strjoin(profile.jointDistancePairs(:, 1)', ', '));
    end
    mins = double(mins(:)');
end


function text = describe(profile, mins)
    if isempty(mins)
        text = 'none';
        return;
    end
    pairs = profile.jointDistancePairs;
    parts = cell(1, size(pairs, 1));
    for k = 1:size(pairs, 1)
        parts{k} = sprintf('%s %s-%s >= %.4g m', pairs{k, 1}, shortName(pairs{k, 2}), ...
            shortName(pairs{k, 3}), mins(k));
    end
    text = sprintf(['%s; frame origins projected on the plane normal to %s (ground); ', ...
        'enforced at mesh and mesh interior points'], strjoin(parts, '; '), ...
        mat2str(profile.jointDistanceProjectionNormal));
end


function d = measure(model, statesTraj, profile)
    import org.opensim.modeling.*
    pairs = profile.jointDistancePairs;
    nPairs = size(pairs, 1);
    n = statesTraj.getSize();
    d.labels = pairs(:, 1)';
    d.time = zeros(n, 1);
    d.distance = zeros(n, nPairs);
    d.min = zeros(1, nPairs);
    d.time_of_min = zeros(1, nPairs);
    if nPairs == 0
        return;
    end
    normal = profile.jointDistanceProjectionNormal(:)' / norm(profile.jointDistanceProjectionNormal);
    frames = cell(nPairs, 2);
    for k = 1:nPairs
        for j = 1:2
            frames{k, j} = Frame.safeDownCast(model.getComponent(pairs{k, j + 1}));
            if isempty(frames{k, j})
                error('moco_WoC_jointDistance: %s 는 모델 frame이 아닙니다.', pairs{k, j + 1});
            end
        end
    end
    for i = 0:n-1
        s = statesTraj.get(i);
        model.realizePosition(s);
        d.time(i+1) = s.getTime();
        for k = 1:nPairs
            p1 = frames{k, 1}.getPositionInGround(s);
            p2 = frames{k, 2}.getPositionInGround(s);
            r = [p1.get(0) - p2.get(0), p1.get(1) - p2.get(1), p1.get(2) - p2.get(2)];
            d.distance(i+1, k) = norm(r - (r * normal') * normal);
        end
    end
    [d.min, idx] = min(d.distance, [], 1);
    d.time_of_min = d.time(idx)';
end


function name = shortName(path)
    name = regexprep(path, '^.*/', '');
end
