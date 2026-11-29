function [processor, model, profile] = moco_WoC_modelProcessor(modelPath, profile)
% moco_WoC_modelProcessor
%
%   ModelProcessor(modelPath)에 profile의 근육 모델 변환(profile.muscleOps)을 순서대로 붙인다.
%   최적화(moco_WoC_loop)와 결과 분석(moco_WoC_evalGaitMetrics, moco_WoC_getResult)이 같은
%   변환을 쓰도록 이 함수만 변환을 만든다.
%
%   입력:
%     modelPath : .osim 경로
%     profile   : (선택) moco_WoC_modelProfile 결과. 없으면 modelPath 이름으로 정한다.
%   출력:
%     processor : ModelProcessor (2D는 변환 없이 ModelProcessor(modelPath), 기존과 같다)
%     model     : (요청 시) 변환을 적용한 Model. 변환이 없는 profile(2D)은 기존처럼
%                 Model(modelPath)를 그대로 돌려준다.
%     profile   : 사용한 profile

    import org.opensim.modeling.*
    if nargin < 2 || isempty(profile)
        profile = moco_WoC_modelProfile(modelPath);
    end
    processor = ModelProcessor(modelPath);
    for k = 1:numel(profile.muscleOps)
        processor.append(profile.muscleOps{k}());
    end
    if nargout > 1
        if isempty(profile.muscleOps)
            model = Model(modelPath);
        else
            model = processor.process();
        end
    end
end
