function moco_WoC_loadFixedEffortPropulsionPlugin()
% moco_WoC_loadFixedEffortPropulsionPlugin
%
%   EffortPropulsionIntegrator / MocoCoordinateAverageSpeedGoal 을 정의한 C++ 플러그인
%   (plugins/osimFixedEffortPropulsion)을 현재 MATLAB 세션의 OpenSim에 로드한다.
%   타입 등록은 라이브러리 로드 시 이루어지므로, component/goal을 만들기
%   전에 호출해야 한다. 같은 세션에서 반복 호출해도 한 번만 로드한다.
%
%   플러그인 라이브러리는 저장소에 없다 (build/ 는 .gitignore). 라이브러리가
%   없으면 build_osimFixedEffortPropulsion 으로 먼저 빌드한다 (CMake, Visual
%   Studio 2022 C++, OpenSim 4.5.2 설치본 필요, README 참고). 소스(*.cpp, *.h,
%   CMakeLists.txt)가 라이브러리보다 새로우면 다시 빌드하고, 그 빌드가 실패하면
%   (예: 다른 MATLAB 세션이 라이브러리를 쓰는 중) 경고 후 기존 라이브러리를 쓴다.

    persistent loaded
    if ~isempty(loaded)
        return;
    end

    import org.opensim.modeling.*

    pluginDir = char(java.io.File(fullfile(fileparts(mfilename('fullpath')), '..', '..', ...
                         'plugins', 'osimFixedEffortPropulsion')).getCanonicalPath());
    if ispc
        libPath = fullfile(pluginDir, 'build', 'Release', 'osimFixedEffortPropulsion.dll');
    else
        libPath = fullfile(pluginDir, 'build', 'libosimFixedEffortPropulsion.so');
    end
    if ~isfile(libPath)
        fprintf('osimFixedEffortPropulsion 플러그인이 없어 빌드합니다: %s\n', libPath);
        buildPlugin(pluginDir);
        if ~isfile(libPath)
            error('osimFixedEffortPropulsion 빌드 후에도 라이브러리가 없습니다: %s', libPath);
        end
    elseif isStale(pluginDir, libPath)
        fprintf('osimFixedEffortPropulsion 소스가 라이브러리보다 새로워 다시 빌드합니다.\n');
        try
            buildPlugin(pluginDir);
        catch err
            warning('moco_WoC:PluginRebuild', ['osimFixedEffortPropulsion 재빌드 실패, 기존 ', ...
                '라이브러리를 씁니다 (소스 변경이 반영되지 않았을 수 있음): %s'], err.message);
        end
    end

    if ~opensimCommon.LoadOpenSimLibraryExact(libPath)
        error('osimFixedEffortPropulsion 플러그인 로드 실패: %s', libPath);
    end
    loaded = true;
end


function buildPlugin(pluginDir)
% build_osimFixedEffortPropulsion 은 plugins 폴더에 있어 path 에 없다.
    oldPath = addpath(pluginDir);
    restore = onCleanup(@() path(oldPath));
    build_osimFixedEffortPropulsion();
end


function stale = isStale(pluginDir, libPath)
    src = [dir(fullfile(pluginDir, '*.cpp')); dir(fullfile(pluginDir, '*.h')); ...
        dir(fullfile(pluginDir, 'CMakeLists.txt'))];
    lib = dir(libPath);
    stale = ~isempty(src) && max([src.datenum]) > lib.datenum;
end
