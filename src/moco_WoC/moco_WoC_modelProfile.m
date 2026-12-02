function P = moco_WoC_modelProfile(modelRef)
% moco_WoC_modelProfile
%
%   stateFixed 파이프라인(WoC_moco_main, moco_WoC_loop, moco_WoC_getResult,
%   moco_WoC_evalGaitMetrics, WoC_moco_runStateFixedCases)이 모델마다 다르게 쓰는
%   좌표 경로, 접촉력 목록, 근육 모델 변환, bound, 분석 설정을 한 곳에 둔다.
%   최적화 적분기, guess 평가, GRF 추출, CoT/추진력 재계산, summary가 모두 같은
%   접촉력 목록(P.contactPaths)과 같은 근육 변환(P.muscleOps, moco_WoC_modelProcessor)을 쓴다.
%
%   입력:
%     modelRef : 모델 파일 이름 또는 경로 ('2D_gait_AFO_pc.osim',
%                'gait2354_afo_extraContact.osim', 주입 모델 '<...>/gait2354_afo_extraContact_1.osim'
%                등) 또는 이 함수가 돌려준 profile struct (그대로 돌려준다).
%   출력 P (struct):
%     name                 : '2D' | 'gait2354'
%     pelvisCoordinatePath : 전진 좌표 경로 (v_avg, 거리 bound, 주기성 제외)
%     contactPaths.r/.l    : 발마다 먼저 합산하는 SmoothSphereHalfSpaceForce 절대 경로
%     muscleOps            : ModelProcessor에 붙이는 ModelOperator 생성 함수 (cell, 순서대로)
%     jointDistancePairs   : 좌우 관절 중심 거리 하한을 거는 frame 쌍 {이름, frame1, frame2}
%                            (n x 3 cell, 2D는 비어 있음; 하한 값은 opts.mocoJointDistanceMin)
%     jointDistanceProjectionNormal : 거리를 재는 평면의 법선 (ground 좌표)
%     나머지 필드는 아래 정의 참고.
%
%   모델 이름(주입 모델의 _<iter> 접미사 제외)이 gait2354_afo_extraContact이면 'gait2354',
%   그 외에는 기존 동작인 '2D' profile이다.

    if isstruct(modelRef)
        P = modelRef;
        return;
    end
    [~, fileName] = fileparts(char(modelRef));
    baseName = regexprep(fileName, '_\d+$', '');   % 주입 모델 gait2354_afo_extraContact_1 -> ..._extraContact

    if strcmp(baseName, 'gait2354_afo_extraContact')
        P = gait2354Profile();
    else
        P = twoDProfile();
    end
    P.modelName = baseName;
end


function P = twoDProfile()
% 기존 2D_gait_AFO_pc 계열 동작 (값과 문구는 이전 하드코딩과 같다).
    P.name = '2D';
    P.pelvisCoordinatePath = '/jointset/groundPelvis/pelvis_tx';
    P.contactPaths = struct('r', {{'/contactHeel_r', '/contactFront_r'}}, ...
                            'l', {{'/contactHeel_l', '/contactFront_l'}});
    P.contactDescription = 'heel + front';
    P.contactDefinitionText = 'contactHeel x-force + contactFront x-force on the foot (summed per foot, then gated)';
    P.lumbarControlPaths = {'/lumbarAct'};
    P.periodicControlPaths = {'/lumbarAct'};   % 상태가 없는 control (주기성 control pair)
    % 모델 파일에 DeGrooteFregly2016 근육이 이미 저장돼 있으므로 변환하지 않는다.
    P.muscleOps = {};
    P.muscleOpsText = 'none (model file stores DeGrooteFregly2016 muscles)';
    P.supportedGaitModes = {'modeSym', 'modeAsym'};
    P.supportedOptModes = {'modeWoC', 'modeOff', 'modeSpline', 'modeTorqAmp'};
    P.requiresGuess = false;                        % 없으면 inputs/guess_init_* 기본값
    P.analysisSetupFile = 'analysis_setup.xml';
    P.analysisPrefix = '2D_gait_AFO_pc';            % analysis_setup.xml의 AnalyzeTool name
    P.comFileSuffix = '_PointKinematics_CoM_pos.sto';
    P.comColumns = {'state_0', 'state_1', 'state_2'};
    P.idExtraExcludedForces = {};                   % 기존 ID 설정 그대로 (Muscles만 제외)
    P.effortDefinition = 'int sum_c u_c^2 dt / d_COM; excludes AFO_r and AFO_l; includes lumbarAct';
    P.effortDefinitionShort = 'int sum_c u_c^2 dt / d_COM; excludes AFO_r/AFO_l; includes lumbarAct';
    P.effortControlLines = {
        '    c = model controls excluding AFO_r/AFO_l, weight 1: 18 muscle excitations and'
        '        lumbarAct (CoordinateActuator, optimal force 1, control = N*m). No reserve actuators.'};
    P.coordinateBoundsDeg = {};                     % 2D bound는 moco_WoC_loop의 기존 코드
    P.translationBounds = {};
    % 평면 모델이라 좌우 분절이 같은 평면에 겹쳐 그려지므로 관절 중심 거리 제약을 쓰지 않는다.
    P.jointDistancePairs = cell(0, 3);
    P.jointDistanceProjectionNormal = [0 1 0];
end


function P = gait2354Profile()
% gait2354_afo_extraContact (3D, 19 좌표: subtalar/mtp weld, Thelen 근육 54개,
% AFO PathActuator 2개, 발당 SmoothSphereHalfSpaceForce 6개). modeAsym + modeOff만 지원.
    P.name = 'gait2354';
    P.pelvisCoordinatePath = '/jointset/ground_pelvis/pelvis_tx';
    % 접촉력은 root <components>에 있다 (s1-s4: calcn, s5-s6: toes).
    P.contactPaths = struct( ...
        'r', {arrayfun(@(k) sprintf('/SmoothSphereHalfSpaceForce_s%d_r', k), 1:6, 'UniformOutput', false)}, ...
        'l', {arrayfun(@(k) sprintf('/SmoothSphereHalfSpaceForce_s%d_l', k), 1:6, 'UniformOutput', false)});
    P.contactDescription = 'sum of 6 spheres s1-s6';
    P.contactDefinitionText = ['sum of the x-forces of SmoothSphereHalfSpaceForce_s1..s6 on the foot ', ...
        '(6 contact forces summed per foot, then gated)'];
    % 몸통은 근육(ercspn, intobl, extobl)으로 움직이며 lumbar 토크 구동기가 없다.
    P.lumbarControlPaths = {};
    P.periodicControlPaths = {};   % 모든 optimization control이 근육이며 activation 상태가 주기적이다
    % full26 초기값을 만든 것과 같은 Thelen2003 -> DeGrooteFregly2016 변환
    % (Moco/moco_gait2354/scripts/moco_WoC_loop_gait2354.m, reserve 없음).
    P.muscleOps = {
        @() org.opensim.modeling.ModOpIgnoreTendonCompliance()
        @() org.opensim.modeling.ModOpReplaceMusclesWithDeGrooteFregly2016()
        @() org.opensim.modeling.ModOpIgnorePassiveFiberForcesDGF()
        @() org.opensim.modeling.ModOpScaleActiveFiberForceCurveWidthDGF(1.5)};
    P.muscleOpsText = ['ModOpIgnoreTendonCompliance; ModOpReplaceMusclesWithDeGrooteFregly2016; ', ...
        'ModOpIgnorePassiveFiberForcesDGF; ModOpScaleActiveFiberForceCurveWidthDGF(1.5)'];
    P.muscleActiveForceWidthScale = 1.5;
    P.numCoordinates = 19;
    P.numMuscles = 54;
    % 반주기 대칭(modeSym)은 3D 좌우 대응과 반사 부호(pelvis_list/rotation/tz, lumbar_bending/
    % rotation)를 검증하지 않았으므로 막는다. modeWoC/modeSpline/modeTorqAmp는 2D 분석 파일과
    % 2D GRF 입력을 쓰므로 막는다.
    P.supportedGaitModes = {'modeAsym'};
    P.supportedOptModes = {'modeOff'};
    P.requiresGuess = true;                         % 2D 기본 guess를 쓰지 않는다
    P.analysisSetupFile = 'analysis_setup_gait2354.xml';
    P.analysisPrefix = 'gait2354_afo_extraContact'; % analysis_setup_gait2354.xml의 AnalyzeTool name
    % 실제 전체 모델 질량중심 (BodyKinematics center_of_mass)
    P.comFileSuffix = '_BodyKinematics_pos_global.sto';
    P.comColumns = {'center_of_mass_X', 'center_of_mass_Y', 'center_of_mass_Z'};
    % ID는 모델 접촉력을 빼고 GRF 파일(같은 접촉력에서 만든 외력)만 적용한다. 모델에 저장된
    % passive joint torque 13개 (moco_WoC_gaitObjective)도 빼서 ID 결과가 이전처럼 순 관절
    % 모멘트(근육 + passive)로 남게 한다.
    gaitObjective = moco_WoC_gaitObjective('spec');
    P.idExtraExcludedForces = [regexprep([P.contactPaths.r, P.contactPaths.l], '^/', ''), ...
        {gaitObjective.passive.force}];
    P.effortDefinition = ['int sum_c u_c^2 dt / d_COM; excludes AFO_r and AFO_l; ', ...
        '54 muscle excitations (no torque actuators)'];
    P.effortDefinitionShort = 'int sum_c u_c^2 dt / d_COM; excludes AFO_r/AFO_l; 54 muscles, no lumbarAct';
    P.effortControlLines = {
        '    c = model controls excluding AFO_r/AFO_l, weight 1: 54 muscle excitations'
        '        (DeGrooteFregly2016 after ModelProcessor ops; trunk is muscle-driven). No reserve or torque actuators.'};
    % 좌표 value 상태의 최적화 hard bound (setStateInfo로 /value에 건다). 회전 [deg], 이름에 _r/_l이
    % 없으면 같은 이름 또는 <이름>_r/<이름>_l 좌표 (hip/knee/ankle은 좌우 같은 값): 11행 -> 회전
    % 좌표 16개. pelvis_list, hip_flexion, hip_adduction, knee_angle, ankle_angle, lumbar_bending,
    % lumbar_rotation은 원본 최적화(predictsim_mtp)의 hard bound 값이고, pelvis_tilt,
    % pelvis_rotation, hip_rotation, lumbar_extension은 이전 값 그대로다. pelvis_tx는 시간/거리 bound.
    % 이 표는 모델 XML의 Coordinate range (gait2354는 모두 clamped=false라 최적화 bound가 아니며
    % hip_flexion range는 +-120 deg)나 passive torque 식의 theta_lower/theta_upper
    % (moco_WoC_gaitObjective spec.passive)와 별개이며, 그 값들은 바꾸지 않는다.
    P.coordinateBoundsDeg = {
        'pelvis_tilt',      [-20, 20]
        'pelvis_list',      [-25, 20]
        'pelvis_rotation',  [-20, 20]
        'hip_flexion',      [-110, 121]
        'hip_adduction',    [-40, 40]
        'hip_rotation',     [-30, 30]
        'knee_angle',       [-120, 10]
        'ankle_angle',      [-80, 77]
        'lumbar_extension', [-30, 20]
        'lumbar_bending',   [-25, 30]
        'lumbar_rotation',  [-40, 40]};
    P.translationBounds = {     % [m]
        'pelvis_ty', [0.75, 1.25]
        'pelvis_tz', [-0.2, 0.2]};
    % 좌우 관절 중심 거리 하한 (opts.mocoJointDistanceMin을 줄 때만, 이 순서로 하한 [m]).
    % knee/ankle의 child frame offset이 0이므로 tibia/talus 원점이 무릎/발목 관절 중심이다.
    % 거리는 수평면(ground x-z, 법선 +Y)에 투영해 잰다: 정강이는 거의 수직이라 3D 점 거리는
    % 높이 차가 있을 때 한 정강이가 다른 정강이를 지나가는 것을 막지 못한다.
    P.jointDistancePairs = {
        'knee',  '/bodyset/tibia_r', '/bodyset/tibia_l'
        'ankle', '/bodyset/talus_r', '/bodyset/talus_l'};
    P.jointDistanceProjectionNormal = [0 1 0];
end
