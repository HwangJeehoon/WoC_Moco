function [model, profile] = moco_WoC_predictsimModel(source)
% Assemble the native OpenSim adaptation of predictsim_mtp Case 40.
% source contains the local reference bundle and case40_moco_inputs.json.
% The native adaptation uses OpenSim muscle paths and contact forces. The
% original CasADi model also omits muscle moment at the toe coordinates.

    import org.opensim.modeling.*

    modelPath = fullfile(source, 'OpenSimModel', 'new_model', 'Model', ...
        'new_model_scaled_FK_contacts.osim');
    inputsPath = fullfile(source, 'case40_moco_inputs.json');
    if ~isfile(modelPath) || ~isfile(inputsPath)
        error('moco_WoC_predictsimModel:MissingInputs', ...
            'Expected the Case 40 model (%s) and metadata (%s).', modelPath, inputsPath);
    end
    geometryDir = fullfile(fileparts(modelPath), 'Geometry');
    if isfolder(geometryDir)
        ModelVisualizer.addDirToGeometrySearchPaths(geometryDir);
    end
    data = jsondecode(fileread(inputsPath));
    coordinateNames = cellstr(string(data.coordinateNames(:)));
    muscleNames = cellstr(string(data.muscleNames(:)));
    armNames = cellstr(string(data.armCoordinateNames(:)));

    % The source model locks the forearms at 90 degrees, as does the Case 40
    % external function. ModOpReplaceJointsWithWelds would weld them at
    % 0 degrees instead. Weld each radius to its ulna in the locked pose,
    % which leaves the 31 coordinates used in Case 40.
    sourceModel = Model(modelPath);
    state = sourceModel.initSystem();
    forearmJointNames = {'radioulnar_r', 'radioulnar_l'};
    welds = cell(size(forearmJointNames));
    for i = 1:numel(forearmJointNames)
        joint = sourceModel.getJointSet().get(forearmJointNames{i});
        parent = PhysicalFrame.safeDownCast(joint.getParentFrame().findBaseFrame());
        child = PhysicalFrame.safeDownCast(joint.getChildFrame().findBaseFrame());
        lockedPose = child.findTransformBetween(state, parent);
        welds{i} = WeldJoint(forearmJointNames{i}, parent, lockedPose.p(), ...
            lockedPose.R().convertRotationToBodyFixedXYZ(), child, Vec3(0), Vec3(0));
    end
    joints = sourceModel.updJointSet();
    for i = 1:numel(forearmJointNames)
        joints.remove(joints.getIndex(forearmJointNames{i}));
        sourceModel.addJoint(welds{i});
    end
    sourceModel.finalizeConnections();
    processor = ModelProcessor(sourceModel);
    processor.append(ModOpReplaceMusclesWithDeGrooteFregly2016());
    model = processor.process();

    coordinates = model.getCoordinateSet();
    muscles = model.getMuscles();
    if coordinates.getSize() ~= 31 || muscles.getSize() ~= 92 || ...
            numel(coordinateNames) ~= 31 || numel(muscleNames) ~= 92 || numel(armNames) ~= 8
        error('moco_WoC_predictsimModel:UnexpectedModel', ...
            'Case 40 expects 31 coordinates, 92 muscles, and 8 arm actuators.');
    end

    % The cached approximation coefficients use the right-side reference
    % muscle parameters for both sides. Preserve that assignment by name.
    tendonStrainAtOneNormForce = log(6) / 35;
    for i = 1:numel(muscleNames)
        muscle = DeGrooteFregly2016Muscle.safeDownCast(muscles.get(muscleNames{i}));
        muscle.setMaxIsometricForce(data.maxIsometricForce(i));
        muscle.setOptimalFiberLength(data.optimalFiberLength(i));
        muscle.setTendonSlackLength(data.tendonSlackLength(i));
        muscle.setPennationAngleAtOptimalFiberLength(data.pennationAngle(i));
        muscle.setMaxContractionVelocity(data.maxContractionVelocity(i));
        muscle.set_ignore_tendon_compliance(false);
        muscle.set_tendon_compliance_dynamics_mode('implicit');
        % Match the exponent kT=35. The built-in curve uses OpenSim's
        % length offset 1.0 and force offset 0.2.
        muscle.set_tendon_strain_at_one_norm_force(tendonStrainAtOneNormForce);
        muscle.set_ignore_passive_fiber_force(false);
        muscle.set_passive_fiber_strain_at_one_norm_force(0.6);
        muscle.set_active_force_width_scale(1);
        muscle.set_fiber_damping(0);
        muscle.set_ignore_activation_dynamics(false);
        muscle.set_activation_time_constant(0.015);
        muscle.set_deactivation_time_constant(0.06);
    end

    passiveNames = cellstr(string(data.passiveTorqueCoordinateNames(:)));
    if numel(passiveNames) ~= 17
        error('moco_WoC_predictsimModel:UnexpectedPassiveTorques', ...
            'Case 40 expects 17 passive joint torques.');
    end
    for i = 1:numel(passiveNames)
        coefficients = data.limitTorqueCoefficients(i, :);
        thresholds = data.limitTorqueThresholds(i, :);
        expression = sprintf(['%.16g*exp(%.16g*(q%+.16g))' ...
            '%+.16g*exp(%.16g*(q%+.16g))-%.16g*qdot'], ...
            coefficients(1), coefficients(2), -thresholds(2), ...
            coefficients(3), coefficients(4), -thresholds(1), data.limitDamping);
        force = ExpressionBasedCoordinateForce(passiveNames{i}, expression);
        force.setName(['passive_' passiveNames{i}]);
        model.addForce(force);
    end

    % The linear MTP spring and arm damping contribute to the dynamics only.
    for side = {'r', 'l'}
        addSpring(model, ['mtp_angle_' side{1}], ...
            data.toeSpringStiffness, data.toeAdditionalDamping);
    end
    for i = 1:numel(armNames)
        motor = ActivationCoordinateActuator(armNames{i});
        motor.setName(['arm_motor_' armNames{i}]);
        motor.setOptimalForce(data.armTorqueScales(i));
        motor.setMinControl(-1);
        motor.setMaxControl(1);
        motor.set_activation_time_constant(0.035);
        motor.set_default_activation(0);
        model.addForce(motor);
        addSpring(model, armNames{i}, 0, 0.1);
    end
    model.finalizeConnections();

    profile.name = 'predictsim_mtp';
    profile.modelName = 'new_model_scaled_FK_contacts';
    profile.coordinateNames = coordinateNames;
    profile.coordinatePaths = cellfun(@(name) char(coordinates.get(name).getAbsolutePathString()), ...
        coordinateNames, 'UniformOutput', false);
    profile.pelvisCoordinatePath = char(coordinates.get('pelvis_tx').getAbsolutePathString());
    profile.numCoordinates = numel(coordinateNames);
    profile.muscleNames = muscleNames;
    profile.musclePaths = cellfun(@(name) char(muscles.get(name).getAbsolutePathString()), ...
        muscleNames, 'UniformOutput', false);
    profile.numMuscles = numel(muscleNames);
    profile.armCoordinateNames = armNames;
    profile.armControlPaths = strcat('/forceset/arm_motor_', armNames);
    profile.armActivationStatePaths = strcat(profile.armControlPaths, '/activation');
    profile.passiveTorquePaths = strcat('/forceset/passive_', passiveNames);
    profile.contactPaths = struct( ...
        'r', {arrayfun(@(i) sprintf('/forceset/SmoothSphereHalfSpaceForce_s%d_r', i), ...
            1:6, 'UniformOutput', false)}, ...
        'l', {arrayfun(@(i) sprintf('/forceset/SmoothSphereHalfSpaceForce_s%d_l', i), ...
            1:6, 'UniformOutput', false)});
    profile.muscleOps = {};
    profile.muscleOpsText = 'native DGF with implicit tendon compliance and passive fibers';
    profile.jointDistancePairs = {
        'calcaneus', '/bodyset/calcn_r', '/bodyset/calcn_l'
        'femur_hand_r', '/bodyset/femur_r', '/bodyset/hand_r'
        'femur_hand_l', '/bodyset/femur_l', '/bodyset/hand_l'
        'tibia', '/bodyset/tibia_r', '/bodyset/tibia_l'
        'toes', '/bodyset/toes_r', '/bodyset/toes_l'};
    profile.jointDistanceProjectionNormal = [0 1 0];
    profile.jointDistanceLowerBounds = [0.09; 0.18; 0.18; 0.11; 0.10];
    profile.jointDistanceUpperBounds = repmat(2, 5, 1);
end


function addSpring(model, coordinate, stiffness, viscosity)
    import org.opensim.modeling.*

    spring = SpringGeneralizedForce(coordinate);
    spring.setName(['linear_passive_' coordinate]);
    spring.set_stiffness(stiffness);
    spring.set_rest_length(0);
    spring.set_viscosity(viscosity);
    model.addForce(spring);
end
