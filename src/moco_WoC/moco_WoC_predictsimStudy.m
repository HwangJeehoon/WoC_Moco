function [study, profile, goalNames] = moco_WoC_predictsimStudy(model, profile, data, options)
% Configure a Moco half-stride problem using the local Case 40 inputs.
% The initial guess is read from options.guessPath. If that file does not
% exist, the Case 40 IK hot start in data is written there first.
    import org.opensim.modeling.*

    arm = ismember(data.coordinateNames, data.armCoordinateNames);
    terms = Component.safeDownCast(OpenSimObject.newInstanceOfType('GaitObjectiveTerms'));
    terms.setName('gaitObjectiveTerms');
    setList(terms, 'muscle_paths', profile.musclePaths);
    setList(terms, 'specific_tensions', num2cell(data.specificTension * 1e6));
    setList(terms, 'slow_twitch_ratios', num2cell(data.slowTwitchRatio));
    setList(terms, 'coordinate_paths', profile.coordinatePaths(~arm));
    setList(terms, 'acceleration_scales', num2cell(data.accelerationScales(~arm)));
    setList(terms, 'passive_force_paths', profile.passiveTorquePaths);
    setList(terms, 'arm_coordinate_paths', profile.coordinatePaths(arm));
    setList(terms, 'arm_acceleration_scales', num2cell(data.accelerationScales(arm)));
    setList(terms, 'arm_actuator_paths', profile.armControlPaths);
    model.addComponent(terms);
    model.finalizeConnections();

    study = MocoStudy();
    study.setName('case40_moco_mtp');
    problem = study.updProblem();
    problem.setModelProcessor(ModelProcessor(model));
    problem.setTimeBounds(0, data.finalTimeBounds(:)');

    % One goal per reported cost. Moco reports each integral using its own
    % quadrature and the optimized implicit accelerations/auxiliary rates.
    goalNames = {'metabolic_rate', 'activation', 'joint_acceleration', ...
        'passive_torque', 'arm_excitation', 'regularization'};
    weights = [options.metabolicRate, options.activation, options.jointAcceleration, ...
        options.passiveTorque, options.armExcitation, options.regularization];
    for i = 1:numel(goalNames)
        goal = MocoGoal.safeDownCast(OpenSimObject.newInstanceOfType('MocoGaitObjectiveGoal'));
        goal.setName(goalNames{i});
        PropertyHelper.setValueString('/gaitObjectiveTerms', goal.updPropertyByName('terms_path'));
        PropertyHelper.setValueString(profile.pelvisCoordinatePath, goal.updPropertyByName('coordinate_path'));
        for j = 1:numel(goalNames)
            PropertyHelper.setValueDouble(weights(j) * (i == j), ...
                goal.updPropertyByName([goalNames{j} '_weight']));
        end
        problem.addGoal(goal);
    end

    speed = MocoGoal.safeDownCast(OpenSimObject.newInstanceOfType('MocoCoordinateAverageSpeedGoal'));
    speed.setName('pelvis_speed_constraint');
    speed.setMode('endpoint_constraint');
    PropertyHelper.setValueString(profile.pelvisCoordinatePath, speed.updPropertyByName('coordinate_path'));
    target = StdVectorMocoBounds();
    target.add(MocoBounds(data.targetSpeed));
    speed.setEndpointConstraintBounds(target);
    problem.addGoal(speed);

    periodic = MocoPeriodicityGoal('half_stride_symmetry');
    for k = 1:numel(data.coordinateNames)
        name = data.coordinateNames{k};
        path = profile.coordinatePaths{k};
        valueBounds = data.positionBounds(:, k)';
        if strcmp(name, 'pelvis_tx')
            problem.setStateInfo([path '/value'], valueBounds, 0);
        else
            problem.setStateInfo([path '/value'], valueBounds);
        end
        problem.setStateInfo([path '/speed'], data.velocityBounds(:, k)');
        opposite = profile.coordinatePaths{strcmp(data.coordinateNames, oppositeSide(name))};
        negate = ismember(name, data.negatedCoordinateNames);
        if ~strcmp(name, 'pelvis_tx')
            addPair(periodic, [path '/value'], [opposite '/value'], negate);
        end
        addPair(periodic, [path '/speed'], [opposite '/speed'], negate);
    end
    for k = 1:numel(data.muscleNames)
        path = profile.musclePaths{k};
        other = profile.musclePaths{strcmp(data.muscleNames, oppositeSide(data.muscleNames{k}))};
        problem.setStateInfo([path '/activation'], [0.05 1]);
        problem.setStateInfo([path '/normalized_tendon_force'], [0 5]);
        addPair(periodic, [path '/activation'], [other '/activation'], false);
        addPair(periodic, [path '/normalized_tendon_force'], [other '/normalized_tendon_force'], false);
    end
    for k = 1:numel(data.armCoordinateNames)
        other = strcmp(data.armCoordinateNames, oppositeSide(data.armCoordinateNames{k}));
        path = profile.armActivationStatePaths{k};
        problem.setStateInfo(path, [-1 1]);
        addPair(periodic, path, profile.armActivationStatePaths{other}, false);
    end
    problem.addGoal(periodic);

    distance = MocoFrameDistanceConstraint();
    distance.setName('joint_center_distance');
    for k = 1:size(profile.jointDistancePairs, 1)
        distance.addFramePair(MocoFrameDistanceConstraintPair( ...
            profile.jointDistancePairs{k,2}, profile.jointDistancePairs{k,3}, ...
            profile.jointDistanceLowerBounds(k), profile.jointDistanceUpperBounds(k)));
    end
    distance.setProjection('plane');
    distance.setProjectionVector(Vec3(0, 1, 0));
    problem.addPathConstraint(distance);

    solver = study.initCasADiSolver();
    solver.set_transcription_scheme('legendre-gauss-radau-3');
    solver.set_multibody_dynamics_mode('implicit');
    % Bound the implicit accelerations directly with the widest Case 40
    % bound. Per-coordinate acceleration output constraints made each
    % constraint Jacobian about 90 times slower, and none of those bounds
    % is active in the published Case 40 solution.
    solver.set_implicit_multibody_acceleration_bounds(MocoBounds( ...
        min(data.accelerationBounds(1,:)), max(data.accelerationBounds(2,:))));
    solver.set_interpolate_control_mesh_interior_points(false);
    solver.set_implicit_auxiliary_derivative_bounds(MocoBounds(-100, 100));
    solver.set_num_mesh_intervals(options.meshIntervals);
    solver.set_optim_solver('ipopt');
    solver.set_optim_convergence_tolerance(options.tolerance);
    solver.set_optim_constraint_tolerance(options.tolerance);
    solver.set_optim_max_iterations(options.maxIterations);
    if ~isfile(options.guessPath)
        seedGuess(solver, profile, data).write(options.guessPath);
        fprintf('Wrote the Case 40 IK hot start to %s\n', options.guessPath);
    end
    solver.setGuessFile(options.guessPath);
    profile.transcriptionScheme = 'legendre-gauss-radau-3';
    profile.negatedCoordinateNames = data.negatedCoordinateNames;
end


function setList(component, name, values)
    import org.opensim.modeling.*
    property = component.updPropertyByName(name);
    for k = 1:numel(values)
        if ischar(values{k})
            PropertyHelper.appendValueString(values{k}, property);
        else
            PropertyHelper.appendValueDouble(values{k}, property);
        end
    end
end


function other = oppositeSide(name)
    other = name;
    if endsWith(name, '_r')
        other(end) = 'l';
    elseif endsWith(name, '_l')
        other(end) = 'r';
    end
end


function addPair(periodic, initial, final, negate)
    import org.opensim.modeling.*
    pair = MocoPeriodicityGoalPair(initial, final);
    if negate
        periodic.addNegatedStatePair(pair);
    else
        periodic.addStatePair(pair);
    end
end


function guess = seedGuess(solver, profile, data)
    import org.opensim.modeling.*
    guess = solver.createGuess('bounds');
    t = data.guessTime(:);
    constant = @(x) Vector.createFromMat(repmat(x, numel(t), 1));
    guess.setNumTimes(numel(t));
    guess.setTime(Vector.createFromMat(t));
    for i = 1:numel(profile.coordinatePaths)
        path = profile.coordinatePaths{i};
        guess.setState([path '/value'], Vector.createFromMat(data.guessPositions(:, i)));
        guess.setState([path '/speed'], Vector.createFromMat(data.guessVelocities(:, i)));
        guess.setDerivative([path '/accel'], Vector.createFromMat(data.guessAccelerations(:, i)));
    end
    for i = 1:numel(profile.musclePaths)
        path = profile.musclePaths{i};
        guess.setState([path '/activation'], constant(data.guessMuscleActivation));
        guess.setState([path '/normalized_tendon_force'], constant(data.guessNormalizedTendonForce));
        % Seed excitation from the original positive activation-rate guess.
        guess.setControl(path, constant(data.guessMuscleActivation + ...
            0.015 * data.guessMuscleActivationDerivative));
    end
    derivatives = guess.getDerivativeNames();
    for i = 0:derivatives.size()-1
        name = char(derivatives.get(i));
        if endsWith(name, 'normalized_tendon_force')
            guess.setDerivative(name, constant(data.guessNormalizedTendonForceDerivative));
        end
    end
    for i = 1:numel(profile.armControlPaths)
        guess.setState(profile.armActivationStatePaths{i}, constant(data.guessArmActivation));
        guess.setControl(profile.armControlPaths{i}, constant(data.guessArmExcitation));
    end
end
