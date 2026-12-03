"""Export Case 40's model parameters, bounds and unsolved hot start to MATLAB."""

import argparse
import ast
import json
from pathlib import Path
import sys

import numpy as np


def export_inputs(source, output):
    sys.path.insert(0, str(source))
    from bounds import bounds
    from guesses import hotStart
    from muscleData import passiveTorqueData, slowTwitchRatio, specificTension
    from settings import getSettings
    from utilities import getIK

    main = ast.parse((source / "main.py").read_text(encoding="utf-8"))

    def original_list(name):
        return next(
            ast.literal_eval(node.value)
            for node in ast.walk(main)
            if isinstance(node, ast.Assign)
            and isinstance(node.value, ast.List)
            and any(isinstance(target, ast.Name) and target.id == name for target in node.targets)
        )

    config = getSettings()["40"]
    coordinates = original_list("joints")
    arms = original_list("armJoints")
    limited = original_list("passiveTorqueJoints")
    right_muscles = original_list("muscles")[:-3]
    muscles = [name[:-1] + "l" for name in right_muscles] + right_muscles
    model_name = "new_model_scaled_FK"
    model_dir = source / "OpenSimModel" / "new_model" / "Model"
    mt = np.tile(np.load(model_dir / ("mtParameters_" + model_name + ".npy")), (1, 2))
    ik = source / "OpenSimModel" / "templates" / "IK" / "IK_average_walking_HGC_mtp.mot"
    filtered = getIK(str(ik), coordinates)[1]
    b = bounds(filtered, coordinates, right_muscles, arms, config["targetSpeed"])
    guess = hotStart(
        filtered, config["N"], 3, coordinates, muscles, config["targetSpeed"],
        original_list("periodicQsJointsA"), original_list("periodicQdsJointsA"),
        original_list("periodicOppositeJoints"),
    )
    ub_q, lb_q, s_q, _, _ = b.getBoundsPosition()
    ub_u, lb_u, s_u = b.getBoundsVelocity()
    ub_a, lb_a, s_a = b.getBoundsAcceleration()
    _, _, s_arm = b.getBoundsArmExcitation()
    ub_time, lb_time = b.getBoundsFinalTime()
    guess_duration = guess.getGuessFinalTime()
    coefficients, thresholds = zip(*(passiveTorqueData(joint) for joint in limited))

    def vector(frame):
        return frame.iloc[0].tolist()

    data = {
        "case": "40",
        "coordinateNames": coordinates,
        "armCoordinateNames": arms,
        "muscleNames": muscles,
        "meshIntervals": config["N"],
        "targetSpeed": config["targetSpeed"],
        "finalTimeBounds": [float(lb_time.iloc[0, 0]), float(ub_time.iloc[0, 0])],
        "positionBounds": [vector(lb_q * s_q), vector(ub_q * s_q)],
        "velocityBounds": [vector(lb_u * s_u), vector(ub_u * s_u)],
        "accelerationBounds": [vector(lb_a * s_a), vector(ub_a * s_a)],
        "accelerationScales": vector(s_a),
        "armTorqueScales": vector(s_arm),
        "guessTime": np.linspace(0, guess_duration, config["N"] + 1).tolist(),
        "guessPositions": (guess.getGuessPosition(s_q) * s_q.iloc[0]).to_numpy().tolist(),
        "guessVelocities": (guess.getGuessVelocity(s_u) * s_u.iloc[0]).to_numpy().tolist(),
        "guessAccelerations": (guess.getGuessAcceleration(s_a) * s_a.iloc[0]).to_numpy().tolist(),
        "guessMuscleActivation": 0.1,
        "guessMuscleActivationDerivative": 0.01,
        "guessNormalizedTendonForce": 0.1,
        "guessNormalizedTendonForceDerivative": 0.01,
        "guessArmActivation": 0.1,
        "guessArmExcitation": 0.1,
        "maxIsometricForce": mt[0].tolist(),
        "optimalFiberLength": mt[1].tolist(),
        "tendonSlackLength": mt[2].tolist(),
        "pennationAngle": mt[3].tolist(),
        "maxContractionVelocity": (mt[4] / mt[1]).tolist(),
        "specificTension": np.tile(specificTension(right_muscles), 2).ravel().tolist(),
        "slowTwitchRatio": np.tile(slowTwitchRatio(right_muscles), 2).ravel().tolist(),
        "passiveTorqueCoordinateNames": limited,
        "limitTorqueCoefficients": list(coefficients),
        "limitTorqueThresholds": list(thresholds),
        "limitDamping": 0.1,
        "toeSpringStiffness": 25,
        "toeAdditionalDamping": config["dampingMtp"],
        "negatedCoordinateNames": original_list("periodicOppositeJoints"),
    }
    output.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Local copy of predictsim_mtp Case 40")
    args = parser.parse_args()
    source = args.source.resolve()
    export_inputs(source, source / "case40_moco_inputs.json")
