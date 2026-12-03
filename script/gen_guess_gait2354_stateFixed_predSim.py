"""Reproduce the paper's MTP-on Case 40 using the local PredSim bundle.

The model folder and the IK motion that builds the hot start (and the
bounds) are copied from the bundle to models/ and inputs/ on first use, and
main.py reads them from there.

Pass --mtp-muscle-torque to add the toe muscle torque to the MTP joints, as
in the native OpenSim model that Moco uses.
"""

import argparse
import ast
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import struct
import sys
from tempfile import mkdtemp


REVISION = "302f006002b5196fb40b35709b231fc69583a985"
CASE = "40"
ROOT = Path(__file__).resolve().parents[1]
REFERENCE_BUNDLE = ROOT / "reference" / "predictsim_mtp_case40"
RESULT_ROOT = ROOT / "results" / "predictsim_mtp"
REQUIREMENTS = Path(__file__).with_name("requirements_predictsim_mtp.txt")
MODEL_DIR = ROOT / "models" / "predictsim_mtp_case40"
INITIAL_IK = ROOT / "inputs" / "IK_average_walking_HGC_mtp.mot"
BUNDLE_MODEL_DIR = "OpenSimModel/new_model/Model"
BUNDLE_IK = "OpenSimModel/templates/IK/IK_average_walking_HGC_mtp.mot"

# Upstream Case 40 gives the MTP joints no muscle torque, although the toe
# muscle polynomials span them. These edits of main.py add that torque to the
# MTP dynamics and to the post-solve MTP torque balance check.
MTP_MUSCLE_TORQUE_EDITS = (
    (
        "            # Trunk.\n"
        "            for joint in trunkJoints:",
        "            # Toe muscle moment arms about the MTP joints.\n"
        "            dMj['mtp_angle_l'] = dMj_l[momentArmIndices['mtp_angle_l'],\n"
        "                                      leftPolynomialJoints.index('mtp_angle_l')]\n"
        "            dMj['mtp_angle_r'] = dMj_r[\n"
        "                [i - nSideMuscles for i in momentArmIndices['mtp_angle_r']],\n"
        "                rightPolynomialJoints.index('mtp_angle_r')]\n"
        "            # Trunk.\n"
        "            for joint in trunkJoints:",
    ),
    (
        "                        0, (passiveTorque_j[joint] +  ",
        "                        ca.sum1(dMj[joint] * Fj[momentArmIndices[joint]]) /\n"
        "                        scalingMtpE.iloc[0][joint], (passiveTorque_j[joint] +",
    ),
    (
        "            passiveTorqueMtp_opt = np.zeros((nMtpJoints, N+1))        \n",
        "            passiveTorqueMtp_opt = np.zeros((nMtpJoints, N+1))\n"
        "            mtpMuscleTorque_opt = np.zeros((nMtpJoints, N+1))\n"
        "            for k in range(N+1):\n"
        "                mtpF_k = normF_opt_nsc[:, k] * mtParameters[0, :]\n"
        "                mtpdM_l = f_polynomial(Qs_opt_nsc[leftPolJointIdx, k],\n"
        "                                       Qds_opt_nsc[leftPolJointIdx, k])[2].full()\n"
        "                mtpdM_r = f_polynomial(Qs_opt_nsc[rightPolJointIdx, k],\n"
        "                                       Qds_opt_nsc[rightPolJointIdx, k])[2].full()\n"
        "                for cj, joint in enumerate(mtpJoints):\n"
        "                    mtpIdx = momentArmIndices[joint]\n"
        "                    if joint == 'mtp_angle_l':\n"
        "                        mtpdM = mtpdM_l[mtpIdx, leftPolynomialJoints.index(joint)]\n"
        "                    else:\n"
        "                        mtpdM = mtpdM_r[[i - nSideMuscles for i in mtpIdx],\n"
        "                                        rightPolynomialJoints.index(joint)]\n"
        "                    mtpMuscleTorque_opt[cj, k] = np.sum(mtpdM * mtpF_k[mtpIdx])\n",
    ),
    (
        "                        0, \n"
        "                        (linearPassiveTorqueMtp_opt[cj, k+1] + ",
        "                        mtpMuscleTorque_opt[cj, k+1] / scalingMtpE.iloc[0][joint],\n"
        "                        (linearPassiveTorqueMtp_opt[cj, k+1] + ",
    ),
)


def reference_bundle():
    manifest_path = REFERENCE_BUNDLE / "bundle_manifest.json"
    if not manifest_path.is_file():
        raise RuntimeError("Local PredSim bundle is missing at {}".format(REFERENCE_BUNDLE))
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    if manifest["revision"] != REVISION or manifest["case"] != CASE:
        raise RuntimeError("Expected predictsim_mtp revision {} and Case {}".format(REVISION, CASE))
    changes = {"modified": [], "missing_display_meshes": []}
    for name, expected in manifest["sha256"].items():
        path = REFERENCE_BUNDLE / name
        if not path.is_file():
            if path.parent.name == "Geometry":
                changes["missing_display_meshes"].append(name)
                continue
            raise RuntimeError("Local PredSim bundle file is missing: {}".format(path))
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            changes["modified"].append(name)
    if any(changes.values()):
        print("Local PredSim bundle differs from the recorded input files:", flush=True)
        print(json.dumps(changes, indent=2), flush=True)
    return REFERENCE_BUNDLE, changes


def model_and_initial_condition(source):
    """Copy the model folder and hot-start IK on first use; return changed copies."""
    if not MODEL_DIR.exists():
        shutil.copytree(source / BUNDLE_MODEL_DIR, MODEL_DIR)
        print("Copied the Case 40 model folder to {}".format(MODEL_DIR), flush=True)
    if not INITIAL_IK.exists():
        shutil.copy2(source / BUNDLE_IK, INITIAL_IK)
        print("Copied the Case 40 hot-start IK to {}".format(INITIAL_IK), flush=True)

    # Later runs use the copies as they are. Report the ones that were edited.
    manifest = json.loads((source / "bundle_manifest.json").read_text(encoding="utf-8"))["sha256"]
    prefix = BUNDLE_MODEL_DIR + "/"
    copies = {BUNDLE_IK: INITIAL_IK}
    copies.update({name: MODEL_DIR / name[len(prefix):] for name in manifest
                   if name.startswith(prefix) and "/Geometry/" not in name})
    changed = []
    for name, path in sorted(copies.items()):
        if not path.is_file():
            raise RuntimeError("Case 40 model file is missing: {}".format(path))
        if hashlib.sha256(path.read_bytes()).hexdigest() != manifest[name]:
            changed.append(str(path.relative_to(ROOT)))
    if changed:
        print("These Case 40 inputs differ from the reference bundle: {}".format(
            ", ".join(changed)), flush=True)
    return changed


def prepare_main(source, run_dir, mtp_muscle_torque):
    path = source / "main.py"
    text = path.read_text(encoding="utf-8")
    if mtp_muscle_torque:
        for old, new in MTP_MUSCLE_TORQUE_EDITS:
            if text.count(old) != 1:
                raise RuntimeError("Cannot apply the MTP muscle torque edit at {!r}".format(
                    old.strip().splitlines()[0]))
            text = text.replace(old, new)
        # Keep the edited source with the results; tracebacks refer to it.
        path = run_dir / "main_mtp_muscle_torque.py"
        path.write_text(text, encoding="utf-8")
    tree = ast.parse(text, filename=str(path))

    # Upstream selects its cases, output root, model folder and hot-start IK
    # in main.py. Keep the hot-start construction, objective, constraints and
    # solver code intact.
    replacements = {"cases": [CASE], "pathTrajectories": str(run_dir),
                    "pathModelFolder": str(MODEL_DIR), "pathIK_walk": str(INITIAL_IK)}
    for assignment in ast.walk(tree):
        if isinstance(assignment, ast.Assign) and len(assignment.targets) == 1:
            target = assignment.targets[0]
            if isinstance(target, ast.Name) and target.id in replacements:
                expression = ast.parse(repr(replacements.pop(target.id)), mode="eval").body
                assignment.value = ast.copy_location(expression, assignment.value)
    if replacements:
        raise RuntimeError("Missing upstream configuration: {}".format(", ".join(replacements)))
    return compile(ast.fix_missing_locations(tree), str(path), "exec")


def compare_result(np, source, run_dir):
    published_path = source / "Results" / ("Case_" + CASE) / "benchmark.json"
    published = json.loads(published_path.read_text(encoding="utf-8"))
    # These pickle-backed arrays were produced by this run.
    result = np.load(run_dir / "optimaltrajectories.npy", allow_pickle=True).item()[CASE]
    stats = np.load(run_dir / ("Case_" + CASE) / "stats.npy", allow_pickle=True).item()
    reproduced = {
        "solver_status": stats["return_status"],
        "success": bool(stats["success"]),
        "iterations": int(stats["iter_count"]),
        "objective": float(result["objective"]),
        "cot_j_per_kg_m": float(result["COT"]),
        "stride_length_m": float(result["stride_length"]),
        "regularization_terms": {
            term: np.asarray(result["objective_terms"][term]).item()
            for term in ("activationDtTerm", "forceDtTerm", "armAccelerationTerm")
        },
    }

    difference = {
        metric: reproduced[metric] - published[metric]
        for metric in ("objective", "cot_j_per_kg_m", "stride_length_m")
    }
    comparison = {"published": published, "reproduced": reproduced, "difference": difference}
    print(json.dumps(comparison, indent=2), flush=True)
    return comparison


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--mtp-muscle-torque", action="store_true",
                        help="add the toe muscle torque to the MTP joints")
    args = parser.parse_args(argv)
    if os.name != "nt" or struct.calcsize("P") != 8:
        raise RuntimeError("The released model DLLs require Windows and 64-bit Python.")
    if sys.version_info[:2] not in ((3, 7), (3, 10)):
        raise RuntimeError("Use Python 3.7 or 3.10 with {}".format(REQUIREMENTS))
    os.environ.setdefault("MPLCONFIGDIR", str(RESULT_ROOT / "mplconfig"))
    try:
        import casadi
        import matplotlib
        import numpy as np
        import pandas
        import scipy
    except ImportError as error:
        raise RuntimeError('Install dependencies with "{}" -m pip install -r "{}"'.format(
            sys.executable, REQUIREMENTS
        )) from error
    if not hasattr(np, "alltrue") or not hasattr(pandas.DataFrame, "append"):
        raise RuntimeError("Install the compatible NumPy and pandas versions in {}".format(REQUIREMENTS))

    source, bundle_changes = reference_bundle()
    input_changes = model_and_initial_condition(source)
    runs = RESULT_ROOT / "runs"
    runs.mkdir(parents=True, exist_ok=True)
    label = "_Case40_mtpMuscle_" if args.mtp_muscle_torque else "_Case40_"
    run_dir = Path(mkdtemp(dir=runs, prefix=datetime.now().strftime("%Y%m%d_%H%M%S") + label))
    versions = {
        "python": platform.python_version(),
        "casadi": casadi.__version__,
        "numpy": np.__version__,
        "pandas": pandas.__version__,
        "scipy": scipy.__version__,
        "matplotlib": matplotlib.__version__,
    }
    report = {
        "revision": REVISION,
        "case": CASE,
        "mtp_muscle_torque": args.mtp_muscle_torque,
        "versions": versions,
        "source": str(source),
        "bundle_changes": bundle_changes,
        "model_folder": str(MODEL_DIR),
        "initial_condition": str(INITIAL_IK),
        "input_changes": input_changes,
    }
    report_path = run_dir / "reproduction.json"
    report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print("predictsim_mtp Case {} ({})\nModel: {}\nInitial condition: {}\nResults: {}".format(
        CASE, REVISION, MODEL_DIR, INITIAL_IK, run_dir), flush=True)

    code = prepare_main(source, run_dir, args.mtp_muscle_torque)
    os.chdir(source)
    sys.path.insert(0, str(source))
    sys.dont_write_bytecode = True
    exec(code, {"__name__": "__main__", "__file__": str(source / "main.py")})

    case_dir = run_dir / ("Case_" + CASE)
    for name in ("motion.mot", "GRF.mot", "w_opt.npy", "stats.npy"):
        if not (case_dir / name).is_file():
            raise RuntimeError("Case 40 did not write {}".format(case_dir / name))
    report["comparison"] = compare_result(np, source, run_dir)
    report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    if not report["comparison"]["reproduced"]["success"]:
        raise RuntimeError("Case 40 did not converge. Inspect the results at {}".format(run_dir))


if __name__ == "__main__":
    main()
