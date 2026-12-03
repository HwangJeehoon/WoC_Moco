#include "GaitObjectiveTerms.h"

#include <OpenSim/Actuators/DeGrooteFregly2016Muscle.h>
#include <OpenSim/Simulation/Model/Model.h>
#include <OpenSim/Simulation/Model/Muscle.h>

#include <algorithm>
#include <cmath>

using namespace OpenSim;

GaitObjectiveTerms::GaitObjectiveTerms() { constructProperties(); }

void GaitObjectiveTerms::constructProperties() {
    constructProperty_muscle_paths();
    constructProperty_specific_tensions();
    constructProperty_slow_twitch_ratios();
    constructProperty_muscle_density(1059.7);
    constructProperty_smoothing_constant(10.0);
    constructProperty_coordinate_paths();
    constructProperty_acceleration_scales();
    constructProperty_passive_force_paths();
    constructProperty_arm_coordinate_paths();
    constructProperty_arm_acceleration_scales();
    constructProperty_arm_actuator_paths();
}

void GaitObjectiveTerms::extendFinalizeFromProperties() {
    Super::extendFinalizeFromProperties();
    const int numMuscles = getProperty_muscle_paths().size();
    OPENSIM_THROW_IF_FRMOBJ(numMuscles == 0 ||
                                    getProperty_specific_tensions().size() !=
                                            numMuscles ||
                                    getProperty_slow_twitch_ratios().size() !=
                                            numMuscles,
            Exception,
            "muscle_paths must not be empty, and specific_tensions and "
            "slow_twitch_ratios must have one value per muscle.");
    for (int i = 0; i < numMuscles; ++i) {
        const double sigma = get_specific_tensions(i);
        const double ratio = get_slow_twitch_ratios(i);
        OPENSIM_THROW_IF_FRMOBJ(!std::isfinite(sigma) || sigma <= 0 ||
                                        !std::isfinite(ratio) || ratio < 0 ||
                                        ratio > 1,
                Exception,
                fmt::format("Muscle '{}': specific tension must be positive "
                            "and the slow-twitch ratio in [0, 1].",
                        get_muscle_paths(i)));
    }
    OPENSIM_THROW_IF_FRMOBJ(!std::isfinite(get_muscle_density()) ||
                                    get_muscle_density() <= 0 ||
                                    !std::isfinite(get_smoothing_constant()) ||
                                    get_smoothing_constant() <= 0,
            Exception,
            "muscle_density and smoothing_constant must be positive.");
    const int numCoordinates = getProperty_coordinate_paths().size();
    OPENSIM_THROW_IF_FRMOBJ(numCoordinates == 0 ||
                                    getProperty_acceleration_scales().size() !=
                                            numCoordinates,
            Exception,
            "coordinate_paths must not be empty, and acceleration_scales "
            "must have one value per coordinate.");
    for (int i = 0; i < numCoordinates; ++i) {
        const double scale = get_acceleration_scales(i);
        OPENSIM_THROW_IF_FRMOBJ(!std::isfinite(scale) || scale <= 0, Exception,
                fmt::format("Coordinate '{}': acceleration scale must be "
                            "positive.",
                        get_coordinate_paths(i)));
    }
    OPENSIM_THROW_IF_FRMOBJ(getProperty_passive_force_paths().size() == 0,
            Exception, "passive_force_paths must not be empty.");
    const int numArmCoordinates = getProperty_arm_coordinate_paths().size();
    OPENSIM_THROW_IF_FRMOBJ(
            getProperty_arm_acceleration_scales().size() != numArmCoordinates,
            Exception,
            "arm_acceleration_scales must have one value per arm coordinate.");
    for (int i = 0; i < numArmCoordinates; ++i) {
        const double scale = get_arm_acceleration_scales(i);
        OPENSIM_THROW_IF_FRMOBJ(!std::isfinite(scale) || scale <= 0, Exception,
                fmt::format("Arm coordinate '{}': acceleration scale must "
                            "be positive.", get_arm_coordinate_paths(i)));
    }
}

void GaitObjectiveTerms::extendConnectToModel(Model& model) {
    Super::extendConnectToModel(model);
    m_muscles.clear();
    m_muscleMasses.clear();
    for (int i = 0; i < getProperty_muscle_paths().size(); ++i) {
        const auto& muscle = model.getComponent<Muscle>(get_muscle_paths(i));
        m_muscles.emplace_back(&muscle);
        // predictsim_mtp main.py: Fmax lopt rho / sigma.
        m_muscleMasses.push_back(muscle.getMaxIsometricForce() *
                                 muscle.getOptimalFiberLength() *
                                 get_muscle_density() /
                                 get_specific_tensions(i));
    }
    m_coordinates.clear();
    for (int i = 0; i < getProperty_coordinate_paths().size(); ++i) {
        m_coordinates.emplace_back(
                &model.getComponent<Coordinate>(get_coordinate_paths(i)));
    }
    m_passiveForces.clear();
    for (int i = 0; i < getProperty_passive_force_paths().size(); ++i) {
        const auto& force =
                model.getComponent<Force>(get_passive_force_paths(i));
        const auto outputs = force.getOutputNames();
        OPENSIM_THROW_IF_FRMOBJ(std::find(outputs.begin(), outputs.end(),
                                        "force_magnitude") == outputs.end(),
                Exception,
                fmt::format("Force '{}' has no output 'force_magnitude'.",
                        get_passive_force_paths(i)));
        m_passiveForces.emplace_back(&force);
    }
    m_armCoordinates.clear();
    for (int i = 0; i < getProperty_arm_coordinate_paths().size(); ++i) {
        m_armCoordinates.emplace_back(
                &model.getComponent<Coordinate>(get_arm_coordinate_paths(i)));
    }
    m_armActuators.clear();
    for (int i = 0; i < getProperty_arm_actuator_paths().size(); ++i) {
        m_armActuators.emplace_back(
                &model.getComponent<ScalarActuator>(get_arm_actuator_paths(i)));
    }
}

double GaitObjectiveTerms::calcMetabolicRate(
        const SimTK::State& s, int i) const {
    const Muscle& muscle = *m_muscles[i];
    const double mass = m_muscleMasses[i];
    const double ratio = get_slow_twitch_ratios(i);
    const double b = get_smoothing_constant();

    // main.py calls the model with the activation as the excitation.
    const double activation = muscle.getActivation(s);
    const double excitation = activation;
    const double normFiberLength = muscle.getNormalizedFiberLength(s);
    const double fiberVelocity = muscle.getFiberVelocity(s);
    const double activeFiberForce = muscle.getActiveFiberForce(s);
    const double passiveFiberForce = muscle.getPassiveFiberForce(s);
    const double normActiveFiberLengthForce =
            muscle.getActiveForceLengthMultiplier(s);

    const double slowTwitchExcitation =
            ratio * std::sin(0.5 * SimTK::Pi * excitation);
    const double fastTwitchExcitation =
            (1 - ratio) * (1 - std::cos(0.5 * SimTK::Pi * excitation));
    // Activation heat (decay function 1) and maintenance heat (fiber length
    // dependence = normalized fiber length).
    const double activationHeatRate =
            mass * (40 * slowTwitchExcitation + 133 * fastTwitchExcitation);
    const double maintenanceHeatRate =
            mass * normFiberLength *
            (74 * slowTwitchExcitation + 111 * fastTwitchExcitation);
    // Shortening heat with the force-dependent proportionality constant.
    const double fiberForceTotal = activeFiberForce + passiveFiberForce;
    const double lengthening = 0.5 + 0.5 * std::tanh(b * fiberVelocity);
    const double shortening = 1 - lengthening;
    const double isometricForce = activation * muscle.getMaxIsometricForce() *
                                  normActiveFiberLengthForce;
    double alpha = 0.16 * isometricForce + 0.18 * fiberForceTotal;
    alpha = alpha + (-alpha + 0.157 * fiberForceTotal) * lengthening;
    const double shorteningHeatRate = -alpha * fiberVelocity;
    // Mechanical work without the negative (lengthening) part.
    const double mechanicalWorkRate =
            -activeFiberForce * fiberVelocity * shortening;
    // Total power is non-negative: raise the shortening heat if necessary.
    const double totalBeforeClamp = activationHeatRate + maintenanceHeatRate +
                                    shorteningHeatRate + mechanicalWorkRate;
    const double negative = 0.5 + 0.5 * std::tanh(b * (-totalBeforeClamp));
    const double shorteningHeatRateClamp =
            shorteningHeatRate - totalBeforeClamp * negative;
    // The total heat rate does not drop below 1 W/kg.
    double heatRate =
            (activationHeatRate + maintenanceHeatRate + shorteningHeatRateClamp) /
            mass;
    heatRate += (-heatRate + 1) * (0.5 + 0.5 * std::tanh(b * (1 - heatRate)));
    heatRate *= mass;
    return heatRate + mechanicalWorkRate;
}

double GaitObjectiveTerms::calcMetabolicTerm(const SimTK::State& s) const {
    double sum = 0;
    for (int i = 0; i < (int)m_muscles.size(); ++i) {
        const double rate = calcMetabolicRate(s, i);
        sum += rate * rate;
    }
    return sum / ((double)m_muscles.size() * getModel().getTotalMass(s));
}

double GaitObjectiveTerms::calcMuscleMetabolicRate(
        const SimTK::State& s) const {
    double sum = 0;
    for (int i = 0; i < (int)m_muscles.size(); ++i) {
        sum += calcMetabolicRate(s, i);
    }
    return sum;
}

double GaitObjectiveTerms::calcActivationTerm(const SimTK::State& s) const {
    double sum = 0;
    for (const auto& muscle : m_muscles) {
        const double a = muscle->getActivation(s);
        sum += a * a;
    }
    return sum / (double)m_muscles.size();
}

double GaitObjectiveTerms::calcJointAccelerationTerm(
        const SimTK::State& s) const {
    double sum = 0;
    for (int i = 0; i < (int)m_coordinates.size(); ++i) {
        const double scaled = m_coordinates[i]->getAccelerationValue(s) /
                              get_acceleration_scales(i);
        sum += scaled * scaled;
    }
    return sum / (double)m_coordinates.size();
}

double GaitObjectiveTerms::calcPassiveTorqueTerm(const SimTK::State& s) const {
    double sum = 0;
    for (const auto& force : m_passiveForces) {
        const double torque =
                force->getOutputValue<double>(s, "force_magnitude");
        sum += torque * torque;
    }
    return sum / (double)m_passiveForces.size();
}

double GaitObjectiveTerms::calcArmExcitationTerm(const SimTK::State& s) const {
    if (m_armActuators.empty()) return 0;
    double sum = 0;
    for (const auto& actuator : m_armActuators) {
        const double excitation = actuator->getControl(s);
        sum += excitation * excitation;
    }
    return sum / (double)m_armActuators.size();
}

double GaitObjectiveTerms::calcActivationDerivativeTerm(
        const SimTK::State& s) const {
    const std::string activation = "activation";
    double sum = 0;
    for (const auto& muscle : m_muscles) {
        const double scaled =
                muscle->getStateVariableDerivativeValue(s, activation) / 100.0;
        sum += scaled * scaled;
    }
    return sum / (double)m_muscles.size();
}

double GaitObjectiveTerms::calcTendonForceDerivativeTerm(
        const SimTK::State& s) const {
    double sum = 0;
    for (const auto& muscle : m_muscles) {
        const auto* dgf =
                dynamic_cast<const DeGrooteFregly2016Muscle*>(&*muscle);
        OPENSIM_THROW_IF_FRMOBJ(!dgf, Exception,
                fmt::format("Normalized tendon-force derivative requires a "
                            "DeGrooteFregly2016Muscle, got '{}'.",
                        muscle->getAbsolutePathString()));
        const double scaled = dgf->getNormalizedTendonForceDerivative(s) / 100.0;
        sum += scaled * scaled;
    }
    return sum / (double)m_muscles.size();
}

double GaitObjectiveTerms::calcArmAccelerationTerm(const SimTK::State& s) const {
    if (m_armCoordinates.empty()) return 0;
    double sum = 0;
    for (int i = 0; i < (int)m_armCoordinates.size(); ++i) {
        const double scaled = m_armCoordinates[i]->getAccelerationValue(s) /
                              get_arm_acceleration_scales(i);
        sum += scaled * scaled;
    }
    return sum / (double)m_armCoordinates.size();
}
