#include "MocoGaitObjectiveGoal.h"

#include "GaitObjectiveTerms.h"

#include <OpenSim/Simulation/Model/Model.h>

#include <cmath>

using namespace OpenSim;

void MocoGaitObjectiveGoal::constructProperties() {
    constructProperty_terms_path("/gaitObjectiveTerms");
    constructProperty_coordinate_path("");
    constructProperty_metabolic_rate_weight(500.0);
    constructProperty_activation_weight(2000.0);
    constructProperty_joint_acceleration_weight(50000.0);
    constructProperty_passive_torque_weight(1000.0);
    constructProperty_arm_excitation_weight(0.0);
    constructProperty_regularization_weight(0.0);
}

void MocoGaitObjectiveGoal::initializeOnModelImpl(const Model& model) const {
    for (const double w : {get_metabolic_rate_weight(), get_activation_weight(),
                 get_joint_acceleration_weight(), get_passive_torque_weight(),
                 get_arm_excitation_weight(), get_regularization_weight()}) {
        OPENSIM_THROW_IF_FRMOBJ(!std::isfinite(w) || w < 0, Exception,
                "The term weights must be finite and non-negative.");
    }
    m_terms.reset(&model.getComponent<GaitObjectiveTerms>(get_terms_path()));
    m_coordinate.reset(&model.getComponent<Coordinate>(get_coordinate_path()));
    OPENSIM_THROW_IF_FRMOBJ(get_arm_excitation_weight() != 0 &&
                                    m_terms->getProperty_arm_actuator_paths().empty(),
            Exception, "Positive arm_excitation_weight requires arm_actuator_paths.");
    const auto stage = get_joint_acceleration_weight() != 0 ||
                               get_regularization_weight() != 0
                               ? SimTK::Stage::Acceleration
                               : SimTK::Stage::Dynamics;
    setRequirements(1, 1, stage);
}

void MocoGaitObjectiveGoal::calcIntegrandImpl(
        const IntegrandInput& input, SimTK::Real& integrand) const {
    const auto& s = input.state;
    if (get_joint_acceleration_weight() != 0 || get_regularization_weight() != 0) {
        getModel().realizeAcceleration(s);
    } else {
        getModel().realizeDynamics(s);
    }
    integrand = 0;
    if (get_metabolic_rate_weight() != 0) {
        integrand += get_metabolic_rate_weight() * m_terms->calcMetabolicTerm(s);
    }
    if (get_activation_weight() != 0) {
        integrand += get_activation_weight() * m_terms->calcActivationTerm(s);
    }
    if (get_joint_acceleration_weight() != 0) {
        integrand += get_joint_acceleration_weight() *
                     m_terms->calcJointAccelerationTerm(s);
    }
    if (get_passive_torque_weight() != 0) {
        integrand +=
                get_passive_torque_weight() * m_terms->calcPassiveTorqueTerm(s);
    }
    if (get_arm_excitation_weight() != 0) {
        integrand += get_arm_excitation_weight() * m_terms->calcArmExcitationTerm(s);
    }
    if (get_regularization_weight() != 0) {
        integrand += get_regularization_weight() *
                     (m_terms->calcActivationDerivativeTerm(s) +
                      m_terms->calcTendonForceDerivativeTerm(s) +
                      m_terms->calcArmAccelerationTerm(s));
    }
}

void MocoGaitObjectiveGoal::calcGoalImpl(
        const GoalInput& input, SimTK::Vector& goal) const {
    const double displacement = m_coordinate->getValue(input.final_state) -
                                m_coordinate->getValue(input.initial_state);
    goal[0] = input.integral / displacement;
}

void MocoGaitObjectiveGoal::printDescriptionImpl() const {
    log_info("        terms: {}, displacement of: {}", get_terms_path(),
            get_coordinate_path());
    log_info("        weights: metabolic rate {}, activation {}, joint "
             "acceleration {}, passive torque {}, arm excitation {}, "
             "regularization {}",
            get_metabolic_rate_weight(), get_activation_weight(),
            get_joint_acceleration_weight(), get_passive_torque_weight(),
            get_arm_excitation_weight(), get_regularization_weight());
}
