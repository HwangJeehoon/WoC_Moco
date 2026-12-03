#ifndef OSIM_MOCO_GAIT_OBJECTIVE_GOAL_H
#define OSIM_MOCO_GAIT_OBJECTIVE_GOAL_H

#include "osimFixedEffortPropulsionDLL.h"

#include <OpenSim/Moco/MocoGoal/MocoGoal.h>

namespace OpenSim {

class Coordinate;
class GaitObjectiveTerms;

/** Weighted gait objective of predictsim_mtp (main.py) per distance:

    value = (1 / d) * integral of
            [ w_met metabolic_term + w_act activation_term
            + w_acc joint_acceleration_term + w_pass passive_torque_term
            + w_arm arm_excitation_term + w_reg (activation_derivative_term
              + tendon_force_derivative_term + arm_acceleration_term) ] dt

    d = q(t_final) - q(t_initial) of coordinate_path (pelvis_tx)

The terms are the outputs of the GaitObjectiveTerms component at terms_path.
The integral is divided once by d (main.py: sum(J) / distTraveled). A term
with weight 0 is skipped. Acceleration and regularization are evaluated at
Stage::Acceleration when either has nonzero weight. */
class OSIMFIXEDEFFORTPROPULSION_API MocoGaitObjectiveGoal : public MocoGoal {
    OpenSim_DECLARE_CONCRETE_OBJECT(MocoGaitObjectiveGoal, MocoGoal);

public:
    OpenSim_DECLARE_PROPERTY(terms_path, std::string,
            "Path to the GaitObjectiveTerms component. "
            "Default: /gaitObjectiveTerms.");
    OpenSim_DECLARE_PROPERTY(coordinate_path, std::string,
            "Path to the coordinate whose displacement divides the integral, "
            "e.g. /jointset/ground_pelvis/pelvis_tx.");
    OpenSim_DECLARE_PROPERTY(metabolic_rate_weight, double,
            "Weight of metabolic_term. Default: 500.");
    OpenSim_DECLARE_PROPERTY(activation_weight, double,
            "Weight of activation_term. Default: 2000.");
    OpenSim_DECLARE_PROPERTY(joint_acceleration_weight, double,
            "Weight of joint_acceleration_term. Default: 50000.");
    OpenSim_DECLARE_PROPERTY(passive_torque_weight, double,
            "Weight of passive_torque_term. Default: 1000.");
    OpenSim_DECLARE_PROPERTY(arm_excitation_weight, double,
            "Weight of arm_excitation_term. Default: 0.");
    OpenSim_DECLARE_PROPERTY(regularization_weight, double,
            "Shared weight of activation_derivative_term, "
            "tendon_force_derivative_term, and arm_acceleration_term. "
            "Default: 0.");

    MocoGaitObjectiveGoal() { constructProperties(); }
    MocoGaitObjectiveGoal(std::string name) : MocoGoal(std::move(name)) {
        constructProperties();
    }
    MocoGaitObjectiveGoal(std::string name, double weight)
            : MocoGoal(std::move(name), weight) {
        constructProperties();
    }

protected:
    void initializeOnModelImpl(const Model&) const override;
    void calcIntegrandImpl(
            const IntegrandInput& input, SimTK::Real& integrand) const override;
    void calcGoalImpl(
            const GoalInput& input, SimTK::Vector& goal) const override;
    void printDescriptionImpl() const override;

private:
    void constructProperties();

    mutable SimTK::ReferencePtr<const GaitObjectiveTerms> m_terms;
    mutable SimTK::ReferencePtr<const Coordinate> m_coordinate;
};

} // namespace OpenSim

#endif // OSIM_MOCO_GAIT_OBJECTIVE_GOAL_H
