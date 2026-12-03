#ifndef OSIM_GAIT_OBJECTIVE_TERMS_H
#define OSIM_GAIT_OBJECTIVE_TERMS_H

#include "osimFixedEffortPropulsionDLL.h"

#include <OpenSim/Simulation/Model/ModelComponent.h>

#include <vector>

namespace OpenSim {

class Coordinate;
class Force;
class Muscle;
class ScalarActuator;

/** Unweighted integrands of the predictsim_mtp gait objective (Falisse et al.,
commit 302f006, main.py), evaluated on the model's own states and controls
(used by MocoGaitObjectiveGoal and for reporting through the outputs):

    metabolic_term          = sum_m Edot_m^2 / (N_muscles * model mass)
    activation_term         = mean_m a_m^2
    joint_acceleration_term = mean_c (qdd_c / acceleration_scale_c)^2
    passive_torque_term     = mean_f force_magnitude_f^2
    arm_excitation_term     = mean_arm excitation^2
    activation_derivative_term   = mean_m (activation_dt_m / 100)^2
    tendon_force_derivative_term = mean_m (norm_tendon_force_dt_m / 100)^2
    arm_acceleration_term         = mean_arm (qdd / arm_acceleration_scale)^2
    muscle_metabolic_rate   = sum_m Edot_m   [W, no basal term]

Edot_m [W] is the smooth Bhargava et al. (2004) model of predictsim_mtp
(metabolicEnergyModels.Bhargava2004SmoothedMuscleMetabolics with
use_fiber_length_dep_curve = False,
use_force_dependent_shortening_prop_constant = True,
include_negative_mechanical_work = False), called as in main.py with the
activation as both the excitation and the activation argument:

    slow = r sin(pi/2 a), fast = (1 - r)(1 - cos(pi/2 a))
    Adot = m (40 slow + 133 fast)
    Mdot = m lMtilde (74 slow + 111 fast)
    v+ = 0.5 + 0.5 tanh(b vM), v- = 1 - v+
    alpha = 0.16 a Fmax fl + 0.18 F,  alpha += (-alpha + 0.157 F) v+
    Sdot = -alpha vM,  Wdot = -Fa vM v-
    E0 = Adot + Mdot + Sdot + Wdot
    Sdot -= E0 (0.5 + 0.5 tanh(-b E0))
    H = (Adot + Mdot + Sdot) / m,  H += (1 - H)(0.5 + 0.5 tanh(b (1 - H)))
    Edot = m H + Wdot

with muscle mass m = Fmax lopt rho / sigma (rho = muscle_density, sigma =
specific tension [Pa]), r = slow-twitch ratio, b = smoothing_constant,
lMtilde = normalized fiber length, vM = fiber velocity [m/s], Fa = active
fiber force, F = Fa + passive fiber force, fl = active force-length
multiplier (OpenSim muscle getters of the processed model).

The acceleration and derivative terms require Stage::Acceleration. */
class OSIMFIXEDEFFORTPROPULSION_API GaitObjectiveTerms : public ModelComponent {
    OpenSim_DECLARE_CONCRETE_OBJECT(GaitObjectiveTerms, ModelComponent);

public:
    OpenSim_DECLARE_LIST_PROPERTY(muscle_paths, std::string,
            "Absolute paths of the muscles (every muscle of the model).");
    OpenSim_DECLARE_LIST_PROPERTY(specific_tensions, double,
            "Specific tension sigma of each muscle (Pa), same order.");
    OpenSim_DECLARE_LIST_PROPERTY(slow_twitch_ratios, double,
            "Slow-twitch fiber ratio r in [0, 1] of each muscle, same order.");
    OpenSim_DECLARE_PROPERTY(muscle_density, double,
            "Muscle density rho (kg/m^3). Default: 1059.7.");
    OpenSim_DECLARE_PROPERTY(smoothing_constant, double,
            "Smoothing constant b of the tanh switches. Default: 10.");
    OpenSim_DECLARE_LIST_PROPERTY(coordinate_paths, std::string,
            "Absolute paths of the coordinates of joint_acceleration_term.");
    OpenSim_DECLARE_LIST_PROPERTY(acceleration_scales, double,
            "Positive scale of each coordinate acceleration, same order.");
    OpenSim_DECLARE_LIST_PROPERTY(passive_force_paths, std::string,
            "Absolute paths of the passive forces (output force_magnitude).");
    OpenSim_DECLARE_LIST_PROPERTY(arm_coordinate_paths, std::string,
            "Absolute paths of the coordinates of arm_acceleration_term.");
    OpenSim_DECLARE_LIST_PROPERTY(arm_acceleration_scales, double,
            "Positive scale of each arm coordinate acceleration, same order.");
    OpenSim_DECLARE_LIST_PROPERTY(arm_actuator_paths, std::string,
            "Absolute paths of the scalar actuators of arm_excitation_term.");

    OpenSim_DECLARE_OUTPUT(metabolic_term, double, calcMetabolicTerm,
            SimTK::Stage::Dynamics);
    OpenSim_DECLARE_OUTPUT(activation_term, double, calcActivationTerm,
            SimTK::Stage::Dynamics);
    OpenSim_DECLARE_OUTPUT(joint_acceleration_term, double,
            calcJointAccelerationTerm, SimTK::Stage::Acceleration);
    OpenSim_DECLARE_OUTPUT(passive_torque_term, double, calcPassiveTorqueTerm,
            SimTK::Stage::Dynamics);
    OpenSim_DECLARE_OUTPUT(arm_excitation_term, double, calcArmExcitationTerm,
            SimTK::Stage::Dynamics);
    OpenSim_DECLARE_OUTPUT(activation_derivative_term, double,
            calcActivationDerivativeTerm, SimTK::Stage::Acceleration);
    OpenSim_DECLARE_OUTPUT(tendon_force_derivative_term, double,
            calcTendonForceDerivativeTerm, SimTK::Stage::Acceleration);
    OpenSim_DECLARE_OUTPUT(arm_acceleration_term, double,
            calcArmAccelerationTerm, SimTK::Stage::Acceleration);
    OpenSim_DECLARE_OUTPUT(muscle_metabolic_rate, double,
            calcMuscleMetabolicRate, SimTK::Stage::Dynamics);

    GaitObjectiveTerms();

    double calcMetabolicTerm(const SimTK::State& s) const;
    double calcActivationTerm(const SimTK::State& s) const;
    double calcJointAccelerationTerm(const SimTK::State& s) const;
    double calcPassiveTorqueTerm(const SimTK::State& s) const;
    double calcArmExcitationTerm(const SimTK::State& s) const;
    double calcActivationDerivativeTerm(const SimTK::State& s) const;
    double calcTendonForceDerivativeTerm(const SimTK::State& s) const;
    double calcArmAccelerationTerm(const SimTK::State& s) const;
    double calcMuscleMetabolicRate(const SimTK::State& s) const;
    /// Edot [W] of muscle i (order of muscle_paths).
    double calcMetabolicRate(const SimTK::State& s, int i) const;

protected:
    void extendFinalizeFromProperties() override;
    void extendConnectToModel(Model& model) override;

private:
    void constructProperties();

    std::vector<SimTK::ReferencePtr<const Muscle>> m_muscles;
    std::vector<double> m_muscleMasses;
    std::vector<SimTK::ReferencePtr<const Coordinate>> m_coordinates;
    std::vector<SimTK::ReferencePtr<const Force>> m_passiveForces;
    std::vector<SimTK::ReferencePtr<const Coordinate>> m_armCoordinates;
    std::vector<SimTK::ReferencePtr<const ScalarActuator>> m_armActuators;
};

} // namespace OpenSim

#endif // OSIM_GAIT_OBJECTIVE_TERMS_H
