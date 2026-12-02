#include "EffortPropulsionIntegrator.h"
#include "GaitObjectiveTerms.h"
#include "MocoCoordinateAverageSpeedGoal.h"
#include "MocoGaitObjectiveGoal.h"

// Register the plugin types when the library is loaded (e.g., with
// opensimCommon.LoadOpenSimLibraryExact), so that OpenSim can create them by
// name and read them from XML.
namespace {
struct Registrar {
    Registrar() {
        OpenSim::Object::registerType(OpenSim::EffortPropulsionIntegrator());
        OpenSim::Object::registerType(OpenSim::MocoCoordinateAverageSpeedGoal());
        OpenSim::Object::registerType(OpenSim::GaitObjectiveTerms());
        OpenSim::Object::registerType(OpenSim::MocoGaitObjectiveGoal());
    }
} registrar;
} // namespace
