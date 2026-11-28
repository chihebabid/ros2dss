#ifndef DSS_MODELCHECKER_H
#define DSS_MODELCHECKER_H

#include <cstddef>
#include <string>
#include "Propositions.h"

namespace dss {
    class ModuleSS;
    class PetriNet;

    // Verdict of a property checked on the state space of a module
    struct PropertyVerdict {
        std::string verdict;       // VERIFIED, VIOLATED or ERROR
        std::string reason;        // Why the property cannot be checked (ERROR)
        size_t buchi_states {};    // States of the Büchi automaton of the negation of the formula
        double time {};            // Verification time (s)
    };

    // True if the model checker is available (ros2dss built with Spot)
    bool modelCheckingAvailable();

    /*
     * Check the LTL\X formula on the state space of the module of module_ss (built and finalised): all its atomic
     * propositions must be transitions or places of this module, otherwise the verdict is ERROR.
     * fairness: executions under fairness of the synchronisations
     */
    PropertyVerdict checkProperty(const std::string &formula, ModuleSS *module_ss, PetriNet *petri, bool fairness);
}

#endif // DSS_MODELCHECKER_H
