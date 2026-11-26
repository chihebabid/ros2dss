#ifndef DSS_MODELCHECKER_H
#define DSS_MODELCHECKER_H

#include <cstdint>
#include <string>
#include <vector>
#include "Propositions.h"

namespace dss {
    class ModuleSS;
    class PetriNet;

    // Result of a property of the formula file
    struct PropertyResult {
        uint32_t index {};        // Position of the property in the file (from 0)
        std::string formula;      // Text of the formula
        int module {-1};          // Module the property is checked on (first module having all its propositions),
                                  // -1 if none: the property is skipped
        size_t buchi_states {};   // States of the Büchi automaton of the negation of the formula
        std::string result;       // VERIFIED, VIOLATED, SKIPPED, ERROR, or empty if checked by another node
        double time {};           // Verification time (s)
        std::string reason;       // Why it is skipped or erroneous

        // Serialisation, to send it to the master node
        [[nodiscard]] std::string toLine() const;
        static PropertyResult fromLine(const std::string &line);
    };

    // True if the model checker is available (ros2dss built with Spot)
    bool modelCheckingAvailable();

    /*
     * Check the LTL\X properties of a file on the state space of the module module_ss.
     * Every property is assigned to the first module having all its atomic propositions (as DSS-Checker does):
     * only the properties assigned to this module are checked, the other ones are returned with an empty result
     * (or SKIPPED if no module has all their propositions).
     * names: places and transitions of every module
     */
    std::vector<PropertyResult> checkProperties(const std::string &file, const std::vector<ModuleNames> &names,
                                                ModuleSS *module_ss, PetriNet *petri, bool fairness);
}

#endif // DSS_MODELCHECKER_H
