#include <chrono>
#include "ModelChecker.h"

#ifdef DSS_WITH_SPOT
#include <spot/twaalgos/translate.hh>
#include <spot/twaalgos/emptiness.hh>
#include "DSSKripke.h"
#include "ParseFormulaFile.h"
#endif

namespace dss {
#ifdef DSS_WITH_SPOT
    bool modelCheckingAvailable() {
        return true;
    }

    PropertyVerdict checkProperty(const std::string &text, ModuleSS *module_ss, PetriNet *petri,
                                  const bool fairness) {
        PropertyVerdict res;
        Formula formula;
        parseFormula(text, formula);
        if (!formula.error.empty()) {
            res.verdict = "ERROR";
            res.reason = formula.error;
            return res;
        }
        // The propositions are resolved on this module only
        const size_t module {module_ss->getIdModule()};
        std::vector<ModuleNames> names(module + 1);
        names[module] = {petri->getPlaceNames(), petri->getTransitionNames()};
        const auto propositions {resolvePropositions(formula.propositions, names)};
        if (!propositions) {
            res.verdict = "ERROR";
            res.reason = "the module " + std::to_string(module) + " has not all the transitions and places of the "
                         "formula (names starting with F, G or X must be double-quoted)";
            return res;
        }
        const auto bdd_dict {spot::make_bdd_dict()};
        spot::translator translator {bdd_dict};
        translator.set_type(spot::postprocessor::BA);
        const spot::twa_graph_ptr automaton {translator.run(formula.negation)};
        res.buchi_states = automaton->num_states();
        const auto kripke {std::make_shared<DSSKripke>(bdd_dict, module_ss, petri, *propositions, fairness)};
        const auto start {std::chrono::steady_clock::now()};
        const bool verified {kripke->intersecting_run(automaton) == nullptr};
        res.time = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        res.verdict = verified ? "VERIFIED" : "VIOLATED";
        return res;
    }
#else
    bool modelCheckingAvailable() {
        return false;
    }

    PropertyVerdict checkProperty(const std::string &, ModuleSS *, PetriNet *, bool) {
        return {"ERROR", "ros2dss has been built without Spot: no model checking", 0, 0};
    }
#endif
}
