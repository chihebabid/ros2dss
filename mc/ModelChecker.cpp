#include <chrono>
#include <sstream>
#include "ModelChecker.h"

#ifdef DSS_WITH_SPOT
#include <spot/twaalgos/translate.hh>
#include <spot/twaalgos/emptiness.hh>
#include "DSSKripke.h"
#include "ParseFormulaFile.h"
#endif

namespace dss {
    std::string PropertyResult::toLine() const {
        std::ostringstream out;
        out << index << '\t' << module << '\t' << buchi_states << '\t' << result << '\t' << time << '\t' << reason;
        return out.str();
    }

    PropertyResult PropertyResult::fromLine(const std::string &line) {
        PropertyResult res;
        std::istringstream in {line};
        std::string field;
        std::getline(in, field, '\t');
        res.index = static_cast<uint32_t>(std::stoul(field));
        std::getline(in, field, '\t');
        res.module = std::stoi(field);
        std::getline(in, field, '\t');
        res.buchi_states = std::stoul(field);
        std::getline(in, res.result, '\t');
        std::getline(in, field, '\t');
        res.time = std::stod(field);
        std::getline(in, res.reason);
        return res;
    }

#ifdef DSS_WITH_SPOT
    bool modelCheckingAvailable() {
        return true;
    }

    std::vector<PropertyResult> checkProperties(const std::string &file, const std::vector<ModuleNames> &names,
                                                ModuleSS *module_ss, PetriNet *petri, const bool fairness) {
        std::vector<PropertyResult> results;
        ParseFormulaFile parse_file {file};
        if (!parse_file.isOpen()) return results;
        auto bdd_dict {spot::make_bdd_dict()};
        Formula formula;
        uint32_t index {};
        while (parse_file.getNext(formula)) {
            PropertyResult res;
            res.index = index++;
            res.formula = formula.text;
            if (!formula.error.empty()) {
                res.result = "ERROR";
                res.reason = formula.error;
                results.push_back(std::move(res));
                continue;
            }
            const auto propositions {resolvePropositions(formula.propositions, names)};
            if (!propositions) {
                // Note: Spot reads a name starting with F, G or X (FF1a_1) as an operator applied to the rest
                // (F(F1a_1)): such transition names must be double-quoted in the formula ("FF1a_1")
                res.result = "SKIPPED";
                res.reason = "no module has all the transitions and places of the formula";
                results.push_back(std::move(res));
                continue;
            }
            res.module = static_cast<int>(propositions->module);
            if (propositions->module != module_ss->getIdModule()) {
                results.push_back(std::move(res)); // Checked by the node of its module
                continue;
            }
            spot::translator translator {bdd_dict};
            translator.set_type(spot::postprocessor::BA);
            const spot::twa_graph_ptr automaton {translator.run(formula.negation)};
            res.buchi_states = automaton->num_states();
            const auto kripke {std::make_shared<DSSKripke>(bdd_dict, module_ss, petri, *propositions, fairness)};
            const auto start {std::chrono::steady_clock::now()};
            const bool verified {kripke->intersecting_run(automaton) == nullptr};
            res.time = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
            res.result = verified ? "VERIFIED" : "VIOLATED";
            results.push_back(std::move(res));
        }
        return results;
    }
#else
    bool modelCheckingAvailable() {
        return false;
    }

    std::vector<PropertyResult> checkProperties(const std::string &, const std::vector<ModuleNames> &, ModuleSS *,
                                                PetriNet *, bool) {
        return {};
    }
#endif
}
