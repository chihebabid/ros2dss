//
// Created by chiheb on 09/08/24.
//
#include <sstream>
#include <spot/tl/parse.hh>
#include <spot/tl/apcollect.hh>
#include "ParseFormulaFile.h"
#include "Propositions.h"

namespace dss {
    ParseFormulaFile::ParseFormulaFile(const std::string &fileName) : m_file(fileName) {
    }

    void parseFormula(const std::string &text, Formula &f) {
        f = {};
        const auto first {text.find_first_not_of(" \t\r")};
        const auto last {text.find_last_not_of(" \t\r")};
        f.text = first == std::string::npos ? std::string {} : text.substr(first, last - first + 1);
        // Comparisons "place op number" (state-based propositions, LTSmin syntax) become quoted atomic propositions
        spot::parsed_formula pf {spot::parse_infix_psl(quoteComparisons(f.text))};
        std::ostringstream errors;
        if (pf.format_errors(errors)) {
            f.error = "syntax error: " + errors.str();
            return;
        }
        if (!pf.f.is_ltl_formula()) {
            f.error = "only LTL formulas are supported";
            return;
        }
        spot::atomic_prop_set p_list;
        spot::atomic_prop_collect(pf.f, &p_list);
        for (const auto &ap: p_list) f.propositions.insert(ap.ap_name());
        f.negation = spot::formula::Not(pf.f);
    }

    bool ParseFormulaFile::getNext(Formula &f) {
        std::string input;
        while (std::getline(m_file, input)) {
            const auto first {input.find_first_not_of(" \t\r")};
            if (first == std::string::npos || input[first] == '#') continue;
            parseFormula(input, f);
            return true;
        }
        return false;
    }
}
