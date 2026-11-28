//
// Created by chiheb on 09/08/24.
//

#ifndef DSS_PARSEFORMULAFILE_H
#define DSS_PARSEFORMULAFILE_H

#include <fstream>
#include <set>
#include <string>
#include <spot/tl/formula.hh>

namespace dss {
    // A property of the file, and the negation of its formula
    struct Formula {
        std::string text;                 // As written in the file
        spot::formula negation;           // Negation of the formula
        std::set<std::string> propositions;
        std::string error;                // Not empty if the formula cannot be parsed
    };

    // Parse the text of a property into f (f.error is set if it cannot be parsed)
    void parseFormula(const std::string &text, Formula &f);

    // Reads the LTL properties of a file: one formula per line (empty lines and lines starting with # are skipped)
    class ParseFormulaFile {
    public:
        explicit ParseFormulaFile(const std::string &fileName);

        [[nodiscard]] bool isOpen() const { return m_file.is_open(); }

        // Next property; false at the end of the file
        bool getNext(Formula &f);

    private:
        std::ifstream m_file;
    };
}

#endif //DSS_PARSEFORMULAFILE_H
