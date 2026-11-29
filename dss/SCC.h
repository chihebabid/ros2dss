#ifndef DSS_SCC_H
#define DSS_SCC_H

#include <cstdint>
#include <string>
#include <vector>
#include "Marking.h"

namespace dss {
    class LocalGraph;
    class PetriNet;

    /*
     * A Strongly Connected Component of the local transitions of a local graph (its parent).
     * It is shared by the metastates having this local graph: what depends on a metastate (sync-closure) is stored
     * in the metastate.
     * Its name identifies its markings: the name of its smallest marking (see PetriNet::nameSCCs()). The SCC of a
     * marking only depends on the marking, so two SCCs have the same name iff they have the same markings, even
     * when they belong to different local graphs (or to different processes).
     */
    class SCC {
    public:
        SCC() = default;
        ~SCC() = default;
        SCC(const SCC &) = delete;
        SCC &operator=(const SCC &) = delete;

        [[nodiscard]] size_t getCount() const { return m_list.size(); }
        void addState(Marking *m);
        [[nodiscard]] const std::vector<Marking *> *getListStates() const { return &m_list; }
        // True if both SCCs contain the same markings (they may belong to distinct local graphs)
        [[nodiscard]] bool isEqual(const SCC &scc) const;
        // True if no local transition leaves the SCC. Computed by LocalGraph::computeSCCTarjan()
        // (synchronisations are not local transitions: they are not taken into account)
        [[nodiscard]] bool isTerminal() const { return m_terminal; }
        void setTerminal(bool v) { m_terminal = v; }

        // Position of the SCC in the SCCs of its local graph (LocalGraph::getListSCCs())
        [[nodiscard]] uint32_t getIndex() const { return m_index; }
        void setIndex(const uint32_t index) { m_index = index; }

        [[nodiscard]] LocalGraph *getParent() const { return m_parent; }
        void setParent(LocalGraph *graph) { m_parent = graph; }

        [[nodiscard]] const std::string &getName() const { return m_name; }
        void setName(std::string name) { m_name = std::move(name); }
        // Kept for compatibility: the name does not depend on the net
        [[nodiscard]] const std::string &getName(const PetriNet *) const { return m_name; }

    private:
        std::vector<Marking *> m_list;
        std::string m_name;
        LocalGraph *m_parent {nullptr};
        uint32_t m_index {};
        bool m_terminal {};
    };
}
#endif // DSS_SCC_H
