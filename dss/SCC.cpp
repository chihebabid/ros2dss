#include "SCC.h"
#include "LocalGraph.h"

namespace dss {
    void SCC::addState(Marking *m) {
        m->setSCCContainer(this);
        m_list.emplace_back(m);
    }

    bool SCC::isEqual(const SCC &scc) const {
        if (this == &scc) return true;
        if (scc.m_list.size() != m_list.size()) return false;
        if (m_list.empty()) return true;
        if (!m_name.empty() && !scc.m_name.empty()) return m_name == scc.m_name;
        // The marking of this local graph equal to the first marking of scc must belong to this SCC
        const Marking *same {m_parent ? m_parent->existMarking(scc.m_list[0]) : nullptr};
        return same && same->getSCCContainer() == this;
    }
}
