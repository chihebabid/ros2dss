#ifndef DSS_ARCSYNC_H
#define DSS_ARCSYNC_H

#include <cstdint>
#include <string>
#include "NameTable.h"

namespace dss {
    class MetaState;
    class SCC;

    /*
     * A synchronisation arc leaving a metastate of the module.
     *  - its source product: the name of an SCC per module, "-" (any SCC) for the modules that do not take part in
     *    the synchronisation. It is kept by the metastate (see MetaState::getSourceProduct()), only until the arcs
     *    are compacted;
     *  - its label: the name of the fused transition if the module takes part in it, "-" (tau) otherwise. Seen from
     *    a module that does not take part, the synchronisations are indistinguishable: with the same label, the
     *    reduction by bisimulation can merge more metastates;
     *  - its destination metastate.
     * The component of the module in the source product is resolved into an SCC of the source metastate.
     * The label is an id of the NameTable: an arc only holds three words.
     */
    class ArcSync {
    public:
        static inline const std::string tau {"-"};

        ArcSync(MetaState *destination, const uint32_t label, SCC *source_scc)
            : m_destination(destination), m_source_scc(source_scc), m_label(label) {
        }

        [[nodiscard]] const std::string &getTransitionName() const { return NameTable::instance().name(m_label); }
        [[nodiscard]] uint32_t getLabelId() const { return m_label; }

        // True if the module of the metastate of the arc takes part in the synchronisation
        [[nodiscard]] bool isSynchronised() const { return m_label != NameTable::tau_id; }

        // SCC of the module in the source product, nullptr if the module does not take part ("-")
        [[nodiscard]] SCC *getSourceSCC() const { return m_source_scc; }

        [[nodiscard]] MetaState *getMetaStateDest() const { return m_destination; }
        [[nodiscard]] MetaState *getDestination() const { return m_destination; }
        void setDestination(MetaState *destination) { m_destination = destination; }

    private:
        MetaState *m_destination;
        SCC *m_source_scc;
        uint32_t m_label;
    };
}
#endif // DSS_ARCSYNC_H
