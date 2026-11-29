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
     * An arc holds three 32-bit words (12 bytes): the id of its destination (MetaState::getId(), resolved by
     * MetaState::byId()), the NameTable id of its label and the index of its source SCC in the local graph of the
     * source metastate (SCC::getIndex()). Most of the memory of the construction is made of these arcs.
     */
    class ArcSync {
    public:
        static inline const std::string tau {"-"};
        static constexpr uint32_t no_scc {UINT32_MAX};

        // Defined in MetaState.h (they need MetaState and SCC)
        ArcSync(const MetaState *destination, uint32_t label, const SCC *source_scc);

        [[nodiscard]] const std::string &getTransitionName() const { return NameTable::instance().name(m_label); }
        [[nodiscard]] uint32_t getLabelId() const { return m_label; }

        // True if the module of the metastate of the arc takes part in the synchronisation
        [[nodiscard]] bool isSynchronised() const { return m_label != NameTable::tau_id; }

        // Index of the SCC of the module in the source product (SCC::getIndex()), no_scc if the module does not take
        // part ("-")
        [[nodiscard]] uint32_t getSourceSCCIndex() const { return m_source_scc; }
        // SCC of the module in the source product, source being the metastate of the arc; nullptr if "-"
        [[nodiscard]] SCC *getSourceSCC(const MetaState &source) const;

        [[nodiscard]] uint32_t getDestinationId() const { return m_destination; }
        [[nodiscard]] MetaState *getDestination() const;
        void setDestination(const MetaState *destination);

    private:
        uint32_t m_destination;
        uint32_t m_label;
        uint32_t m_source_scc;
    };
    static_assert(sizeof(ArcSync) == 12);
}
#endif // DSS_ARCSYNC_H
