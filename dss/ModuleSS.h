//
// Created by chiheb on 13/07/22.
//

#ifndef DISTRIBUTEDSTATESPACE_MODULESS_H
#define DISTRIBUTEDSTATESPACE_MODULESS_H

#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include "ArrayModel.h"
#include "MetaState.h"
#include "NameUtils.h"

namespace dss {
    // Size of the state space of a module
    struct ModuleStats {
        size_t metastates {};    // meta-states of the module
        size_t sccs {};          // SCCs, summed over the meta-states
        size_t sync_arcs {};     // synchronisation arcs leaving the meta-states
        size_t local_arcs {};    // local arcs, summed over the meta-states
        size_t states {};        // markings, summed over the meta-states (a marking shared by k counts k times)
        size_t stored_states {}; // markings actually stored (once per distinct local graph)
        size_t local_graphs {};  // distinct local graphs stored
        size_t built_metastates {}; // meta-states built, before the reduction
    };

    // State space of one module: its metastates
    class ModuleSS {
    public:
        explicit ModuleSS(size_t id) : m_id_module(id) {}
        ~ModuleSS();
        ModuleSS(const ModuleSS &) = delete;
        ModuleSS &operator=(const ModuleSS &) = delete;

        // Insert a new metastate (named before or after its insertion, see indexName())
        bool insertMS(MetaState *ms);

        // Record the name of ms in the name index (to call once ms is named)
        void indexName(MetaState *ms);

        // Metastate named productscc, or into which a metastate named productscc has been merged; nullptr if none.
        // The name is given by its NameTable ids, or by its SCC names
        MetaState *findMetaState(const ArrayModel<uint32_t> &productscc) const;
        MetaState *findMetaState(const ArrayModel<std::string> &productscc) const;
        MetaState *findMetaState(const std::vector<std::string> &productscc) const;

        [[nodiscard]] size_t getMetaStateCount() const { return m_metastates.size(); }
        [[nodiscard]] MetaState *getMetaState(const size_t pos) const { return m_metastates[pos]; }
        std::vector<MetaState *> &getLMetaState() { return m_metastates; }
        [[nodiscard]] size_t getIDModule() const { return m_id_module; }
        [[nodiscard]] size_t getIdModule() const { return m_id_module; }

        // Record the initial state of the module: the name of the initial metastates and the initial marking
        void setInitialState(const ArrayModel<uint32_t> &name, const Marking &marking);
        // Metastate that represents the initial name (after a reduction, it may be another one than the first one)
        [[nodiscard]] MetaState *getInitialMetaState() const;
        // Initial marking, in getInitialMetaState()
        [[nodiscard]] Marking *getInitialMarking() const;

        /*
         * Mark the terminal SCCs of ms that are sync-closed in ms: some product of terminal SCCs of the other modules
         * (in their metastates named as ms) is covered by no sync arc leaving the SCC. terminals gives, for each
         * module, the names of the terminal SCCs of its metastate named as ms (the entry of this module is ignored).
         * Called once all the sync arcs of ms are built, before they are compacted.
         */
        void computeSyncClosedSCC(MetaState *ms, const std::vector<std::vector<std::string>> &terminals);

        // All the sync arcs of ms are built (it has been explored): computes its sync-closure, then compacts its arcs
        // (their source products are no longer needed), which lowers the memory peak of the construction
        void closeMetaState(MetaState *ms, const std::vector<std::vector<std::string>> &terminals) {
            computeSyncClosedSCC(ms, terminals);
            ms->compactSyncArcs();
        }

        /*
         * Reduce the metastates by bisimulation: two metastates are equivalent if they have the same markings and,
         * for each sync arc of one, the other has a sync arc with the same label to an equivalent metastate.
         * The coarsest such equivalence is computed by partition refinement; each class is merged into its first
         * inserted metastate (it takes over the names of the others, the arcs leading to them are redirected).
         * @return the number of metastates removed
         */
        size_t reduceByBisimulation();

        // Remove the arcs that became equal (see MetaState::compactSyncArcs()); returns the number of removed arcs
        size_t compactSyncArcs();

        // Mark all the SCCs of the metastates having a name for which another module has a cycle of local
        // transitions (see MetaState::othersCanLoop()): module j can loop forever in its metastate named name if
        // name[j] is in cyclic_sccs[j] (NameTable ids; the entry of this module is ignored). Called after the reduction
        void markOthersCanLoop(const std::vector<std::unordered_set<uint32_t>> &cyclic_sccs);

        // Number of metastates built, before the reduction
        [[nodiscard]] size_t getBuiltCount() const { return m_next_rank; }

        [[nodiscard]] ModuleStats computeStats() const;

        // Log the size of the state space of the module
        void stats() const;

    private:
        // Source products of the sync arcs leaving ms whose component of this module is *scc or "-" and whose
        // other components are terminal SCCs or "-"; only the maximal ones are kept
        // (products and terminal SCCs as NameTable ids)
        std::vector<const uint32_t *> getMaxProductOfTerminalSCCs(
            const MetaState *ms, const SCC *scc, const std::vector<std::vector<uint32_t>> &terminals) const;

        std::vector<MetaState *> m_metastates;
        std::vector<MetaState *> m_removed; // Merged by the reduction: kept alive until the end
        size_t m_id_module;
        // Name (its ids, kept by the metastate itself) -> metastate. Names merged by the reduction lead to their
        // representative
        NameIndex<MetaState *> m_name_index;
        ArrayModel<uint32_t> m_initial_name;
        std::unique_ptr<Marking> m_initial_marking;
        size_t m_next_rank {};
    };
}

#endif //DISTRIBUTEDSTATESPACE_MODULESS_H
