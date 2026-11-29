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
         * The state space is final (reduced, othersCanLoop marked): release what only its construction needs, the name
         * index and the names of the merged metastates. The initial metastate and marking are resolved before;
         * findMetaState() then finds nothing
         */
        void releaseConstructionData();

        /*
         * Mark the terminal SCCs of ms that are sync-closed in ms: some product of terminal SCCs of the other modules
         * (in their metastates named as ms) is covered by no sync arc leaving the SCC. terminals gives, for each
         * module, the names of the terminal SCCs of its metastate named as ms (the entry of this module is ignored).
         * Called once all the sync arcs of ms are built, before they are compacted.
         */
        void computeSyncClosedSCC(MetaState *ms, const std::vector<std::vector<std::string>> &terminals);

        /*
         * All the sync arcs of ms are built (it has been explored): computes its sync-closure, then compacts its arcs
         * (their source products are no longer needed), which lowers the memory peak of the construction. ms is then
         * closed: with the reduction during the construction (setReductionDuringConstruction()), it may be merged into
         * an equivalent metastate (and destroyed) by this call.
         * @return true if a reduction has been done: the metastates closed before may have been destroyed (they are
         * then found by their names, which lead to their representatives)
         */
        bool closeMetaState(MetaState *ms, const std::vector<std::vector<std::string>> &terminals);

        /*
         * Reduce the closed metastates during the construction, from time to time (see closeMetaState()): each module
         * explores much more metastates than it keeps, so the memory peak and the cost of the final reduction are lowered
         */
        void setReductionDuringConstruction(const bool enabled) { m_reduce_during_construction = enabled; }

        /*
         * Reduce the metastates by bisimulation: two metastates are equivalent if they have the same markings and,
         * for each sync arc of one, the other has a sync arc with the same label to an equivalent metastate.
         * The coarsest such equivalence is computed by partition refinement; each class is merged into its first
         * inserted metastate (it takes over the names of the others, the arcs leading to them are redirected).
         * Only the closed metastates (explored: their arcs are final) are merged; an open one (not explored yet, it has
         * no arcs) is only equivalent to itself. Then merging two equivalent closed metastates is sound whatever the
         * arcs the open ones will have: an arc to an open metastate is only matched by an arc to the same metastate, so
         * the equivalence is a bisimulation of the final state space too. The reduction can thus be done during the
         * construction; once all the metastates are closed, it gives the coarsest bisimulation.
         * @return the number of metastates removed
         */
        size_t reduceByBisimulation();

        // Number of reductions done during the construction
        [[nodiscard]] size_t getReductionsDuringConstruction() const { return m_reductions; }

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
        size_t m_id_module;
        // Name (its ids, kept by the metastate itself) -> metastate. Names merged by the reduction lead to their
        // representative
        NameIndex<MetaState *> m_name_index;
        ArrayModel<uint32_t> m_initial_name;
        std::unique_ptr<Marking> m_initial_marking;
        // Resolved by releaseConstructionData()
        MetaState *m_initial_ms {};
        Marking *m_initial_state {};
        size_t m_next_rank {};
        // Reduction during the construction: done once the closed metastates have doubled since the last one (at least
        // min_closed_before_reduction more), so that its total cost stays linear
        static constexpr size_t min_closed_before_reduction {1024};
        bool m_reduce_during_construction {false};
        size_t m_closed_count {};
        size_t m_closed_since_reduction {};
        size_t m_reductions {};

        // Names of the merged metastates (they are destroyed): the keys of the name index refer to them, so they are
        // stored in chunks that never move
        class IdArena {
        public:
            const uint32_t *store(const uint32_t *ids, size_t size);
            void clear();
        private:
            static constexpr size_t chunk_size {4096};
            std::vector<std::unique_ptr<uint32_t[]>> m_chunks;
            size_t m_used {};
        };
        IdArena m_merged_ids;

        // merged is merged into target: its names (its own one and those it has absorbed) lead to target
        void mergeNames(MetaState *merged, MetaState *target);
    };
}

#endif //DISTRIBUTEDSTATESPACE_MODULESS_H
