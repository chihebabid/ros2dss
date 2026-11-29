/*
 * MetaState.h
 *
 *  Created on: 17 sept. 2015
 *      Author: LIP2
 */

#ifndef METASTATE_H_
#define METASTATE_H_

#include <cstdint>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include "ArrayModel.h"
#include "ArcSync.h"
#include "LocalGraph.h"
#include "SCC.h"

namespace dss {
    /*
     * A metastate of the module. It has:
     *  - its name: the product of the SCCs (one SCC name per module) it has been built for. All the modules have a
     *    metastate with this name: it is the identifier shared by the nodes. After the reduction, also the names of
     *    the metastates merged into it;
     *  - its markings and their SCCs: a local graph, shared by all the metastates having the same markings;
     *  - the sync-closure of its SCCs (and whether another module can loop forever): they depend on its sync arcs and
     *    on its name, not only on its markings;
     *  - its successors by sync arcs.
     */
    class MetaState {
    public:
        // graph: its markings and their SCCs (not owned); modules: number of modules; module: index of the module
        MetaState(LocalGraph *graph, size_t modules, size_t module);
        // Does not destroy its local graph, which may be shared
        ~MetaState();
        MetaState(const MetaState &) = delete;
        MetaState &operator=(const MetaState &) = delete;

        // ---- Name: one SCC name per module, stored as NameTable ids (interned by setName()). A metastate is named
        // once, before being inserted in its module (the name index of the module refers to these ids)
        void setName(const ArrayModel<std::string> &name) { setNameFrom(name); }
        void setName(const std::vector<std::string> &name) { setNameFrom(name); }
        void setName(const ArrayModel<uint32_t> &ids) { m_metastate_name = ids; } // Already NameTable ids
        [[nodiscard]] bool isNamed() const {
            return m_metastate_name.size() && m_metastate_name[0] != NameTable::tau_id; // Unnamed: all ids are 0
        }
        [[nodiscard]] const ArrayModel<uint32_t> &getName() const { return m_metastate_name; }
        [[nodiscard]] std::vector<std::string> getNameStrings() const;
        [[nodiscard]] const std::string &getSCCName(const size_t pos) const {
            return NameTable::instance().name(m_metastate_name[pos]);
        }
        [[nodiscard]] std::string toString() const;
        // Names of the metastates merged into this one (reduction), as ids: getMergedName(i) has one id per module.
        // They are stored by the module (ModuleSS), which outlives the merged metastates
        [[nodiscard]] size_t getMergedNameCount() const { return m_merged_names.size(); }
        [[nodiscard]] const uint32_t *getMergedName(const size_t i) const { return m_merged_names[i]; }
        // Take over the names of a metastate that has been merged into this one
        // merged is merged into this metastate: it takes its name (stored by the module at own_name) and the names it
        // has absorbed
        void absorbNames(const uint32_t *own_name, const MetaState &merged);
        // The merged names are no longer needed (state space finalised)
        void releaseMergedNames() { std::vector<const uint32_t *>().swap(m_merged_names); }

        // ---- Markings and SCCs (local graph)
        [[nodiscard]] LocalGraph *getLocalGraph() const { return m_graph; }
        [[nodiscard]] const std::vector<Marking *> &getListMarkings() const { return m_graph->getListMarkings(); }
        [[nodiscard]] const std::vector<SCC *> *getListSCCs() const { return &m_graph->getListSCCs(); }
        // SCC of the marking of this metastate equal to *state, nullptr if there is none
        [[nodiscard]] SCC *findSCC(const Marking *state) const;
        // SCC of this metastate named name, nullptr if there is none
        [[nodiscard]] SCC *findSCCByName(const std::string &name) const;
        [[nodiscard]] SCC *getInitialSCC() const { return m_graph->getInitialSCC(); }
        [[nodiscard]] Marking *getInitialMarking() const { return m_graph->getListMarkings()[0]; }
        [[nodiscard]] Marking *existMarking(const Marking *marking) const { return m_graph->existMarking(marking); }
        [[nodiscard]] size_t getTerminalSCCsCount() const { return m_graph->getTerminalSCCsCount(); }
        [[nodiscard]] bool hasLocalCycle() const { return m_graph->hasLocalCycle(); }
        [[nodiscard]] uint32_t getArcCount() const { return m_graph->getArcCount(); }
        // Same markings
        bool operator==(const MetaState &ms) const { return *m_graph == *ms.m_graph; }
        [[nodiscard]] size_t contentHash() const { return m_graph->contentHash(); }

        // ---- Sync-closure of the SCCs (of the local graph) in this metastate
        [[nodiscard]] bool isSyncClosed(const SCC *scc) const { return hasFlag(scc, sync_closed_flag); }
        void setSyncClosed(const SCC *scc) { m_scc_flags[scc] |= sync_closed_flag; }
        // Another module, in its metastate of the same name, has a cycle of local transitions: it may loop forever, so
        // the module may stay forever in scc (executions without fairness)
        [[nodiscard]] bool othersCanLoop(const SCC *scc) const { return hasFlag(scc, others_can_loop_flag); }
        void setOthersCanLoop(const SCC *scc) { m_scc_flags[scc] |= others_can_loop_flag; }

        // ---- Successors by sync arcs
        [[nodiscard]] const std::vector<ArcSync> &getSyncSucc() const { return m_arcs; }
        std::vector<ArcSync> &getSyncSucc() { return m_arcs; }
        // Add a sync arc (unless an equal one exists) from the source product source, labelled by label (the
        // transition, or ArcSync::tau if the module does not take part), to destination
        void addSyncArc(const ArrayModel<std::string> &source, const std::string &label, MetaState *destination);
        // Same, with NameTable ids: source has one id per module, label_id is NameTable::tau_id if the module does not
        // take part in the transition
        void addSyncArc(const ArrayModel<uint32_t> &source, uint32_t label_id, MetaState *destination);
        // Source product of the arc getSyncSucc()[arc]: the NameTable ids of its components, one per module.
        // Only available until compactSyncArcs() (hasSourceProducts())
        [[nodiscard]] const uint32_t *getSourceProduct(const size_t arc) const {
            return m_source_products.data() + arc * m_metastate_name.size();
        }
        [[nodiscard]] bool hasSourceProducts() const { return m_source_products.size() == m_arcs.size() * m_metastate_name.size(); }
        // Destroy all the sync arcs
        void clearSyncArcs();
        // Remove the arcs that are equal for the module (same label, same destination, same component of the module
        // in the source product); returns the number of removed arcs. The source products are dropped: they are
        // only needed to compute the sync-closure
        size_t compactSyncArcs();

        // ---- Construction and reduction
        // Explored: all its sync arcs are built (see ModuleSS::closeMetaState())
        [[nodiscard]] bool isClosed() const { return m_closed; }
        void setClosed() { m_closed = true; }
        // Position used by the reduction (ModuleSS::reduceByBisimulation())
        [[nodiscard]] uint32_t getSlot() const { return m_slot; }
        void setSlot(const uint32_t slot) { m_slot = slot; }
        // Insertion rank of the metastate in its module (set by ModuleSS::insertMS())
        [[nodiscard]] size_t getRank() const { return m_rank; }
        void setRank(size_t rank) { m_rank = rank; }
        [[nodiscard]] uint32_t getId() const { return m_id; }
        // Metastate of id (getId()), nullptr once destroyed. The arcs refer to their destination by its id
        [[nodiscard]] static MetaState *byId(const uint32_t id) { return s_registry[id]; }
        [[nodiscard]] size_t getIdModule() const { return m_id_module; }

    private:
        template<typename Names>
        void setNameFrom(const Names &name) {
            m_metastate_name = ArrayModel<uint32_t>(name.size());
            for (size_t i {}; i < name.size(); ++i) m_metastate_name[i] = NameTable::instance().intern(name[i]);
        }

        static constexpr uint8_t sync_closed_flag {1}, others_can_loop_flag {2};
        [[nodiscard]] bool hasFlag(const SCC *scc, const uint8_t flag) const {
            const auto it {m_scc_flags.find(scc)};
            return it != m_scc_flags.end() && (it->second & flag);
        }

        ArrayModel<uint32_t> m_metastate_name;  // NameTable ids
        std::vector<const uint32_t *> m_merged_names; // Names (NameTable ids) stored by the module, see getMergedName()
        LocalGraph *m_graph;
        std::unordered_map<const SCC *, uint8_t> m_scc_flags;
        // Positions in m_arcs of the arcs, hashed on (label, destination, source product), to add an arc only once
        struct ArcHash {
            const MetaState *ms;
            size_t operator()(uint32_t pos) const;
        };
        struct ArcEqual {
            const MetaState *ms;
            bool operator()(uint32_t a, uint32_t b) const;
        };
        std::vector<ArcSync> m_arcs;
        std::vector<uint32_t> m_source_products; // Source product of each arc (ids, one per module), see getSourceProduct()
        std::unordered_set<uint32_t, ArcHash, ArcEqual> m_arcs_index {0, ArcHash {this}, ArcEqual {this}};
        size_t m_id_module;
        size_t m_rank {};
        uint32_t m_id;
        uint32_t m_slot {};
        bool m_closed {false};
        static uint32_t m_counter;
        static std::vector<MetaState *> s_registry; // Indexed by id
    };

    inline ArcSync::ArcSync(const MetaState *destination, const uint32_t label, const SCC *source_scc)
        : m_destination(destination->getId()), m_label(label), m_source_scc(source_scc ? source_scc->getIndex() : no_scc) {
    }

    inline MetaState *ArcSync::getDestination() const { return MetaState::byId(m_destination); }

    inline void ArcSync::setDestination(const MetaState *destination) { m_destination = destination->getId(); }

    inline SCC *ArcSync::getSourceSCC(const MetaState &source) const {
        return m_source_scc == no_scc ? nullptr : (*source.getListSCCs())[m_source_scc];
    }
}
#endif /* METASTATE_H_ */
