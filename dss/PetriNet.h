// PetriNet.h: interface for the PetriNet class.
//
//////////////////////////////////////////////////////////////////////

#if !defined(AFX_PETRINET_H__91DDDBD6_8669_4EC2_A0F5_E20F2FAFDC37__INCLUDED_)
#define AFX_PETRINET_H__91DDDBD6_8669_4EC2_A0F5_E20F2FAFDC37__INCLUDED_

#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>
#include "Marking.h"
#include "LocalGraph.h"
#include "Place.h"
#include "Transition.h"
#include "ManageTransitionFusionSet.h"

using std::vector;
using std::string;

namespace dss {
    class MetaState;
    class SCC;

    // Firing of a sync transition from a marking of a metastate
    struct SyncFiring {
        SCC *source;          // SCC of the marking the transition is fired from
        std::string target;   // Name of the SCC of the reached marking
        Marking reached;      // Reached marking
    };

    // The Petri net of one module
    class PetriNet {
    public:
        PetriNet() = default;
        virtual ~PetriNet() = default;
        PetriNet(const PetriNet &) = delete;
        PetriNet &operator=(const PetriNet &) = delete;

        // ---- Structure
        int addPlacesEntrees(const string &nom_transition, const vector<string> &liste_places_entrees,
                             const vector<int> &liste_poids);
        int addPlacesSorties(const string &nom_transition, const vector<string> &liste_places_sorties,
                             const vector<int> &liste_poids);
        void addListTransitions(vector<Transition> liste_transitions);
        void addListPlaces(const vector<Place> &liste_places);
        [[nodiscard]] size_t getPlacesCount() const { return m_places.size(); }
        [[nodiscard]] const Place &getPlace(const size_t index) const { return m_places[index]; }
        // Index of the place named name, -1 if the module has no such place
        [[nodiscard]] int getPlaceIndex(const string &name) const;
        [[nodiscard]] vector<string> getPlaceNames() const;
        [[nodiscard]] vector<string> getTransitionNames() const;
        Transition *getTransitionPtr(int code);
        Transition *getTransitionPtr(const string &name);

        [[nodiscard]] uint32_t getPetriID() const { return m_petri_id; }
        void setPetriID(const uint32_t index) { m_petri_id = index; }
        [[nodiscard]] uint32_t getModulesCount() const { return m_modules_count; }
        void setModulesCount(const uint32_t v) { m_modules_count = v; }

        // ---- Marking
        void setMarquage(const Marking &marquage);
        Marking getMarquage() const;
        // Name of a marking: its marked places, e.g. (p,q:2)
        [[nodiscard]] string getMarquageName(const Marking &marquage) const;
        [[nodiscard]] string getMarkingName(const Marking &marking) const { return getMarquageName(marking); }

        // ---- Synchronisations
        void setSyncTransitions(const std::vector<std::string> &l_transitions);
        // Names of the sync transitions of the module (they are also recorded as fusion sets of the module)
        vector<string> getSyncTransitions() const;
        // Sync transitions of the module locally enabled by a marking of ms
        std::set<string> getSyncEnabled(const MetaState *ms);
        // True if the module takes part in the sync transition named name
        [[nodiscard]] bool isSynchronisedOn(const string &name);
        std::shared_ptr<ManageTransitionFusionSet> getManageTransitionFusionSet() const {
            return m_manage_transition_fusion_set;
        }
        // Fire the sync transition name (part of the module) from every marking of ms enabling it. One result per
        // (source SCC, reached SCC)
        std::vector<SyncFiring> fireSync(const string &name, const MetaState *ms);

        // ---- Local graphs and metastates
        // A new metastate whose markings are those reached from marking by local transitions. Its local graph is
        // shared with the metastates having the same markings (see getLocalGraph())
        MetaState *getMetaState(const Marking &marquage);
        // Local graph of the markings reached from marking by local transitions. Graphs are stored once: if marking is
        // in the initial SCC of a graph already computed, this graph is returned without exploring; otherwise, after
        // the exploration, a graph equal to an existing one is replaced by it
        LocalGraph *getLocalGraph(const Marking &marking);
        // SCC of marking in a local graph already computed, nullptr if no graph contains it
        [[nodiscard]] SCC *findComputedSCC(const Marking &marking) const;
        // Name of the SCC containing marking. If no local graph contains it, its local graph is computed but kept
        // pending: it is only stored if a metastate is built from it (getLocalGraph()) before clearPendingGraphs()
        string getReachedSCCName(const Marking &marking);
        // Forget the pending local graphs (see getReachedSCCName())
        void clearPendingGraphs() { m_pending_graphs.clear(); }
        [[nodiscard]] string getSCCName(const SCC *scc) const;
        // Number of local graphs stored and of markings in them
        [[nodiscard]] size_t getLocalGraphCount() const { return m_graphs.size(); }
        [[nodiscard]] size_t getStoredMarkingCount() const;

    private:
        // A local (non synchronised) transition, with the effect of its firing on each place
        struct LocalTransition {
            Transition *transition;
            vector<std::pair<uint32_t, uint32_t>> inputs; // (place index, weight): needed tokens
            vector<std::pair<uint32_t, int>> deltas;      // (place index, output - input) for the places it changes
        };
        void buildLocalTransitions();
        // Explore the markings reached from marking: a new local graph, with its SCCs
        std::unique_ptr<LocalGraph> exploreLocalGraph(const Marking &marking);
        // Name the SCCs of graph: the name of the smallest name of their markings
        void nameSCCs(LocalGraph &graph) const;
        [[nodiscard]] uint32_t placeIndex(const Place *place) const;
        Place *getPlaceAdresse(const string &placename);

        uint32_t m_petri_id {};
        uint32_t m_modules_count {};
        vector<Place> m_places;
        vector<Transition> ml_transitions;
        std::shared_ptr<ManageTransitionFusionSet> m_manage_transition_fusion_set {
            std::make_shared<ManageTransitionFusionSet>()
        };
        vector<LocalTransition> m_local_transitions;
        bool m_local_transitions_built {false};
        // The local graphs computed, owned until the end
        vector<std::unique_ptr<LocalGraph>> m_graphs;
        // Local graphs indexed by their content hash, to find an equal one
        std::unordered_multimap<size_t, LocalGraph *> m_graph_index;
        // Local graphs computed by getReachedSCCName(), not stored yet
        vector<std::unique_ptr<LocalGraph>> m_pending_graphs;
        // Store graph (a new local graph, different from the stored ones)
        LocalGraph *storeGraph(std::unique_ptr<LocalGraph> graph);
        // SCC of each marking of the local graphs (in the first graph containing it)
        std::unordered_map<const Marking *, SCC *, Marking::PtrHash, Marking::PtrEqual> m_scc_index;
    };
}

#endif // !defined(AFX_PETRINET_H__91DDDBD6_8669_4EC2_A0F5_E20F2FAFDC37__INCLUDED_)
