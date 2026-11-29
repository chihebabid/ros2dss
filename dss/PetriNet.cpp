// PetriNet.cpp: implementation of the PetriNet class.
//
//////////////////////////////////////////////////////////////////////
#include <algorithm>
#include <iostream>
#include <map>
#include "PetriNet.h"
#include "MetaState.h"
#include "SCC.h"

namespace dss {
    void PetriNet::addListPlaces(const vector<Place> &liste_places) {
        m_places.insert(m_places.end(), liste_places.begin(), liste_places.end());
    }

    void PetriNet::addListTransitions(vector<Transition> liste_transitions) {
        for (auto &transition: liste_transitions) {
            transition.setPetri(static_cast<int>(getPetriID()));
            ml_transitions.push_back(transition);
        }
    }

    Place *PetriNet::getPlaceAdresse(const string &placename) {
        for (auto &place: m_places) {
            if (place.getName() == placename) return &place;
        }
        std::cerr << "Error: place " << placename << " not found!\n";
        return nullptr;
    }

    uint32_t PetriNet::placeIndex(const Place *place) const {
        return static_cast<uint32_t>(place - m_places.data());
    }

    int PetriNet::getPlaceIndex(const string &name) const {
        for (size_t i {}; i < m_places.size(); ++i) {
            if (m_places[i].getName() == name) return static_cast<int>(i);
        }
        return -1;
    }

    vector<string> PetriNet::getPlaceNames() const {
        vector<string> res;
        for (const auto &place: m_places) res.push_back(place.getName());
        return res;
    }

    vector<string> PetriNet::getTransitionNames() const {
        vector<string> res;
        for (const auto &transition: ml_transitions) res.push_back(transition.getName());
        return res;
    }

    Transition *PetriNet::getTransitionPtr(const int code) {
        for (auto &t: ml_transitions) {
            if (t.getCode() == code) return &t;
        }
        return nullptr;
    }

    Transition *PetriNet::getTransitionPtr(const string &name) {
        for (auto &t: ml_transitions) {
            if (t.getName() == name) return &t;
        }
        return nullptr;
    }

    Marking PetriNet::getMarquage() const {
        Marking vecteur {m_places.size()};
        for (size_t i {}; i < m_places.size(); i++) {
            vecteur.setTokens(i, m_places[i].getTokens());
        }
        return vecteur;
    }

    void PetriNet::setMarquage(const Marking &marquage) {
        for (size_t i {}; i < m_places.size(); i++) {
            m_places[i].setTokens(marquage.getTokens(i));
        }
    }

    int PetriNet::addPlacesEntrees(const string &nom_transition, const vector<string> &liste_places_entrees,
                                   const vector<int> &liste_poids) {
        Transition *transition {getTransitionPtr(nom_transition)};
        if (!transition) {
            std::cerr << "Error: unknown transition " << nom_transition << " in the inputs\n";
            return -1;
        }
        for (size_t i {}; i < liste_places_entrees.size(); i++) {
            Place *place {getPlaceAdresse(liste_places_entrees[i])};
            if (place) transition->addPlaceEntree(place, liste_poids[i]);
        }
        return 0;
    }

    int PetriNet::addPlacesSorties(const string &nom_transition, const vector<string> &liste_places_sorties,
                                   const vector<int> &liste_poids) {
        Transition *transition {getTransitionPtr(nom_transition)};
        if (!transition) {
            std::cerr << "Error: unknown transition " << nom_transition << " in the outputs\n";
            return -1;
        }
        for (size_t i {}; i < liste_places_sorties.size(); i++) {
            Place *place {getPlaceAdresse(liste_places_sorties[i])};
            if (place) transition->addPlaceSortie(place, liste_poids[i]);
        }
        return 0;
    }

    /*
     * Name of a marking: its marked places separated by ',' (a parser separator, so it never appears in a place
     * name), with ":k" when a place has k > 1 tokens
     */
    string PetriNet::getMarquageName(const Marking &marquage) const {
        string resultat {"("};
        bool first {true};
        for (size_t j {}; j < getPlacesCount(); ++j) {
            const auto tokens {marquage.getTokens(j)};
            if (tokens == 0) continue;
            if (!first) resultat += ",";
            first = false;
            resultat += m_places[j].getName();
            if (tokens != 1) resultat += ":" + std::to_string(tokens);
        }
        resultat += ")";
        return resultat;
    }

    string PetriNet::getSCCName(const SCC *scc) const {
        return scc->getName();
    }

    void PetriNet::nameSCCs(LocalGraph &graph) const {
        for (const auto scc: graph.getListSCCs()) {
            string best;
            for (const auto marking: *scc->getListStates()) {
                string name {getMarquageName(*marking)};
                if (best.empty() || name < best) best = std::move(name);
            }
            scc->setName(std::move(best));
        }
    }

    void PetriNet::setSyncTransitions(const std::vector<std::string> &list_transitions) {
        for (const auto &transition_name: list_transitions) {
            Transition *transition = getTransitionPtr(transition_name);
            if (transition != nullptr) {
                transition->setSync(true);
            } else {
                std::cerr << "Warning: sync transition " << transition_name << " is not a transition of module "
                          << getPetriID() + 1 << "\n";
            }
        }
    }

    vector<string> PetriNet::getSyncTransitions() const {
        vector<string> list_transitions;
        for (const auto &transition: ml_transitions) {
            if (transition.isSync()) {
                list_transitions.push_back(transition.getName());
                m_manage_transition_fusion_set->add_fusion_set(transition.getName(), getPetriID());
            }
        }
        return list_transitions;
    }

    bool PetriNet::isSynchronisedOn(const string &name) {
        const Transition *transition {getTransitionPtr(name)};
        return transition && transition->isSync();
    }

    std::set<string> PetriNet::getSyncEnabled(const MetaState *ms) {
        std::set<string> res;
        for (const auto &marking: ms->getListMarkings()) {
            setMarquage(*marking);
            for (const auto &t: ml_transitions) {
                if (t.isSync() and t.isLocallyFirable()) res.insert(t.getName());
            }
        }
        return res;
    }

    std::vector<SyncFiring> PetriNet::fireSync(const string &name, const MetaState *ms) {
        std::vector<SyncFiring> res;
        Transition *transition {getTransitionPtr(name)};
        if (transition == nullptr || !transition->isSync()) return res;
        for (const auto &marking: ms->getListMarkings()) {
            setMarquage(*marking);
            if (!transition->isLocallyFirable()) continue;
            transition->fire();
            Marking reached {getMarquage()};
            string target {getReachedSCCName(reached)};
            SCC *source {marking->getSCCContainer()};
            const auto found {std::find_if(res.begin(), res.end(), [source, &target](const SyncFiring &f) {
                return f.source == source && f.target == target;
            })};
            if (found == res.end()) res.push_back({source, std::move(target), std::move(reached)});
        }
        return res;
    }

    string PetriNet::getReachedSCCName(const Marking &marking) {
        if (const SCC *scc {findComputedSCC(marking)}; scc) return scc->getName();
        for (const auto &graph: m_pending_graphs) {
            if (const Marking *m {graph->existMarking(&marking)}; m) return m->getSCCContainer()->getName();
        }
        std::unique_ptr<LocalGraph> graph {exploreLocalGraph(marking)};
        const auto [first, last] {m_graph_index.equal_range(graph->contentHash())};
        for (auto it {first}; it != last; ++it) {
            if (*it->second == *graph) return it->second->existMarking(&marking)->getSCCContainer()->getName();
        }
        nameSCCs(*graph);
        // marking is in the initial SCC of the graph computed from it
        string name {graph->getInitialSCC()->getName()};
        m_pending_graphs.push_back(std::move(graph));
        return name;
    }

    size_t PetriNet::getStoredMarkingCount() const {
        size_t count {};
        for (const auto &graph: m_graphs) count += graph->getListMarkings().size();
        return count;
    }

    void PetriNet::buildLocalTransitions() {
        m_local_transitions.clear();
        for (auto &transition: ml_transitions) {
            if (transition.isSync()) continue; // a synchronised transition is never fired locally
            LocalTransition local {&transition, {}, {}};
            std::map<uint32_t, int> delta;
            for (const auto &[place, weight]: transition.getInputPlaces()) {
                const auto index {placeIndex(place)};
                local.inputs.emplace_back(index, weight);
                delta[index] -= static_cast<int>(weight);
            }
            for (const auto &[place, weight]: transition.getOutputPlaces()) {
                delta[placeIndex(place)] += static_cast<int>(weight);
            }
            for (const auto &[index, d]: delta) {
                if (d != 0) local.deltas.emplace_back(index, d);
            }
            m_local_transitions.push_back(std::move(local));
        }
        m_local_transitions_built = true;
    }

    MetaState *PetriNet::getMetaState(const Marking &marquage) {
        return new MetaState(getLocalGraph(marquage), getModulesCount(), getPetriID());
    }

    SCC *PetriNet::findComputedSCC(const Marking &marking) const {
        const auto it {m_scc_index.find(&marking)};
        return it == m_scc_index.end() ? nullptr : it->second;
    }

    LocalGraph *PetriNet::getLocalGraph(const Marking &marking) {
        // marking in the initial SCC of a graph: this graph is the set of the markings reached from it
        if (SCC *scc {findComputedSCC(marking)}; scc && scc == scc->getParent()->getInitialSCC()) {
            return scc->getParent();
        }
        // A pending graph whose initial SCC contains marking
        for (auto it {m_pending_graphs.begin()}; it != m_pending_graphs.end(); ++it) {
            const Marking *m {(*it)->existMarking(&marking)};
            if (m && m->getSCCContainer() == (*it)->getInitialSCC()) {
                std::unique_ptr<LocalGraph> graph {std::move(*it)};
                m_pending_graphs.erase(it);
                return storeGraph(std::move(graph));
            }
        }
        std::unique_ptr<LocalGraph> graph {exploreLocalGraph(marking)};
        const auto [first, last] {m_graph_index.equal_range(graph->contentHash())};
        for (auto it {first}; it != last; ++it) {
            if (*it->second == *graph) return it->second; // The new graph is destroyed
        }
        nameSCCs(*graph);
        return storeGraph(std::move(graph));
    }

    LocalGraph *PetriNet::storeGraph(std::unique_ptr<LocalGraph> graph) {
        const size_t hash {graph->contentHash()};
        LocalGraph *stored {graph.get()};
        m_graphs.push_back(std::move(graph));
        m_graph_index.emplace(hash, stored);
        /*
         * A marking of the initial SCC is indexed with it, even if it is already indexed with a non initial SCC of
         * another graph: getLocalGraph() then finds this graph directly instead of exploring it again. Both SCCs have
         * the same markings, hence the same name (getReachedSCCName() is not changed).
         */
        const SCC *initial {stored->getInitialSCC()};
        for (const auto scc: stored->getListSCCs()) {
            for (const auto m: *scc->getListStates()) {
                if (scc == initial) m_scc_index.insert_or_assign(m, scc);
                else m_scc_index.emplace(m, scc);
            }
        }
        return stored;
    }

    /*
     * Local graph reached from marking by local transitions (depth-first exploration).
     * Markings are handled directly (the current marking of the net is not modified); a new Marking is only allocated
     * for a new state.
     */
    std::unique_ptr<LocalGraph> PetriNet::exploreLocalGraph(const Marking &marking) {
        if (!m_local_transitions_built) buildLocalTransitions();
        // Local transitions enabled at m
        const auto enabled = [this](const Marking &m) {
            vector<uint32_t> result;
            for (uint32_t i {}; i < m_local_transitions.size(); ++i) {
                const auto &inputs {m_local_transitions[i].inputs};
                if (std::all_of(inputs.begin(), inputs.end(), [&m](const auto &input) {
                    return m.getTokens(input.first) >= input.second;
                })) {
                    result.push_back(i);
                }
            }
            return result;
        };

        auto graph {std::make_unique<LocalGraph>()};
        auto *initial = new Marking(marking);
        graph->insertMarking(initial);
        struct Element {
            Marking *marking;
            vector<uint32_t> transitions; // Enabled transitions not fired yet (the last one is fired first)
        };
        vector<Element> stack;
        stack.push_back({initial, enabled(*initial)});
        Marking reached {marking.getPlaceCount()}; // Reused for every firing

        while (!stack.empty()) {
            Element current {std::move(stack.back())};
            stack.pop_back();
            while (!current.transitions.empty()) {
                const LocalTransition &local {m_local_transitions[current.transitions.back()]};
                current.transitions.pop_back();
                reached = *current.marking;
                for (const auto &[place, delta]: local.deltas) {
                    reached.setTokens(place, static_cast<uint32_t>(static_cast<int>(reached.getTokens(place)) + delta));
                }
                if (Marking *old_state {graph->existMarking(&reached)}; old_state) {
                    current.marking->addSucc(local.transition, old_state);
                    continue;
                }
                auto *new_state = new Marking(reached);
                graph->insertMarking(new_state);
                current.marking->addSucc(local.transition, new_state);
                if (auto transitions {enabled(*new_state)}; !transitions.empty()) {
                    stack.push_back({new_state, std::move(transitions)});
                }
            }
        }

        graph->computeSCCTarjan();
        return graph;
    }
}
