/*
 * MetaState.cpp
 *
 *  Created on: 17 sept. 2015
 *      Author: LIP2
 */
#include <algorithm>
#include <iostream>
#include "MetaState.h"
#include "NameUtils.h"

namespace dss {
    uint32_t MetaState::m_counter {0};
    std::vector<MetaState *> MetaState::s_registry;

    MetaState::MetaState(LocalGraph *graph, const size_t modules, const size_t module)
        : m_metastate_name(modules), m_graph(graph), m_id_module(module), m_id(m_counter++) {
        s_registry.push_back(this); // m_id == its position
    }

    MetaState::~MetaState() {
        s_registry[m_id] = nullptr;
    }

    std::vector<std::string> MetaState::getNameStrings() const {
        std::vector<std::string> res;
        res.reserve(m_metastate_name.size());
        for (size_t i {}; i < m_metastate_name.size(); ++i) res.push_back(getSCCName(i));
        return res;
    }

    std::string MetaState::toString() const {
        std::string res {"["};
        for (size_t i {}; i < m_metastate_name.size(); ++i) {
            if (i) res.push_back(',');
            res += getSCCName(i);
        }
        res.push_back(']');
        return res;
    }

    void MetaState::absorbNames(const uint32_t *own_name, const MetaState &merged) {
        m_merged_names.push_back(own_name);
        m_merged_names.insert(m_merged_names.end(), merged.m_merged_names.begin(), merged.m_merged_names.end());
    }

    SCC *MetaState::findSCC(const Marking *state) const {
        // A marking of the local graph of this metastate knows its SCC
        if (SCC *scc {state->getSCCContainer()}; scc && scc->getParent() == m_graph) return scc;
        const Marking *same {existMarking(state)};
        return same ? same->getSCCContainer() : nullptr;
    }

    SCC *MetaState::findSCCByName(const std::string &name) const {
        for (const auto scc: m_graph->getListSCCs()) {
            if (scc->getName() == name) return scc;
        }
        return nullptr;
    }

    size_t MetaState::ArcHash::operator()(const uint32_t pos) const {
        const ArcSync &arc {ms->m_arcs[pos]};
        size_t hash {(arc.getLabelId() ^ 0x9e3779b97f4a7c15ULL) * 1099511628211ULL};
        hash = (hash ^ arc.getDestinationId()) * 1099511628211ULL;
        const uint32_t *product {ms->getSourceProduct(pos)};
        for (size_t i {}; i < ms->m_metastate_name.size(); ++i) hash = (hash ^ product[i]) * 1099511628211ULL;
        return hash;
    }

    bool MetaState::ArcEqual::operator()(const uint32_t a, const uint32_t b) const {
        const ArcSync &arc_a {ms->m_arcs[a]}, &arc_b {ms->m_arcs[b]};
        if (arc_a.getLabelId() != arc_b.getLabelId() || arc_a.getDestinationId() != arc_b.getDestinationId()) return false;
        const size_t modules {ms->m_metastate_name.size()};
        return std::equal(ms->getSourceProduct(a), ms->getSourceProduct(a) + modules, ms->getSourceProduct(b));
    }

    void MetaState::addSyncArc(const ArrayModel<std::string> &source, const std::string &label,
                               MetaState *destination) {
        auto &names {NameTable::instance()};
        ArrayModel<uint32_t> ids(source.size());
        for (size_t i {}; i < source.size(); ++i) ids[i] = names.intern(source[i]);
        addSyncArc(ids, names.intern(label), destination);
    }

    void MetaState::addSyncArc(const ArrayModel<uint32_t> &source, const uint32_t label_id, MetaState *destination) {
        // The candidate arc is appended, then removed if an equal one exists
        const auto pos {static_cast<uint32_t>(m_arcs.size())};
        m_arcs.emplace_back(destination, label_id, nullptr);
        for (size_t i {}; i < source.size(); ++i) m_source_products.push_back(source[i]);
        if (!m_arcs_index.insert(pos).second) {
            m_arcs.pop_back();
            m_source_products.resize(m_source_products.size() - source.size());
            return;
        }
        if (label_id != NameTable::tau_id) {
            const auto &names {NameTable::instance()};
            const std::string &scc_name {names.name(source[m_id_module])};
            SCC *source_scc {findSCCByName(scc_name)};
            if (!source_scc) {
                std::cerr << "MetaState " << toString() << ": no SCC named " << scc_name
                          << " for the arc labelled " << names.name(label_id) << "\n";
            }
            m_arcs.back() = ArcSync(destination, label_id, source_scc);
        }
    }

    void MetaState::clearSyncArcs() {
        std::unordered_set<uint32_t, ArcHash, ArcEqual>(0, ArcHash {this}, ArcEqual {this}).swap(m_arcs_index);
        std::vector<ArcSync>().swap(m_arcs);
        std::vector<uint32_t>().swap(m_source_products);
    }

    size_t MetaState::compactSyncArcs() {
        std::unordered_set<uint32_t, ArcHash, ArcEqual>(0, ArcHash {this}, ArcEqual {this}).swap(m_arcs_index);
        std::vector<uint32_t>().swap(m_source_products);
        // Equal for the module: same label, same source SCC of the module, same destination
        struct Key {
            uint32_t label;
            uint32_t scc;
            uint32_t destination;
            bool operator==(const Key &) const = default;
        };
        struct KeyHash {
            size_t operator()(const Key &k) const {
                size_t hash {(k.label ^ 0x9e3779b97f4a7c15ULL) * 1099511628211ULL};
                hash = (hash ^ k.scc) * 1099511628211ULL;
                return (hash ^ k.destination) * 1099511628211ULL;
            }
        };
        const size_t before {m_arcs.size()};
        std::unordered_set<Key, KeyHash> seen;
        seen.reserve(before);
        size_t kept {};
        for (size_t read {}; read < before; ++read) {
            const ArcSync &arc {m_arcs[read]};
            if (seen.insert({arc.getLabelId(), arc.getSourceSCCIndex(), arc.getDestinationId()}).second) {
                m_arcs[kept++] = arc;
            }
        }
        m_arcs.erase(m_arcs.begin() + static_cast<std::ptrdiff_t>(kept), m_arcs.end());
        m_arcs.shrink_to_fit();
        return before - m_arcs.size();
    }
}
