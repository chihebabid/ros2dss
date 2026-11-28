//
// Created by chiheb on 13/07/22.
//
#include <algorithm>
#include <iostream>
#include <map>
#include <rclcpp/logging.hpp>
#include "ModuleSS.h"
#include "NameUtils.h"

namespace dss {
    namespace {
        enum class Order { equivalent, greater, less, unordered };

        // Order of two components of products (NameTable ids): "-" (any) represents every SCC
        Order compareComponent(const uint32_t a, const uint32_t b) {
            const bool any_a {a == NameTable::tau_id}, any_b {b == NameTable::tau_id};
            if (!any_a && !any_b) return a == b ? Order::equivalent : Order::unordered;
            if (any_a && any_b) return Order::equivalent;
            return any_a ? Order::greater : Order::less;
        }

        /*
         * Partial order of products of size modules: a > b if a represents strictly more products than b
         *  - equivalent : all components are the same
         *  - greater    : a and b only differ on components where a is "-" (a-c > abc)
         *  - less       : the converse
         *  - unordered  : otherwise
         */
        Order compareProducts(const uint32_t *a, const uint32_t *b, const size_t modules) {
            Order result {Order::equivalent};
            for (size_t module {}; module < modules; ++module) {
                const Order cmp {compareComponent(a[module], b[module])};
                if (cmp == Order::unordered) return Order::unordered;
                if (cmp == Order::equivalent) continue;
                if (result != Order::equivalent && result != cmp) return Order::unordered;
                result = cmp;
            }
            return result;
        }
    }

    ModuleSS::~ModuleSS() {
        for (const auto ms: m_metastates) delete ms;
        for (const auto ms: m_removed) delete ms;
    }

    bool ModuleSS::insertMS(MetaState *ms) {
        ms->setRank(m_next_rank++);
        m_metastates.push_back(ms);
        indexName(ms);
        return true;
    }

    void ModuleSS::indexName(MetaState *ms) {
        if (!ms->isNamed()) return;
        m_name_index.emplace(nameKey(ms->getName()), ms);
    }

    MetaState *ModuleSS::findMetaState(const ArrayModel<uint32_t> &productscc) const {
        const auto it {m_name_index.find(nameKey(productscc))};
        return it == m_name_index.end() ? nullptr : it->second;
    }

    namespace {
        // Metastate of index named names (SCC names), resolved into NameTable ids without allocating a key
        template<typename Names>
        MetaState *findByNames(const NameIndex<MetaState *> &index, const Names &names) {
            thread_local std::vector<uint32_t> ids;
            if (!findNameIds(names, ids)) return nullptr; // A name never seen: no metastate has it
            const auto it {index.find({ids.data(), static_cast<uint32_t>(ids.size())})};
            return it == index.end() ? nullptr : it->second;
        }
    }

    MetaState *ModuleSS::findMetaState(const ArrayModel<std::string> &productscc) const {
        return findByNames(m_name_index, productscc);
    }

    MetaState *ModuleSS::findMetaState(const std::vector<std::string> &productscc) const {
        return findByNames(m_name_index, productscc);
    }

    void ModuleSS::setInitialState(const ArrayModel<uint32_t> &name, const Marking &marking) {
        m_initial_name = name;
        m_initial_marking = std::make_unique<Marking>(marking);
    }

    MetaState *ModuleSS::getInitialMetaState() const {
        return findMetaState(m_initial_name);
    }

    Marking *ModuleSS::getInitialMarking() const {
        const MetaState *ms {getInitialMetaState()};
        return ms && m_initial_marking ? ms->existMarking(m_initial_marking.get()) : nullptr;
    }

    std::vector<const uint32_t *> ModuleSS::getMaxProductOfTerminalSCCs(
        const MetaState *ms, const SCC *scc, const std::vector<std::vector<uint32_t>> &terminals) const {
        const size_t modules {ms->getName().size()};
        const uint32_t scc_id {NameTable::instance().find(scc->getName())};
        std::vector<const uint32_t *> maximal_products;
        for (size_t pos {}; pos < ms->getSyncSucc().size(); ++pos) {
            const uint32_t *product {ms->getSourceProduct(pos)};
            // The component of this module must be *scc itself (or "-")
            if (product[m_id_module] != NameTable::tau_id && product[m_id_module] != scc_id) continue;
            // The other components must be terminal SCCs or "-"
            bool only_terminal {true};
            for (size_t module {}; module < modules && only_terminal; ++module) {
                if (module == m_id_module || product[module] == NameTable::tau_id) continue;
                const auto &list {terminals[module]};
                only_terminal = std::find(list.begin(), list.end(), product[module]) != list.end();
            }
            if (!only_terminal) continue;
            // Keep only maximal products: skip product if a kept one is greater or equivalent ...
            const bool covered {
                std::any_of(maximal_products.begin(), maximal_products.end(), [&](const uint32_t *kept) {
                    const Order order {compareProducts(kept, product, modules)};
                    return order == Order::greater || order == Order::equivalent;
                })
            };
            if (covered) continue;
            // ... and drop the kept ones that are less than product
            std::erase_if(maximal_products, [&](const uint32_t *kept) {
                return compareProducts(kept, product, modules) == Order::less;
            });
            maximal_products.push_back(product);
        }
        return maximal_products;
    }

    void ModuleSS::computeSyncClosedSCC(MetaState *ms, const std::vector<std::vector<std::string>> &names) {
        const size_t module_count {ms->getName().size()};
        if (names.size() != module_count) {
            RCLCPP_ERROR(rclcpp::get_logger("ModuleSS"), "Sync-closure of %s: terminal SCCs of %zu modules instead of %zu",
                         ms->toString().c_str(), names.size(), module_count);
            return;
        }
        // Terminal SCCs of the metastate of each other module having the name of ms, as NameTable ids (npos for a
        // name no arc uses: it matches no component)
        std::vector<std::vector<uint32_t>> terminals(module_count);
        size_t total_products {1};
        for (size_t module {}; module < module_count; ++module) {
            if (module == m_id_module) continue;
            for (const auto &name: names[module]) terminals[module].push_back(NameTable::instance().find(name));
            total_products *= terminals[module].size();
        }

        if (!ms->hasSourceProducts()) {
            RCLCPP_ERROR(rclcpp::get_logger("ModuleSS"), "Sync-closure of %s: its arcs are already compacted",
                         ms->toString().c_str());
            return;
        }
        for (const auto &scc: *ms->getListSCCs()) {
            if (!scc->isTerminal()) continue;
            // Number of distinct products of terminal SCCs of the other modules covered by the sync arcs leaving scc.
            // A product (tuple of indices i_j in terminals[j]) is coded by the mixed-radix number
            // i_j1 + n_j1 * (i_j2 + n_j2 * (...)), n_j being the number of terminal SCCs of module j
            std::vector<bool> covered(total_products, false);
            size_t result {};
            for (const auto *elt: getMaxProductOfTerminalSCCs(ms, scc, terminals)) {
                if (result == total_products) break; // Everything is already covered
                std::vector<size_t> codes {0};
                size_t radix {1};
                for (size_t module {}; module < module_count; ++module) {
                    if (module == m_id_module) continue;
                    const auto &list {terminals[module]};
                    std::vector<size_t> indices;
                    for (size_t i {}; i < list.size(); ++i) {
                        if (elt[module] == NameTable::tau_id || list[i] == elt[module]) indices.push_back(i);
                    }
                    std::vector<size_t> next;
                    next.reserve(codes.size() * indices.size());
                    for (const auto code: codes) {
                        for (const auto i: indices) next.push_back(code + i * radix);
                    }
                    codes = std::move(next);
                    radix *= list.size();
                }
                for (const auto code: codes) {
                    if (!covered[code]) {
                        covered[code] = true;
                        ++result;
                    }
                }
            }
            // Some product of terminal SCCs of the other modules is covered by no sync arc
            if (total_products > result) ms->setSyncClosed(scc);
        }
    }

    size_t ModuleSS::reduceByBisimulation() {
        const size_t n {m_metastates.size()};
        if (n < 2) return 0;
        // Position of each metastate, indexed by its rank
        size_t rank_count {};
        for (const auto ms: m_metastates) rank_count = std::max(rank_count, ms->getRank() + 1);
        std::vector<uint32_t> position_of_rank(rank_count);
        for (uint32_t i {}; i < n; ++i) position_of_rank[m_metastates[i]->getRank()] = i;
        const auto destination {[&position_of_rank](const ArcSync &arc) {
            return position_of_rank[arc.getDestination()->getRank()];
        }};

        // Initial partition: same markings
        std::vector<uint32_t> block(n);
        size_t block_count {};
        {
            std::unordered_map<size_t, std::vector<uint32_t>> blocks_of_hash; // content hash -> blocks
            std::vector<uint32_t> first_of_block;                           // a metastate of each block
            for (uint32_t i {}; i < n; ++i) {
                auto &candidates {blocks_of_hash[m_metastates[i]->contentHash()]};
                const auto it {std::find_if(candidates.begin(), candidates.end(), [&](const uint32_t b) {
                    return *m_metastates[first_of_block[b]] == *m_metastates[i];
                })};
                if (it != candidates.end()) {
                    block[i] = *it;
                } else {
                    block[i] = static_cast<uint32_t>(block_count++);
                    first_of_block.push_back(i);
                    candidates.push_back(block[i]);
                }
            }
        }

        // Refinement: the new block of a metastate is given by its block and the set of (label, block of the
        // destination) of its arcs; it stops when no block is split any more
        struct SignatureHash {
            size_t operator()(const std::vector<uint64_t> &signature) const {
                size_t hash {signature.size()};
                for (const auto value: signature) hash = (hash ^ value) * 1099511628211ULL;
                return hash;
            }
        };
        std::vector<std::pair<uint64_t, uint64_t>> labels;
        std::vector<uint64_t> signature;
        while (true) {
            std::unordered_map<std::vector<uint64_t>, uint32_t, SignatureHash> new_blocks;
            new_blocks.reserve(block_count * 2);
            std::vector<uint32_t> next(n);
            for (uint32_t i {}; i < n; ++i) {
                labels.clear();
                for (const auto &arc: m_metastates[i]->getSyncSucc()) {
                    labels.emplace_back(arc.getLabelId(), block[destination(arc)]);
                }
                std::sort(labels.begin(), labels.end());
                labels.erase(std::unique(labels.begin(), labels.end()), labels.end());
                signature.assign(1, block[i]);
                for (const auto &[label, dest_block]: labels) {
                    signature.push_back(label);
                    signature.push_back(dest_block);
                }
                next[i] = new_blocks.emplace(signature, static_cast<uint32_t>(new_blocks.size())).first->second;
            }
            block = std::move(next);
            if (new_blocks.size() == block_count) break;
            block_count = new_blocks.size();
        }
        if (block_count == n) return 0;

        // Representative of each block: its first inserted metastate
        std::vector<MetaState *> representative(block_count, nullptr);
        for (uint32_t i {}; i < n; ++i) {
            if (!representative[block[i]]) representative[block[i]] = m_metastates[i];
        }
        // Redirect the arcs to the representatives
        for (uint32_t i {}; i < n; ++i) {
            for (auto &arc: m_metastates[i]->getSyncSucc()) {
                arc.setDestination(representative[block[destination(arc)]]);
            }
        }
        // Merge the other metastates into their representative: they lose their arcs and leave the module
        size_t removed {};
        std::vector<MetaState *> kept;
        kept.reserve(block_count);
        for (uint32_t i {}; i < n; ++i) {
            MetaState *ms {m_metastates[i]};
            MetaState *target {representative[block[i]]};
            if (target == ms) {
                kept.push_back(ms);
                continue;
            }
            target->absorbNames(*ms);
            ms->clearSyncArcs();
            m_removed.push_back(ms);
            ++removed;
        }
        m_metastates = std::move(kept);
        // Every name now leads to its representative
        m_name_index.clear();
        for (const auto ms: m_metastates) {
            m_name_index.emplace(nameKey(ms->getName()), ms);
            const auto size {static_cast<uint32_t>(ms->getName().size())};
            for (size_t i {}; i < ms->getMergedNameCount(); ++i) m_name_index.emplace(NameKey {ms->getMergedName(i), size}, ms);
        }
        return removed;
    }

    size_t ModuleSS::compactSyncArcs() {
        size_t removed {};
        for (const auto ms: m_metastates) removed += ms->compactSyncArcs();
        return removed;
    }

    void ModuleSS::markOthersCanLoop(const std::vector<std::unordered_set<uint32_t>> &cyclic_sccs) {
        const auto others_loop {[&](const uint32_t *name) {
            for (size_t module {}; module < cyclic_sccs.size(); ++module) {
                if (module != m_id_module && cyclic_sccs[module].count(name[module])) return true;
            }
            return false;
        }};
        for (const auto ms: m_metastates) {
            bool loop {others_loop(&ms->getName()[0])};
            for (size_t i {}; i < ms->getMergedNameCount() && !loop; ++i) loop = others_loop(ms->getMergedName(i));
            if (!loop) continue;
            for (const auto scc: *ms->getListSCCs()) ms->setOthersCanLoop(scc);
        }
    }

    ModuleStats ModuleSS::computeStats() const {
        ModuleStats row;
        row.metastates = m_metastates.size();
        row.built_metastates = m_next_rank;
        for (const auto ms: m_metastates) {
            row.sccs += ms->getListSCCs()->size();
            row.sync_arcs += ms->getSyncSucc().size();
            row.local_arcs += ms->getArcCount();
            row.states += ms->getListMarkings().size();
        }
        return row;
    }

    void ModuleSS::stats() const {
        const auto my_logger {rclcpp::get_logger("STATS")};
        const auto row {computeStats()};
        RCLCPP_WARN(my_logger, "#Metastates: %zu", row.metastates);
        RCLCPP_WARN(my_logger, "#States: %zu", row.states);
        RCLCPP_WARN(my_logger, "#Edges: %zu", row.sync_arcs);
    }
}
