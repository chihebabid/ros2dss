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
        return m_initial_ms ? m_initial_ms : findMetaState(m_initial_name);
    }

    Marking *ModuleSS::getInitialMarking() const {
        if (m_initial_state) return m_initial_state;
        const MetaState *ms {getInitialMetaState()};
        return ms && m_initial_marking ? ms->existMarking(m_initial_marking.get()) : nullptr;
    }

    void ModuleSS::releaseConstructionData() {
        m_initial_ms = getInitialMetaState();
        m_initial_state = getInitialMarking();
        NameIndex<MetaState *>().swap(m_name_index);
        for (const auto ms: m_metastates) ms->releaseMergedNames();
        m_merged_ids.clear();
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

    bool ModuleSS::closeMetaState(MetaState *ms, const std::vector<std::vector<std::string>> &terminals) {
        computeSyncClosedSCC(ms, terminals);
        ms->compactSyncArcs();
        ms->setClosed();
        ++m_closed_count;
        if (!m_reduce_during_construction) return false;
        // Once the closed metastates have doubled since the last reduction (its cost is linear in their number)
        ++m_closed_since_reduction;
        const size_t closed_at_last_reduction {m_closed_count - m_closed_since_reduction};
        if (m_closed_since_reduction < std::max(min_closed_before_reduction, closed_at_last_reduction)) return false;
        ++m_reductions;
        reduceByBisimulation();
        m_closed_since_reduction = 0;
        return true;
    }

    const uint32_t *ModuleSS::IdArena::store(const uint32_t *ids, const size_t size) {
        if (m_chunks.empty() || m_used + size > chunk_size) {
            m_chunks.push_back(std::make_unique<uint32_t[]>(std::max(chunk_size, size)));
            m_used = 0;
        }
        uint32_t *copy {m_chunks.back().get() + m_used};
        std::copy_n(ids, size, copy);
        m_used += size;
        return copy;
    }

    void ModuleSS::IdArena::clear() {
        std::vector<std::unique_ptr<uint32_t[]>>().swap(m_chunks);
        m_used = 0;
    }

    void ModuleSS::mergeNames(MetaState *merged, MetaState *target) {
        // The name of merged is moved to the arena (merged is destroyed); its names lead to target from now on
        const auto size {static_cast<uint32_t>(merged->getName().size())};
        const uint32_t *own {&merged->getName()[0]};
        m_name_index.erase(NameKey {own, size});
        const uint32_t *copy {m_merged_ids.store(own, size)};
        m_name_index[NameKey {copy, size}] = target;
        for (size_t i {}; i < merged->getMergedNameCount(); ++i) m_name_index[NameKey {merged->getMergedName(i), size}] = target;
        target->absorbNames(copy, *merged);
    }

    size_t ModuleSS::reduceByBisimulation() {
        // The closed metastates are numbered (slot); an open one is only equivalent to itself, identified by its id
        std::vector<MetaState *> closed;
        closed.reserve(m_closed_count);
        for (const auto ms: m_metastates) {
            if (ms->isClosed()) {
                ms->setSlot(static_cast<uint32_t>(closed.size()));
                closed.push_back(ms);
            }
        }
        const size_t n {closed.size()};
        if (n < 2) return 0;
        std::vector<uint32_t> block(n);
        // Block of the destination of an arc: its block if it is closed, its own (unique) value otherwise
        const auto destination_block {[&block](const ArcSync &arc) -> uint64_t {
            const MetaState *dest {arc.getDestination()};
            return dest->isClosed() ? block[dest->getSlot()] : (uint64_t {1} << 32) | dest->getId();
        }};

        // Initial partition: same markings
        size_t block_count {};
        {
            std::unordered_map<size_t, std::vector<uint32_t>> blocks_of_hash; // content hash -> blocks
            std::vector<uint32_t> first_of_block;                           // a metastate of each block
            for (uint32_t i {}; i < n; ++i) {
                auto &candidates {blocks_of_hash[closed[i]->contentHash()]};
                const auto it {std::find_if(candidates.begin(), candidates.end(), [&](const uint32_t b) {
                    return *closed[first_of_block[b]] == *closed[i];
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

        /*
         * Refinement: the new block of a metastate is given by its block and the set of (label, block of the
         * destination) of its arcs (its signature); it stops when no block is split any more. The signatures are not
         * stored (they are large: one pair per distinct arc): a new block only keeps its first metastate, whose
         * signature is computed again when another metastate has the same hash, to compare them exactly
         */
        std::vector<std::pair<uint64_t, uint64_t>> current, other;
        const auto signature {[&](const uint32_t i, std::vector<std::pair<uint64_t, uint64_t>> &result) {
            result.clear();
            result.emplace_back(block[i], 0); // Its block first
            for (const auto &arc: closed[i]->getSyncSucc()) result.emplace_back(arc.getLabelId(), destination_block(arc));
            std::sort(result.begin() + 1, result.end());
            result.erase(std::unique(result.begin() + 1, result.end()), result.end());
        }};
        std::unordered_multimap<size_t, uint32_t> blocks_of_hash; // Hash of a signature -> first metastate of a new block
        std::vector<uint32_t> next(n);
        while (true) {
            blocks_of_hash.clear();
            blocks_of_hash.reserve(block_count * 2);
            size_t new_count {};
            for (uint32_t i {}; i < n; ++i) {
                signature(i, current);
                size_t hash {0xcbf29ce484222325ULL};
                for (const auto &[a, b]: current) hash = ((hash ^ a) * 1099511628211ULL ^ b) * 1099511628211ULL;
                const auto [first, last] {blocks_of_hash.equal_range(hash)};
                const auto found {std::find_if(first, last, [&](const auto &entry) {
                    signature(entry.second, other);
                    return other == current;
                })};
                if (found != last) {
                    next[i] = next[found->second];
                } else {
                    next[i] = static_cast<uint32_t>(new_count++);
                    blocks_of_hash.emplace(hash, i);
                }
            }
            block.swap(next);
            if (new_count == block_count) break;
            block_count = new_count;
        }
        if (block_count == n) return 0;

        // Representative of each block: its first inserted metastate
        std::vector<MetaState *> representative(block_count, nullptr);
        for (uint32_t i {}; i < n; ++i) {
            if (!representative[block[i]]) representative[block[i]] = closed[i];
        }
        // Redirect the arcs to the representatives (the arcs of the merged metastates are dropped with them)
        std::vector<MetaState *> redirected;
        for (uint32_t i {}; i < n; ++i) {
            if (representative[block[i]] != closed[i]) continue;
            bool changed {false};
            for (auto &arc: closed[i]->getSyncSucc()) {
                const MetaState *dest {arc.getDestination()};
                if (!dest->isClosed()) continue;
                MetaState *target {representative[block[dest->getSlot()]]};
                if (target != dest) {
                    arc.setDestination(target);
                    changed = true;
                }
            }
            if (changed) redirected.push_back(closed[i]);
        }
        // Merge the other metastates into their representative: their names lead to it, then they are freed (their
        // markings and SCCs belong to the local graphs of the Petri net)
        std::vector<char> merged(n, 0);
        size_t removed {};
        for (uint32_t i {}; i < n; ++i) {
            MetaState *target {representative[block[i]]};
            if (target == closed[i]) continue;
            mergeNames(closed[i], target);
            merged[i] = 1;
            ++removed;
        }
        std::erase_if(m_metastates, [&merged](const MetaState *ms) { return ms->isClosed() && merged[ms->getSlot()]; });
        for (uint32_t i {}; i < n; ++i) {
            if (merged[i]) delete closed[i];
        }
        m_closed_count -= removed;
        // The arcs that lead to the same representative are now equal
        for (const auto ms: redirected) ms->compactSyncArcs();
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
