//
// Created by chiheb on 04/02/25.
//

#include <chrono>
#include <fstream>
#ifdef __GLIBC__
#include <malloc.h>
#endif
#include "gmisc.h"


BaseNode::BaseNode(dss::PetriNet *petri, const string &name): Node(name, rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false)), m_petri(petri),
    m_module_ss(std::make_unique<dss::ModuleSS>(petri->getPetriID())),
    m_cyclic_sccs(petri->getModulesCount()),
    m_info_received(petri->getModulesCount(), false) {
    LOG_INFO(get_logger(), "My node name %s: ", this->get_name());
    m_info_received[m_petri->getPetriID()] = true;
    // With -r, the closed metastates are also reduced during the construction (the final reduction completes it)
    m_module_ss->setReductionDuringConstruction(_enabled_reduction);

    // Every node keeps the information of all the modules, even if it subscribes after its publication
    rclcpp::QoS qos(rclcpp::KeepLast(petri->getModulesCount()));
    qos.reliable();
    qos.durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
    m_info_pub = create_publisher<ros2dss::ModuleInfo>("dss/info", qos);
    m_info_sub = create_subscription<ros2dss::ModuleInfo>("dss/info", qos, [this](const ros2dss::ModuleInfo &info) {
        infoReceiver(info);
    });
}


auto BaseNode::shouldShutdown() const -> bool {
    return m_should_shutdown;
}

auto BaseNode::requestShutdown() -> void {
    m_should_shutdown = true;
}

auto BaseNode::publishInfo() -> void {
    ros2dss::ModuleInfo info;
    info.id = m_petri->getPetriID();
    info.modules = m_petri->getModulesCount();
    info.places = m_petri->getPlaceNames();
    info.transitions = m_petri->getTransitionNames();
    // In this module, the local graph of a metastate is the set of markings reached from the SCC that is its
    // component in its name: whether it has a local cycle only depends on this SCC. Only these SCCs are sent
    const auto module {m_petri->getPetriID()};
    std::unordered_set<uint32_t> sent;
    for (const auto ms: m_module_ss->getLMetaState()) {
        if (ms->hasLocalCycle() && sent.insert(ms->getName()[module]).second) {
            info.cyclic_sccs.push_back(ms->getSCCName(module));
        }
    }
    m_info_pub->publish(info);
    LOG_INFO(get_logger(), "Published the information of the module: %zu SCCs with a local cycle",
             info.cyclic_sccs.size());
}

auto BaseNode::infoReceiver(const ros2dss::ModuleInfo &info) -> void {
    if (info.id >= m_info_received.size() || info.id == m_petri->getPetriID() || m_info_received[info.id]) return;
    auto &cyclic {m_cyclic_sccs[info.id]};
    for (const auto &name: info.cyclic_sccs) {
        // An SCC name never seen here is in the name of no metastate of this module
        if (const uint32_t id {dss::NameTable::instance().find(name)}; id != dss::NameTable::npos) cyclic.insert(id);
    }
    m_info_received[info.id] = true;
    LOG_INFO(get_logger(), "Received the information of module %u", info.id);
}

auto BaseNode::allInfoReceived() const -> bool {
    return std::all_of(m_info_received.begin(), m_info_received.end(), [](const bool b) { return b; });
}

auto BaseNode::finalize() -> void {
    const auto start {std::chrono::steady_clock::now()};
    // The sync-closure of the SCCs has been computed during the construction (see ModuleSS::closeMetaState())
    // Reduction by bisimulation (coarsest equivalence), then the arcs that became equal are removed
    if (_enabled_reduction) m_module_ss->reduceByBisimulation();
    m_module_ss->compactSyncArcs();
    // SCCs where the module may stay forever because another module can loop forever
    m_module_ss->markOthersCanLoop(m_cyclic_sccs);
    // Only needed by the construction
    decltype(m_cyclic_sccs)().swap(m_cyclic_sccs);

    if (!_dot_file.empty()) {
        if (writeDot(_dot_file)) RCLCPP_INFO(get_logger(), "Graph of module %u saved in %s", m_petri->getPetriID(),
                                             _dot_file.c_str());
        else RCLCPP_ERROR(get_logger(), "Cannot write the graph in %s", _dot_file.c_str());
    }

    // The name index and the merged names are only needed by the construction
    m_module_ss->releaseConstructionData();
#ifdef __GLIBC__
    malloc_trim(0); // The memory freed since the construction (merged metastates, indexes) is given back to the system
#endif

    m_stats = m_module_ss->computeStats();
    m_stats.stored_states = m_petri->getStoredMarkingCount();
    m_stats.local_graphs = m_petri->getLocalGraphCount();
    m_module_ss->stats();

    // The properties of the module can now be checked. They are checked one at a time: all the requests are kept
    // (the default depth of a service, 10, would drop the requests beyond while a property is being checked)
    m_check_service = create_service<ros2dss::CheckProperty>(
        checkServiceName(m_petri->getPetriID()),
        [this](const std::shared_ptr<ros2dss::CheckProperty::Request> request,
               std::shared_ptr<ros2dss::CheckProperty::Response> response) {
            checkProperty(request, response);
        }, rclcpp::ServicesQoS().keep_all());
    m_finalized = true;
    const auto duration {std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start).count()};
    LOG_INFO(get_logger(), "Finalisation time: %ld ms", duration);
    (void) duration;
}

auto BaseNode::checkProperty(const std::shared_ptr<ros2dss::CheckProperty::Request> request,
                             std::shared_ptr<ros2dss::CheckProperty::Response> response) -> void {
    const auto verdict {dss::checkProperty(request->formula, m_module_ss.get(), m_petri, request->fairness)};
    response->verdict = verdict.verdict;
    response->reason = verdict.reason;
    response->buchi_states = static_cast<uint32_t>(verdict.buchi_states);
    response->time = verdict.time;
    RCLCPP_INFO(get_logger(), "Property [%s]%s: %s (%.3f s)%s%s", request->formula.c_str(),
                request->fairness ? " (fairness)" : "", verdict.verdict.c_str(), verdict.time,
                verdict.reason.empty() ? "" : ": ", verdict.reason.c_str());
}

auto BaseNode::quit() -> void {
    RCLCPP_INFO(get_logger(), "Command QUIT received: module %u stops", m_petri->getPetriID());
    requestShutdown();
}

auto BaseNode::statsToString() const -> std::string {
    std::ostringstream out;
    out << m_stats.metastates << ' ' << m_stats.sccs << ' ' << m_stats.sync_arcs << ' ' << m_stats.local_arcs << ' '
        << m_stats.states << ' ' << m_stats.stored_states << ' ' << m_stats.local_graphs << ' '
        << m_stats.built_metastates;
    return out.str();
}

auto BaseNode::statsFromString(const std::string &str) -> dss::ModuleStats {
    dss::ModuleStats stats;
    std::istringstream in {str};
    in >> stats.metastates >> stats.sccs >> stats.sync_arcs >> stats.local_arcs >> stats.states
       >> stats.stored_states >> stats.local_graphs >> stats.built_metastates;
    return stats;
}

namespace {
    // A dot string literal: text between double quotes, with its quotes and backslashes escaped
    std::string dotQuote(const std::string &text) {
        std::string res {"\""};
        for (const char c: text) {
            if (c == '"' || c == '\\') res.push_back('\\');
            res.push_back(c);
        }
        return res + "\"";
    }
}

/*
 * Layout of DSS-Checker (DSSBuilder::writeDot()), for the module of this node:
 *  - a cluster per metastate, labelled by its name (one SCC per module) and the index of the module;
 *  - in it, a dashed cluster per SCC, with its markings (a sync-closed SCC is drawn in bold green), and the local arcs;
 *  - the sync arcs, in red, labelled (component of the module in the source product, transition), "-" if the module
 *    does not take part in the synchronisation. A sync arc goes from the marking that names the source metastate (its
 *    first marking of the SCC of its name) to the one of the destination metastate. Graphviz cannot draw an edge from
 *    a cluster to itself: a reflexive arc goes through a helper node outside the metastate, which carries its label.
 * The identifiers are generated (ms<i>, ms<i>_m<j>...): names of markings contain characters dot does not accept.
 */
auto BaseNode::writeDot(const std::string &filename) const -> bool {
    std::ofstream out {filename};
    if (!out) return false;
    const auto module {m_petri->getPetriID()};
    const auto &metastates {m_module_ss->getLMetaState()};
    std::unordered_map<const dss::MetaState *, size_t> index;
    for (size_t i {}; i < metastates.size(); ++i) index[metastates[i]] = i;
    // Node of a marking of the metastate of index i (the markings of a local graph may be shared by several
    // metastates: the node identifier includes the metastate)
    const auto markingNode {[](const size_t i, const size_t j) {
        return "ms" + std::to_string(i) + "_m" + std::to_string(j);
    }};
    // Anchor of the sync arcs of a metastate: its first marking of the SCC of its name
    const auto anchor {[&](const dss::MetaState *ms) {
        const auto &markings {ms->getListMarkings()};
        const dss::SCC *scc {ms->findSCCByName(ms->getSCCName(module))};
        const dss::Marking *marking {scc && !scc->getListStates()->empty() ? scc->getListStates()->front()
                                                                            : markings.front()};
        const auto it {std::find(markings.begin(), markings.end(), marking)};
        return markingNode(index.at(ms), static_cast<size_t>(it - markings.begin()));
    }};

    // newrank: without it, Graphviz (2.43) fails ("trouble in init_rank") on some graphs whose edges link clusters
    out << "digraph module" << module << " {\ncompound=true\nnewrank=true\n";
    for (size_t i {}; i < metastates.size(); ++i) {
        const dss::MetaState *ms {metastates[i]};
        const auto &markings {ms->getListMarkings()};
        std::unordered_map<const dss::Marking *, size_t> position;
        for (size_t j {}; j < markings.size(); ++j) position[markings[j]] = j;

        out << "subgraph cluster_ms" << i << " {\n";
        const auto &sccs {*ms->getListSCCs()};
        for (size_t k {}; k < sccs.size(); ++k) {
            const dss::SCC *scc {sccs[k]};
            out << "subgraph cluster_ms" << i << "_scc" << k << " {\n";
            for (const auto marking: *scc->getListStates()) {
                out << markingNode(i, position.at(marking)) << " [label=" << dotQuote(m_petri->getMarkingName(*marking))
                    << "];\n";
            }
            out << "label=" << dotQuote(scc->getName()) << "\n";
            if (ms->isSyncClosed(scc)) out << "style=\"dashed,bold\";color=green;fontcolor=green\n";
            else out << "style=dashed;color=black;fontcolor=black\n";
            out << "}\n";
        }
        for (size_t j {}; j < markings.size(); ++j) {
            for (const auto &[transition, dest]: markings[j]->getListSucc()) {
                out << markingNode(i, j) << " -> " << markingNode(i, position.at(dest)) << " [label="
                    << dotQuote(transition->getName()) << "];\n";
            }
        }
        out << "label=" << dotQuote(ms->toString() + std::to_string(module)) << "\nstyle=solid\n}\n";

        const std::string source_cluster {"cluster_ms" + std::to_string(i)};
        const std::string source_node {anchor(ms)};
        size_t loop_count {};
        for (const auto &arc: ms->getSyncSucc()) {
            const dss::MetaState *dest {arc.getDestination()};
            const dss::SCC *source_scc {arc.getSourceSCC(*ms)};
            const std::string label {dotQuote("(" + (source_scc ? source_scc->getName() : dss::ArcSync::tau) + "," +
                                              arc.getTransitionName() + ")")};
            if (dest == ms) {
                const std::string loop {"loop_ms" + std::to_string(i) + "_" + std::to_string(loop_count++)};
                out << loop << " [shape=plaintext,fontcolor=red,width=0,height=0,margin=0.05,label=" << label << "]\n";
                out << source_node << " -> " << loop << " [ltail=" << source_cluster << ",color=red,arrowhead=none]\n";
                out << source_node << " -> " << loop << " [ltail=" << source_cluster << ",color=red,dir=back]\n";
                continue;
            }
            const auto it {index.find(dest)};
            if (it == index.end()) continue; // Not a metastate of the module (cannot happen once finalised)
            out << source_node << " -> " << anchor(dest) << " [lhead=cluster_ms" << it->second << ",ltail="
                << source_cluster << ",color=red,label=" << label << "]\n";
        }
    }
    out << "}\n";
    return static_cast<bool>(out);
}
