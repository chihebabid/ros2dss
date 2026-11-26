//
// Created by chiheb on 04/02/25.
//

#include <chrono>
#include <fstream>
#include "gmisc.h"


BaseNode::BaseNode(dss::PetriNet *petri, const string &name): Node(name, rclcpp::NodeOptions()), m_petri(petri),
    m_module_ss(std::make_unique<dss::ModuleSS>(petri->getPetriID())),
    m_remote_info(petri->getModulesCount()), m_names(petri->getModulesCount()),
    m_info_received(petri->getModulesCount(), false) {
    LOG_INFO(get_logger(), "My node name %s: ", this->get_name());
    m_names[m_petri->getPetriID()] = {m_petri->getPlaceNames(), m_petri->getTransitionNames()};
    m_info_received[m_petri->getPetriID()] = true;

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
    info.places = m_petri->getPlaceNames();
    info.transitions = m_petri->getTransitionNames();
    info.metastates.reserve(m_module_ss->getMetaStateCount());
    for (const auto ms: m_module_ss->getLMetaState()) {
        ros2dss::MetaStateInfo ms_info;
        ms_info.name = ms->getName();
        ms_info.local_cycle = ms->hasLocalCycle();
        info.metastates.push_back(std::move(ms_info));
    }
    m_info_pub->publish(info);
    LOG_INFO(get_logger(), "Published the information about %zu metastates", info.metastates.size());
}

auto BaseNode::infoReceiver(const ros2dss::ModuleInfo &info) -> void {
    if (info.id >= m_info_received.size() || info.id == m_petri->getPetriID() || m_info_received[info.id]) return;
    auto &remote {m_remote_info[info.id]};
    for (const auto &ms_info: info.metastates) {
        remote[dss::nameKey(ms_info.name)] = {ms_info.local_cycle};
    }
    m_names[info.id] = {info.places, info.transitions};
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
    m_module_ss->markOthersCanLoop(m_remote_info);

    if (!_dot_file.empty()) {
        if (writeDot(_dot_file)) RCLCPP_INFO(get_logger(), "Graph of module %u saved in %s", m_petri->getPetriID(),
                                             _dot_file.c_str());
        else RCLCPP_ERROR(get_logger(), "Cannot write the graph in %s", _dot_file.c_str());
    }

    m_stats = m_module_ss->computeStats();
    m_stats.stored_states = m_petri->getStoredMarkingCount();
    m_stats.local_graphs = m_petri->getLocalGraphCount();
    m_module_ss->stats();

    if (!_formula_file.empty()) {
        if (!dss::modelCheckingAvailable()) {
            RCLCPP_ERROR(get_logger(), "ros2dss has been built without Spot: properties of %s are not checked",
                         _formula_file.c_str());
        } else {
            m_results = dss::checkProperties(_formula_file, m_names, m_module_ss.get(), m_petri, _fairness);
            for (const auto &res: m_results) {
                if (res.module != static_cast<int>(m_petri->getPetriID())) continue;
                RCLCPP_INFO(get_logger(), "Property #%u [%s]: %s (%.3f s)", res.index, res.formula.c_str(),
                            res.result.c_str(), res.time);
            }
        }
    }
    m_finalized = true;
    const auto duration {std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start).count()};
    LOG_INFO(get_logger(), "Finalisation time: %ld ms", duration);
    (void) duration;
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
            const dss::SCC *source_scc {arc.getSourceSCC()};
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
