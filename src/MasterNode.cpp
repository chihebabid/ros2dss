//
// Created by chiheb on 04/02/25.
//

#include <iomanip>
#include "gmisc.h"

using namespace std::chrono_literals;

MasterNode::MasterNode(dss::PetriNet *petri,
                       std::shared_ptr<rclcpp::executors::MultiThreadedExecutor>
                       _executor): BaseNode(petri, "dss_master"), m_executor(_executor),
                                   m_ack_modules(petri->getModulesCount()),
                                   m_metastate_building_name(petri->getModulesCount()),
                                   ml_module_stats(petri->getModulesCount()),
                                   ml_module_results(petri->getModulesCount()) {
    rclcpp::QoS qos(rclcpp::KeepLast(petri->getModulesCount()));
    qos.durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);

    // Create 'dss/command' topic
    m_command_pub = create_publisher<ros2dss::Command>("dss/command", qos);

    // Subscribe to 'dss/response' topic
    m_response_sub = this->create_subscription<ros2dss::Response>(
        "/dss/response", qos, [this](const ros2dss::Response &msg) {
            response_receiver(msg);
        });
    m_ack_modules.reset();

    m_ack_modules[m_petri->getPetriID()] = 1;
    LOG_INFO(get_logger(), "Modules count: %d", m_petri->getModulesCount());

    ml_clients_firing_info.resize(m_petri->getModulesCount());
    for (size_t i{1}; i < m_petri->getModulesCount(); ++i) {
        std::string client_name = "adding_info_sync_service" + std::to_string(i);
        ml_clients_firing_info[i] = create_client<ros2dss::InfoFiring>(client_name);
        while (!ml_clients_firing_info[i]->wait_for_service(10ms)) {
            if (!rclcpp::ok()) {
                RCLCPP_ERROR(get_logger(), "Service Info: interrupted while waiting...");
                return;
            }
        }
    }

    // Creating clients for firing sync transition services
    ml_client_firing_service.resize(m_petri->getModulesCount());
    for (size_t i{1}; i < m_petri->getModulesCount(); ++i) {
        std::string client_name = "firing_sync_transitions_service" + std::to_string(i);
        ml_client_firing_service[i] = create_client<ros2dss::FiringSyncTransitionSrv>(client_name);
        while (!ml_client_firing_service[i]->wait_for_service(10ms)) {
            if (!rclcpp::ok()) {
                RCLCPP_ERROR(get_logger(), "Service Firing Sync: interrupted while waiting...");
                return;
            }
        }
    }
    m_start = std::chrono::steady_clock::now();
}

auto MasterNode::publishCommand(const std::string &cmd) -> void {
    m_command.cmd = cmd;
    m_command.scc.clear();
    m_command.sync.clear();
    m_command.target_ms.clear();
    m_command.source_product.clear();
    m_command.transition.clear();
    m_command_pub->publish(m_command);
}

auto MasterNode::run() -> void {
    switch (m_current_state) {
        case state_t::GET_SYNC_FUSION:
            m_current_state = state_t::INIT;
            break;

        case state_t::INIT:
            if (m_command_pub->get_subscription_count() == m_petri->getModulesCount() - 1) {
                publishCommand("INIT");
                statemachineMoveToState(state_t::BUILD_INITIAL_META_STATE);
            }
            break;

        case state_t::BUILD_INITIAL_META_STATE:
            buildInitialMetaState();
            m_current_state = state_t::BUILD_META_STATE;
            break;

        case state_t::BUILD_META_STATE:
            if (m_ack_modules.all()) {
                m_current_meta_state->setName(m_metastate_building_name);
                m_module_ss->insertMS(m_current_meta_state);
                m_module_ss->setInitialState(m_metastate_building_name, *m_current_meta_state->getInitialMarking());
                m_meta_states_stack.push(m_current_meta_state);
                m_ack_modules.reset();
                m_command.cmd = "SET_METASTATE_NAME";
                m_command.sync = m_metastate_building_name;
                m_command.scc.clear();
                m_command.target_ms.clear();
                m_command.source_product.clear();
                m_command.transition.clear();
                m_command_pub->publish(m_command);
                m_current_state = state_t::SEND_METASTATE_NAME;
            }
            break;

        case state_t::SEND_METASTATE_NAME:
            // Wait until every module has named its initial metastate
            statemachineMoveToState(state_t::POP_METASTATE);
            break;

        case state_t::POP_METASTATE:
            if (m_meta_states_stack.empty()) {
                m_current_state = state_t::FINALIZE;
            } else {
                m_current_meta_state = m_meta_states_stack.top();
                m_meta_states_stack.pop();
                exploreMetaState();
            }
            break;

        case state_t::FINALIZE: {
            const auto duration {std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - m_start).count()};
            RCLCPP_INFO(get_logger(), "DSS building time: %ld ms", duration);
            m_ack_modules.reset();
            publishCommand("FINALIZE");
            publishInfo();
            m_current_state = state_t::WAIT_FINALIZE;
            break;
        }

        case state_t::WAIT_FINALIZE:
            if (!m_finalized && allInfoReceived()) {
                finalize();
                ml_module_stats[m_petri->getPetriID()] = m_stats;
                ml_module_results[m_petri->getPetriID()] = m_results;
            }
            if (m_finalized && m_ack_modules.all()) m_current_state = state_t::TERMINATE;
            break;

        case state_t::TERMINATE: {
            printReport();
            const auto duration {std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - m_start).count()};
            RCLCPP_INFO(get_logger(), "Total time (building, finalisation and model checking): %ld ms", duration);
            publishCommand("TERMINATE");
            m_command_pub->wait_for_all_acked(2s);
            requestShutdown();
            break;
        }
    }
}

auto MasterNode::response_receiver(const ros2dss::Response &resp) -> void {
    if (resp.id >= m_petri->getModulesCount()) return;
    if (resp.msg == "ACK" and m_current_state == state_t::INIT) {
        m_ack_modules[resp.id] = 1;
    } else if (resp.msg == "ACK_GET_METASTATE" and m_current_state == state_t::BUILD_META_STATE) {
        m_metastate_building_name[resp.id] = resp.scc;
        m_ack_modules[resp.id] = 1;
    } else if (resp.msg == "ACK_SET_METASTATE_NAME" and m_current_state == state_t::SEND_METASTATE_NAME) {
        m_ack_modules[resp.id] = 1;
    } else if (resp.msg == "ACK_FINALIZE") {
        ml_module_stats[resp.id] = statsFromString(resp.scc);
        auto &results {ml_module_results[resp.id]};
        results.clear();
        for (const auto &line: resp.sync) results.push_back(dss::PropertyResult::fromLine(line));
        m_ack_modules[resp.id] = 1;
    }
}

auto MasterNode::buildInitialMetaState() -> void {
    m_current_meta_state = m_petri->getMetaState(m_petri->getMarquage());
    m_metastate_building_name[m_petri->getPetriID()] = m_current_meta_state->getInitialSCC()->getName();
    publishCommand("GET_METASTATE");
}

auto MasterNode::statemachineMoveToState(const state_t state) -> void {
    if (m_ack_modules.all()) {
        m_ack_modules.reset();
        m_current_state = state;
    }
}

/*
 * Build the sync arcs leaving the current product of metastates (as DSSBuilder does in DSS-Checker):
 *  1. every module moves to its metastate named as the current one and fires its enabled sync transitions: it gives
 *     the (transition, source SCC, reached SCC) triples of its firings (in parallel);
 *  2. a fusion set is enabled if every module taking part in it can fire its transition. For each enabled fusion set,
 *     a module that does not take part has "-" as source (any SCC of its metastate) and the SCC of the name of its
 *     metastate as reached SCC. Every combination of the firings of the modules is a sync arc, from a source product
 *     to the metastates named by the product of the reached SCCs (built if new);
 *  3. the arcs are sent to the other modules, in a single request per module (in parallel).
 */
auto MasterNode::exploreMetaState() -> void {
    const uint32_t modules {m_petri->getModulesCount()};
    auto fusion {m_petri->getManageTransitionFusionSet()};
    fusion->reset();
    m_petri->clearPendingGraphs();

    // 1. Firings of the other modules, then of the master module
    std::vector<std::map<std::string, std::vector<dss::firing_sync_t>>> firings(modules);
    // Terminal SCCs of the metastate named as the current one, in each module
    std::vector<std::vector<std::string>> terminals(modules);
    for (const auto scc: *m_current_meta_state->getListSCCs()) {
        if (scc->isTerminal()) terminals[m_petri->getPetriID()].push_back(scc->getName());
    }
    std::vector<std::pair<uint32_t, rclcpp::Client<ros2dss::FiringSyncTransitionSrv>::SharedFuture>> futures;
    for (uint32_t i {1}; i < modules; ++i) {
        auto request {std::make_shared<ros2dss::FiringSyncTransitionSrv::Request>()};
        request->source_product = m_current_meta_state->getName();
        futures.emplace_back(i, ml_client_firing_service[i]->async_send_request(request).future.share());
    }
    std::map<std::string, std::vector<dss::SyncFiring>> own_firings; // Reached markings kept until the arcs are built
    for (const auto &transition: m_petri->getSyncEnabled(m_current_meta_state)) {
        auto &list {own_firings[transition]};
        list = m_petri->fireSync(transition, m_current_meta_state);
        for (const auto &f: list) firings[0][transition].push_back({f.source->getName(), f.target, &f.reached});
    }
    for (auto &[i, future]: futures) {
        while (future.wait_for(0s) != std::future_status::ready) {
            if (!rclcpp::ok()) return;
            m_executor->spin_some(1ms);
        }
        const auto response {future.get()};
        if (!response->found) {
            RCLCPP_ERROR(get_logger(), "Module %u has no metastate %s", i, m_current_meta_state->toString().c_str());
        }
        for (const auto &f: response->lfiring) firings[i][f.transition].push_back({f.source, f.target});
        terminals[i] = response->terminal_sccs;
    }

    // 2. Enabled fusion sets
    for (uint32_t i {}; i < modules; ++i) {
        std::set<std::string> enabled;
        for (const auto &[transition, list]: firings[i]) {
            if (!list.empty()) enabled.insert(transition);
        }
        fusion->enableSetFusion(enabled, i);
    }
    auto enabled_fusion_sets {fusion->getEnabledFusionSets()};

    auto request {std::make_shared<ros2dss::InfoFiring::Request>()};
    request->modules = modules;
    // The fusion sets are fired in the reverse order of their names
    for (auto it {enabled_fusion_sets.rbegin()}; it != enabled_fusion_sets.rend(); ++it) {
        const std::string &transition {*it};
        std::vector<std::vector<dss::firing_sync_t>> received_scc(modules);
        for (uint32_t i {}; i < modules; ++i) {
            const bool synced {i == 0 ? m_petri->isSynchronisedOn(transition)
                                      : fusion->isFusionSetSyncedOnModule(transition, i)};
            if (synced) {
                received_scc[i] = firings[i][transition];
            } else {
                // Not synchronised: any SCC of its metastate, which stays the same
                received_scc[i].push_back({dss::ArcSync::tau, m_current_meta_state->getSCCName(i),
                                           i == 0 ? m_current_meta_state->getInitialMarking() : nullptr});
            }
        }
        const std::string label {m_petri->isSynchronisedOn(transition) ? transition : dss::ArcSync::tau};
        for (auto &[source, dest_name, reached]: dss::buildMetaStatesNames(received_scc)) {
            auto dest_ms {m_module_ss->findMetaState(dest_name)};
            const bool is_new {dest_ms == nullptr};
            if (is_new) {
                dest_ms = m_petri->getMetaState(*reached);
                dest_ms->setName(dest_name);
                m_module_ss->insertMS(dest_ms);
                m_meta_states_stack.push(dest_ms);
            }
            m_current_meta_state->addSyncArc(source, label, dest_ms);
            request->transitions.push_back(transition);
            for (size_t i {}; i < modules; ++i) {
                request->source_product.push_back(source[i]);
                request->target_ms.push_back(dest_name[i]);
            }
            request->is_new.push_back(is_new);
        }
    }

    // 3. Sync arcs of the other modules
    for (const auto &list: terminals) {
        request->terminal_counts.push_back(static_cast<uint32_t>(list.size()));
        request->terminal_sccs.insert(request->terminal_sccs.end(), list.begin(), list.end());
    }
    sendFiringInfoRequest(request);
    // 4. The arcs of the current metastate are complete: sync-closure, then compaction (each module does the same
    // when it receives the request)
    m_module_ss->closeMetaState(m_current_meta_state, terminals);
}

/*
 * Ask all the other modules to add the sync arcs from their current metastate (building the destination metastates
 * that are new), then to close it. The request is sent to all the modules, even without arcs (the metastate has to be
 * closed), then the answers are awaited.
 */
auto MasterNode::sendFiringInfoRequest(const std::shared_ptr<ros2dss::InfoFiring::Request> &request) -> void {
    if (m_petri->getModulesCount() < 2) return;
    std::vector<rclcpp::Client<ros2dss::InfoFiring>::SharedFuture> futures;
    for (size_t i{1}; i < m_petri->getModulesCount(); ++i) {
        futures.push_back(ml_clients_firing_info[i]->async_send_request(request).future.share());
    }
    for (auto &future: futures) {
        while (future.wait_for(0s) != std::future_status::ready) {
            if (!rclcpp::ok()) return;
            m_executor->spin_some(1ms);
        }
    }
}

auto MasterNode::printReport() -> void {
    const string rule(72, '=');
    std::ostringstream out;
    out << "\n" << rule << "\n DSS statistics\n" << rule << "\n";
    const auto row = [&out](const string &name, const dss::ModuleStats &r) {
        out << "  " << std::setw(6) << name << " | " << std::setw(11) << r.metastates << " | " << std::setw(10)
            << r.sccs << " | " << std::setw(10) << r.sync_arcs << " | " << std::setw(10) << r.local_arcs << " | "
            << std::setw(12) << r.states << " | " << std::setw(13) << r.stored_states << " | " << std::setw(12)
            << r.local_graphs << "\n";
    };
    const string line {"  -------+-------------+------------+------------+------------+--------------+"
                       "---------------+-------------\n"};
    out << "  " << std::setw(6) << "Module" << " | " << std::setw(11) << "Meta-states" << " | " << std::setw(10)
        << "SCCs" << " | " << std::setw(10) << "Sync arcs" << " | " << std::setw(10) << "Local arcs" << " | "
        << std::setw(12) << "Total states" << " | " << std::setw(13) << "Stored states" << " | " << std::setw(12)
        << "Local graphs" << "\n" << line;
    dss::ModuleStats total;
    for (size_t module {}; module < ml_module_stats.size(); ++module) {
        const auto &r {ml_module_stats[module]};
        row(std::to_string(module), r);
        total.metastates += r.metastates;
        total.sccs += r.sccs;
        total.sync_arcs += r.sync_arcs;
        total.local_arcs += r.local_arcs;
        total.states += r.states;
        total.stored_states += r.stored_states;
        total.local_graphs += r.local_graphs;
        total.built_metastates += r.built_metastates;
    }
    out << line;
    row("Total", total);
    if (total.built_metastates > total.metastates) {
        out << "  Reduction    : " << total.built_metastates << " meta-states built, "
            << total.built_metastates - total.metastates << " merged by bisimulation\n";
    }

    if (!_formula_file.empty() && dss::modelCheckingAvailable()) {
        out << "\n" << rule << "\n LTL\\X model checking (" << (_fairness ? "with" : "without") << " fairness)\n"
            << rule << "\n";
        size_t verified {}, violated {}, skipped {}, errors {};
        double total_time {};
        for (const auto &property: ml_module_results[m_petri->getPetriID()]) {
            dss::PropertyResult res {property};
            // The result is given by the node of the module of the property
            if (res.module >= 0) {
                const auto &list {ml_module_results[res.module]};
                const auto it {std::find_if(list.begin(), list.end(), [&res](const dss::PropertyResult &r) {
                    return r.index == res.index;
                })};
                if (it != list.end()) {
                    res.result = it->result;
                    res.buchi_states = it->buchi_states;
                    res.time = it->time;
                }
            }
            out << "\nProperty #" << res.index << "\n";
            out << "  Formula           : " << res.formula << "\n";
            if (res.module >= 0) {
                out << "  Module            : " << res.module << "\n";
                out << "  Buchi automaton   : " << res.buchi_states << " states (negation of the formula)\n";
            }
            out << "  Result            : " << (res.result.empty() ? "UNKNOWN" : res.result) << "\n";
            if (!res.reason.empty()) out << "  Reason            : " << res.reason << "\n";
            if (res.result == "SKIPPED") out << "  Hint              : names starting with F, G or X must be double-quoted\n";
            if (res.module >= 0) out << "  Verification time : " << res.time << " s\n";
            if (res.result == "VERIFIED") ++verified;
            else if (res.result == "VIOLATED") ++violated;
            else if (res.result == "SKIPPED") ++skipped;
            else ++errors;
            total_time += res.time;
        }
        out << "\n" << rule << "\n";
        out << "Summary           : " << verified + violated + skipped + errors << " properties, " << verified
            << " verified, " << violated << " violated, " << skipped << " skipped";
        if (errors) out << ", " << errors << " errors";
        out << "\nVerification time : " << total_time << " s (total, the modules check their properties in parallel)\n";
        out << rule << "\n";
    }
    std::cout << out.str() << std::flush;
}
