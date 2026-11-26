//
// Created by chiheb on 04/02/25.
//

#include "gmisc.h"

using namespace std::chrono_literals;

SlaveNode::SlaveNode(dss::PetriNet *petri,
                     std::shared_ptr<FiringSyncTransitionService> firing_service): BaseNode(
        petri, "dss_slave" + std::to_string(petri->getPetriID())),
    m_firing_sync_transition_service(firing_service) {
    rclcpp::QoS qos(rclcpp::KeepLast(petri->getModulesCount()));
    qos.durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);

    // Create 'dss/response' topic
    m_response_pub = create_publisher<ros2dss::Response>("dss/response", qos);

    // Subscribe to 'dss/command' topic
    m_command_sub = this->create_subscription<ros2dss::Command>(
        "/dss/command", qos, [this](const ros2dss::Command &msg) {
            command_receiver(msg);
        });

    m_firing_sync_transition_service->setNode(this);

    // Creates services for adding info about firing sync transitions
    std::string service_name{"adding_info_sync_service" + std::to_string(m_petri->getPetriID())};
    m_server_service = create_service<ros2dss::InfoFiring>(std::move(service_name),
                                                           std::bind(&SlaveNode::executeService, this,
                                                                     placeholders::_1, placeholders::_2));
}


auto SlaveNode::run() -> void {
    if (m_finalize_requested && !m_finalized && allInfoReceived()) {
        finalize();
        m_response.msg = "ACK_FINALIZE";
        m_response.id = m_petri->getPetriID();
        m_response.scc = statsToString();
        m_response.sync.clear();
        for (const auto &res: m_results) {
            if (res.module == static_cast<int>(m_petri->getPetriID())) m_response.sync.push_back(res.toLine());
        }
        m_response_pub->publish(m_response);
        m_finalize_acked = true;
        m_finalize_ack_time = std::chrono::steady_clock::now();
    }
    // Normally stopped by TERMINATE; do not wait forever if the master node has gone
    if (m_finalize_acked && std::chrono::steady_clock::now() - m_finalize_ack_time > 30s) {
        RCLCPP_WARN(get_logger(), "No TERMINATE command received: stopping");
        requestShutdown();
    }
}

auto SlaveNode::publishResponse(const std::string &msg) -> void {
    m_response.msg = msg;
    m_response.id = m_petri->getPetriID();
    m_response.scc.clear();
    m_response.sync.clear();
    m_response_pub->publish(m_response);
}

auto SlaveNode::command_receiver(const ros2dss::Command &msg) -> void {
    LOG_INFO(get_logger(), "Received: %s", msg.cmd.c_str());
    if (msg.cmd == "INIT") {
        publishResponse("ACK");
    } else if (msg.cmd == "GET_METASTATE") {
        m_current_meta_state = m_petri->getMetaState(m_petri->getMarquage());
        m_response.msg = "ACK_GET_METASTATE";
        m_response.id = m_petri->getPetriID();
        m_response.scc = m_current_meta_state->getInitialSCC()->getName();
        m_response.sync.clear();
        m_response_pub->publish(m_response);
    } else if (msg.cmd == "SET_METASTATE_NAME") {
        if (m_current_meta_state && !m_module_ss->findMetaState(dss::vectorStringToArrayModel(msg.sync))) {
            m_current_meta_state->setName(msg.sync);
            m_module_ss->insertMS(m_current_meta_state);
            m_module_ss->setInitialState(m_current_meta_state->getName(), *m_current_meta_state->getInitialMarking());
        }
        publishResponse("ACK_SET_METASTATE_NAME");
    } else if (msg.cmd == "FINALIZE") {
        if (!m_finalize_requested) {
            m_finalize_requested = true;
            publishInfo();
        }
    } else if (msg.cmd == "TERMINATE") {
        LOG_INFO(get_logger(), "Received command to terminate");
        m_response_pub->wait_for_all_acked(1s);
        requestShutdown();
    } else {
        RCLCPP_ERROR(get_logger(), "Unknown command: %s", msg.cmd.c_str());
    }
}

auto SlaveNode::getCurrentMetaState() const -> dss::MetaState * {
    return m_current_meta_state;
}

auto SlaveNode::moveToMetaState(const std::vector<std::string> &name) -> dss::MetaState * {
    m_current_meta_state = m_module_ss->findMetaState(dss::vectorStringToArrayModel(name));
    return m_current_meta_state;
}

/*
 * Add the sync arcs (source product, transition) from the current metastate to the metastates named target_ms,
 * built if is_new is set:
 *  - if the module takes part in transition, from the marking reached by its last firing in the SCC of target_ms;
 *  - otherwise, its markings are those of the current metastate.
 * Its arcs are then complete: the current metastate is closed (sync-closure and compaction of its arcs).
 */
auto SlaveNode::executeService(const std::shared_ptr<ros2dss::InfoFiring::Request> req,
                               std::shared_ptr<ros2dss::InfoFiring::Response> resp) -> void {
    (void) resp;
    if (!m_current_meta_state) {
        RCLCPP_ERROR(get_logger(), "No current metastate");
        return;
    }
    const size_t modules {req->modules};
    const size_t count {req->is_new.size()};
    if (modules != m_petri->getModulesCount() || req->transitions.size() != count
        || req->source_product.size() != modules * count || req->target_ms.size() != modules * count
        || req->terminal_counts.size() != modules) {
        RCLCPP_ERROR(get_logger(), "Malformed firing info request");
        return;
    }
    dss::ArrayModel<std::string> source(modules), target(modules);
    for (size_t k {}; k < count; ++k) {
        const auto &transition {req->transitions[k]};
        const bool synced {m_petri->isSynchronisedOn(transition)};
        const std::string &label {synced ? transition : dss::ArcSync::tau};
        for (size_t i {}; i < modules; ++i) {
            source[i] = req->source_product[k * modules + i];
            target[i] = req->target_ms[k * modules + i];
        }
        dss::MetaState *dest_ms {m_module_ss->findMetaState(target)};
        if (!req->is_new[k] && !dest_ms) {
            RCLCPP_ERROR(get_logger(), "Existing target MS not found %s",
                         dss::arrayModelToStdString(target).c_str());
            continue;
        }
        if (!dest_ms) {
            const dss::Marking *marking {m_current_meta_state->getInitialMarking()};
            if (synced) {
                marking = m_firing_sync_transition_service->findReached(transition, target[m_petri->getPetriID()]);
                if (!marking) {
                    RCLCPP_ERROR(get_logger(), "Destination SCC not found %s",
                                 target[m_petri->getPetriID()].c_str());
                    continue;
                }
            }
            dest_ms = m_petri->getMetaState(*marking);
            dest_ms->setName(target);
            m_module_ss->insertMS(dest_ms);
        }
        m_current_meta_state->addSyncArc(source, label, dest_ms);
    }
    // The arcs of the current metastate are complete: sync-closure, then compaction
    std::vector<std::vector<std::string>> terminals(modules);
    size_t next {};
    for (size_t i {}; i < modules; ++i) {
        const size_t n {req->terminal_counts[i]};
        if (next + n > req->terminal_sccs.size()) {
            RCLCPP_ERROR(get_logger(), "Malformed terminal SCCs in firing info request");
            return;
        }
        terminals[i].assign(req->terminal_sccs.begin() + static_cast<std::ptrdiff_t>(next),
                            req->terminal_sccs.begin() + static_cast<std::ptrdiff_t>(next + n));
        next += n;
    }
    m_module_ss->closeMetaState(m_current_meta_state, terminals);
}
