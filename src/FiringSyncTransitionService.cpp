//
// Created by chiheb on 01/02/25.
//
#include "gmisc.h"

using std::placeholders::_1;
using std::placeholders::_2;

FiringSyncTransitionService::FiringSyncTransitionService(dss::PetriNet *petri): Node(
        "firing_sync_transitions" + std::to_string(petri->getPetriID()),
        rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false)), m_petri(petri) {
    std::string service_name{"firing_sync_transitions_service" + std::to_string(m_petri->getPetriID())};
    m_server_firing_service = create_service<ros2dss::FiringSyncTransitionSrv>(
        std::move(service_name), std::bind(&FiringSyncTransitionService::firingSyncTransitionsService, this, _1, _2));
}

void FiringSyncTransitionService::firingSyncTransitionsService(
    const std::shared_ptr<ros2dss::FiringSyncTransitionSrv::Request> req,
    std::shared_ptr<ros2dss::FiringSyncTransitionSrv::Response> resp) {
    ml_firings.clear();
    m_petri->clearPendingGraphs();
    const dss::MetaState *ms {m_slave_node->moveToMetaState(req->source_product)};
    resp->found = ms != nullptr;
    if (!ms) {
        RCLCPP_ERROR(get_logger(), "Didn't find requested metastate %s !",
                     dss::vectorToStdString(req->source_product).c_str());
        return;
    }
    for (const auto scc: *ms->getListSCCs()) {
        if (scc->isTerminal()) resp->terminal_sccs.push_back(scc->getName());
    }
    for (const auto &transition: m_petri->getSyncEnabled(ms)) {
        auto &firings {ml_firings[transition]};
        firings = m_petri->fireSync(transition, ms);
        for (const auto &f: firings) {
            ros2dss::Firing firing;
            firing.transition = transition;
            firing.source = f.source->getName();
            firing.target = f.target;
            resp->lfiring.emplace_back(std::move(firing));
        }
    }
}

void FiringSyncTransitionService::setNode(SlaveNode *node) {
    m_slave_node = node;
}

const dss::Marking *FiringSyncTransitionService::findReached(const std::string &transition,
                                                             const std::string &target) const {
    const auto found {ml_firings.find(transition)};
    if (found == ml_firings.end()) return nullptr;
    const auto it {std::find_if(found->second.begin(), found->second.end(), [&target](const dss::SyncFiring &f) {
        return f.target == target;
    })};
    return it == found->second.end() ? nullptr : &it->reached;
}
