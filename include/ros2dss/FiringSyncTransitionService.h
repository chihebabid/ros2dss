//
// Created by chiheb on 01/02/25.
//

#ifndef FIRINGSYNCTRANSITIONSERVICE_H
#define FIRINGSYNCTRANSITIONSERVICE_H
#include "gmisc.h"
class SlaveNode;

/*
 * Service firing_sync_transitions_service<id>: the master asks the module to move to one of its metastates and to fire
 * its sync transitions enabled in it. It answers the (transition, source SCC, reached SCC) triples; the reached
 * markings are kept until the next request, to build the destination metastates (see SlaveNode::executeService()).
 */
class FiringSyncTransitionService : public rclcpp::Node {
public:
    explicit FiringSyncTransitionService(dss::PetriNet *);
    void setNode(SlaveNode *);
    // Marking reached by firing transition (last request) in the SCC named target, nullptr if none
    [[nodiscard]] const dss::Marking *findReached(const std::string &transition, const std::string &target) const;

private:
    void firingSyncTransitionsService(const std::shared_ptr<ros2dss::FiringSyncTransitionSrv::Request>,
                                      std::shared_ptr<ros2dss::FiringSyncTransitionSrv::Response>);
    dss::PetriNet *m_petri;
    rclcpp::Service<ros2dss::FiringSyncTransitionSrv>::SharedPtr m_server_firing_service {};
    SlaveNode *m_slave_node {};
    std::map<std::string, std::vector<dss::SyncFiring>> ml_firings; // Firings of each transition
};
#endif //FIRINGSYNCTRANSITIONSERVICE_H
