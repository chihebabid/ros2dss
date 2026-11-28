//
// Created by chiheb on 04/02/25.
//

#ifndef SLAVENODE_H
#define SLAVENODE_H

#include <chrono>
#include "gmisc.h"

// Node of a module other than module 0: it builds the state space of its module as driven by the master node
class SlaveNode : public BaseNode {
public:
    SlaveNode(dss::PetriNet *petri, std::shared_ptr<FiringSyncTransitionService> firing_service);
    auto run() -> void override;
    // The slave only reacts to the requests and commands of the master node, and to the information of the modules
    auto waitsForEvents() const -> bool override { return true; }
    auto getCurrentMetaState() const -> dss::MetaState *;
    // The metastate named name becomes the current one; nullptr if there is none
    auto moveToMetaState(const std::vector<std::string> &name) -> dss::MetaState *;

private:
    auto command_receiver(const ros2dss::Command &msg) -> void;
    auto publishResponse(const std::string &msg) -> void;

    rclcpp::Publisher<ros2dss::Response>::SharedPtr m_response_pub;
    ros2dss_project::msg::Response m_response;
    shared_ptr<FiringSyncTransitionService> m_firing_sync_transition_service;

    rclcpp::Subscription<ros2dss::Command>::SharedPtr m_command_sub;

    rclcpp::Service<ros2dss::InfoFiring>::SharedPtr m_server_service {};

    bool m_finalize_requested {false};

    void executeService(const std::shared_ptr<ros2dss::InfoFiring::Request>,
                        std::shared_ptr<ros2dss::InfoFiring::Response>);
};


#endif //SLAVENODE_H
