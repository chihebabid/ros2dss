//
// Created by chiheb on 04/02/25.
//

#ifndef MASTERNODE_H
#define MASTERNODE_H
#include <chrono>
#include "gmisc.h"

/*
 * Node of module 0: it builds its own state space and drives the construction of the DSS (depth-first search on the
 * products of metastates). Once the DSS is built, it waits for the other nodes to finalise their state space, then it
 * prints the statistics of the DSS. All the nodes then check the properties they are asked for, until QUIT.
 */
class MasterNode : public BaseNode {
    enum class state_t {
        GET_SYNC_FUSION, INIT, BUILD_INITIAL_META_STATE, BUILD_META_STATE, SEND_METASTATE_NAME, POP_METASTATE,
        FINALIZE, WAIT_FINALIZE, REPORT, READY
    };

public:
    MasterNode(dss::PetriNet *petri, std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> _executor);
    auto run() -> void override;
    // States waiting for the other nodes (their acknowledgements, subscriptions or information)
    auto waitsForEvents() const -> bool override {
        return m_current_state == state_t::INIT || m_current_state == state_t::BUILD_META_STATE
               || m_current_state == state_t::SEND_METASTATE_NAME || m_current_state == state_t::WAIT_FINALIZE
               || m_current_state == state_t::READY;
    }

private:
    auto response_receiver(const ros2dss::Response &msg) -> void;

    auto buildInitialMetaState() -> void;
    auto statemachineMoveToState(const state_t state) -> void;
    // Build the sync arcs leaving the current metastate, with the other modules
    auto exploreMetaState() -> void;
    auto sendFiringInfoRequest(const std::shared_ptr<ros2dss::InfoFiring::Request> &request) -> void;
    auto publishCommand(const std::string &cmd) -> void;
    // Print the statistics of the DSS (all the modules)
    auto printReport() -> void;

    rclcpp::Publisher<ros2dss::Command>::SharedPtr m_command_pub;
    std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> m_executor;

    ros2dss_project::msg::Command m_command;

    rclcpp::Subscription<ros2dss::Response>::SharedPtr m_response_sub;
    // Commands received once the DSS is built (QUIT). Created then: the other nodes are counted as the subscribers
    // of dss/command before the construction
    rclcpp::Subscription<ros2dss::Command>::SharedPtr m_command_sub;
    state_t m_current_state {state_t::INIT};

    AckManage m_ack_modules; // Used to check that all ACK are received

    dss::ArrayModel<std::string> m_metastate_building_name; // Used to store the name of the metastate being built
    std::stack<dss::MetaState *> m_meta_states_stack; // Used to store the metastates

    std::vector<std::shared_ptr<rclcpp::Client<ros2dss::InfoFiring>>> ml_clients_firing_info;
    std::vector<std::shared_ptr<rclcpp::Client<ros2dss::FiringSyncTransitionSrv>>> ml_client_firing_service;

    std::chrono::steady_clock::time_point m_start;
    std::vector<dss::ModuleStats> ml_module_stats; // Statistics of every module
};


#endif //MASTERNODE_H
