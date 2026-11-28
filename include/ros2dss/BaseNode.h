//
// Created by chiheb on 04/02/25.
//

#ifndef BASENODE_H
#define BASENODE_H

#include "gmisc.h"

/*
 * A node building the state space of its module (its local graph of metastates), in cooperation with the nodes of the
 * other modules. Once the DSS is built, every node:
 *  1. publishes on dss/info what the other modules need to know about its metastates (the SCCs whose local graph has
 *     a cycle of local transitions) and the names of its places and transitions (used to dispatch the properties);
 *  2. once it knows those of all the other modules, finalises its state space (finalize()): reduction by
 *     bisimulation, SCCs where it may wait forever because another module loops;
 *  3. offers the service dss/module_<id>/check_property: it checks LTL\X properties of its module (see
 *     ros2dss_checker), until it receives the command QUIT on dss/command.
 */
class BaseNode : public rclcpp::Node {
public:
    BaseNode(dss::PetriNet *petri, const string &);
    virtual void run() = 0;
    auto shouldShutdown() const -> bool;
    auto requestShutdown() -> void;
    // True once the node only serves the properties to check: it waits for requests (see main())
    auto isIdle() const -> bool { return m_idle; }
    // True if run() has nothing to do until a message, a request or a response is received: the main loop then waits
    // for one (see main()) instead of polling
    virtual auto waitsForEvents() const -> bool { return m_idle; }

    // Name of the service checking the properties of a module
    static auto checkServiceName(uint32_t module) -> std::string {
        return "dss/module_" + std::to_string(module) + "/check_property";
    }

protected:
    // Publish the information about the module and its metastates on dss/info
    auto publishInfo() -> void;
    // True once the information of all the other modules has been received
    auto allInfoReceived() const -> bool;
    // Finalise the state space of the module, then offer the service checking the properties (see above)
    auto finalize() -> void;
    // The command QUIT has been received: the node stops
    auto quit() -> void;
    // Statistics of the module, serialised to be sent to the master node
    auto statsToString() const -> std::string;
    static auto statsFromString(const std::string &) -> dss::ModuleStats;
    // Write the graph of the module (its metastates, their SCCs, markings, local and sync arcs) in a dot file, as
    // DSS-Checker does with --dot-output; returns false if the file cannot be written
    auto writeDot(const std::string &filename) const -> bool;

    dss::PetriNet *m_petri;
    std::unique_ptr<dss::ModuleSS> m_module_ss;
    dss::MetaState *m_current_meta_state {};
    bool m_should_shutdown {false};
    bool m_finalized {false};
    bool m_idle {false};
    dss::ModuleStats m_stats;                  // Computed by finalize()

private:
    auto infoReceiver(const ros2dss::ModuleInfo &info) -> void;
    auto checkProperty(std::shared_ptr<ros2dss::CheckProperty::Request> request,
                       std::shared_ptr<ros2dss::CheckProperty::Response> response) -> void;

    rclcpp::Publisher<ros2dss::ModuleInfo>::SharedPtr m_info_pub;
    rclcpp::Subscription<ros2dss::ModuleInfo>::SharedPtr m_info_sub;
    std::vector<std::unordered_set<uint32_t>> m_cyclic_sccs; // Per module: its SCCs whose local graph has a local cycle (ids)
    rclcpp::Service<ros2dss::CheckProperty>::SharedPtr m_check_service; // Created by finalize()
    std::vector<bool> m_info_received;
};


#endif //BASENODE_H
