//
// Created by chiheb on 04/02/25.
//

#ifndef BASENODE_H
#define BASENODE_H

#include "gmisc.h"

/*
 * A node building the state space of its module (its local graph of metastates), in cooperation with the nodes of the
 * other modules. Once the DSS is built, every node:
 *  1. publishes on dss/info what the other modules need to know about its metastates (terminal SCCs, cycles of local
 *     transitions) and the names of its places and transitions;
 *  2. once it knows those of all the other modules, finalises its state space (finalize()): sync-closure of its SCCs,
 *     reduction by bisimulation, SCCs where it may wait forever because another module loops;
 *  3. checks the LTL\X properties of the formula file that concern its module.
 */
class BaseNode : public rclcpp::Node {
public:
    BaseNode(dss::PetriNet *petri, const string &);
    virtual void run() = 0;
    auto shouldShutdown() const -> bool;
    auto requestShutdown() -> void;

protected:
    // Publish the information about the module and its metastates on dss/info
    auto publishInfo() -> void;
    // True once the information of all the other modules has been received
    auto allInfoReceived() const -> bool;
    // Finalise the state space of the module, then check the properties (see above)
    auto finalize() -> void;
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
    dss::ModuleStats m_stats;                  // Computed by finalize()
    std::vector<dss::PropertyResult> m_results; // Computed by finalize()

private:
    auto infoReceiver(const ros2dss::ModuleInfo &info) -> void;

    rclcpp::Publisher<ros2dss::ModuleInfo>::SharedPtr m_info_pub;
    rclcpp::Subscription<ros2dss::ModuleInfo>::SharedPtr m_info_sub;
    std::vector<dss::RemoteModuleInfo> m_remote_info; // Metastates of the other modules
    std::vector<dss::ModuleNames> m_names;            // Places and transitions of every module
    std::vector<bool> m_info_received;
};


#endif //BASENODE_H
