//
// Created by chiheb on 12/12/24.
//
#include <chrono>
#include "gmisc.h"
#ifdef DSS_EVENTS_EXECUTOR
#include "rclcpp/experimental/executors/events_executor/events_executor.hpp"
#endif

using namespace std::chrono_literals;

namespace {
    void usage(const char *program) {
        std::cout << "Usage: " << program << " <filename> [-r] [--dot-output]\n"
                  << "  -r, --reduction   reduce the metastates by bisimulation\n"
                  << "  --dot-output      save the graph of the module in <filename>.dot (Graphviz)\n"
                  << "Once the DSS is built, the node checks the LTL\\X properties of its module it is asked for\n"
                  << "(service dss/module_<id>/check_property, see ros2dss_checker), until the command QUIT.\n";
    }
}

int main(int argc, char *argv[]) {
    if (argc < 2) {
        usage(argv[0]);
        return -1;
    }
    // Options of ros2dss, before the ROS arguments
    for (int i {2}; i < argc && std::string(argv[i]) != "--ros-args"; ++i) {
        const std::string arg {argv[i]};
        if (arg == "-r" || arg == "--reduction") _enabled_reduction = true;
        else if (arg == "--no-reduction") _enabled_reduction = false;
        else if (arg == "--dot-output") _dot_file = std::string(argv[1]) + ".dot";
        else {
            std::cerr << "Unknown option: " << arg << "\n";
            usage(argv[0]);
            return -1;
        }
    }

    dss::BuildPetri build;
    build.setFileName(argv[1]);
    std::unique_ptr<dss::PetriNet> petri {build.getPetriNet()};
    if (!petri) return -1;

    rclcpp::init(argc, argv);

    {
        /*
         * The executor is only spun by this thread (a multi-threaded executor would only add the cost of its locks).
         * Built with -DDSS_EVENTS_EXECUTOR, the events executor of rclcpp is used instead: it reacts to the events of
         * the middleware instead of rebuilding a wait set at every spin (about 25% faster construction), but it is
         * still experimental in Jazzy
         */
#ifdef DSS_EVENTS_EXECUTOR
        std::shared_ptr<rclcpp::Executor> executor {std::make_shared<rclcpp::experimental::executors::EventsExecutor>()};
#else
        std::shared_ptr<rclcpp::Executor> executor {std::make_shared<rclcpp::executors::SingleThreadedExecutor>()};
#endif
        // Registration of the fusion sets by the master node. The node is kept alive until the end, only removed from
        // the executor: destroying it right after the last request would destroy the writer of its last responses
        // before they are delivered (the slave would wait for them forever)
        auto syncNode {std::make_shared<SyncTransitionService>(petri.get())};
        {
            executor->add_node(syncNode);
            while (rclcpp::ok() and !syncNode->shouldShutdown()) {
                try {
                    executor->spin_once(10ms); // Returns as soon as a request or a response is handled
                } catch (const rclcpp::exceptions::RCLError &e) {
                    RCLCPP_ERROR(rclcpp::get_logger("Main"), "Error in spin: %s", e.what());
                }
            }
            executor->remove_node(syncNode);
        }

        std::shared_ptr<BaseNode> base_node {};
        std::shared_ptr<FiringSyncTransitionService> fireSyncTransitionNodeService {};
        if (petri->getPetriID() == 0) {
            base_node = std::make_shared<MasterNode>(petri.get(), executor);
        } else {
            fireSyncTransitionNodeService = std::make_shared<FiringSyncTransitionService>(petri.get());
            executor->add_node(fireSyncTransitionNodeService);
            base_node = std::make_shared<SlaveNode>(petri.get(), fireSyncTransitionNodeService);
        }
        executor->add_node(base_node);
        // Main loop: building of the DSS and finalisation, then checking of the properties until QUIT. While the node
        // waits for the other nodes, it blocks until an event (bounded: the master node also waits for subscriptions)
        while (rclcpp::ok() and !base_node->shouldShutdown()) {
            base_node->run();
            if (base_node->waitsForEvents()) executor->spin_once(base_node->isIdle() ? 100ms : 10ms);
            else executor->spin_all(1s); // Returns as soon as there is no more work (1 s is only an upper bound)
        }
        executor->remove_node(base_node);
        if (fireSyncTransitionNodeService) executor->remove_node(fireSyncTransitionNodeService);
    }
    rclcpp::shutdown();
    return 0;
}
