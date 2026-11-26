//
// Created by chiheb on 12/12/24.
//
#include <chrono>
#include <filesystem>
#include "gmisc.h"

using namespace std::chrono_literals;

namespace {
    void usage(const char *program) {
        std::cout << "Usage: " << program << " <filename> [-r] [--mc <ltl file>] [--fairness] [--dot-output]\n"
                  << "  -r, --reduction   reduce the metastates by bisimulation\n"
                  << "  --mc <file>       LTL\\X properties to check (one formula per line)\n"
                  << "  --fairness        model checking under fairness of the synchronisations\n"
                  << "  --dot-output      save the graph of the module in <filename>.dot (Graphviz)\n";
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
        else if (arg == "--fairness") _fairness = true;
        else if (arg == "--no-fairness") _fairness = false;
        else if (arg == "--mc" && i + 1 < argc) _formula_file = argv[++i];
        else if (arg == "--dot-output") _dot_file = std::string(argv[1]) + ".dot";
        else {
            std::cerr << "Unknown option: " << arg << "\n";
            usage(argv[0]);
            return -1;
        }
    }
    if (!_formula_file.empty() && !std::filesystem::exists(_formula_file)) {
        std::cerr << "Error: formula file " << _formula_file << " not found\n";
        return -1;
    }

    dss::BuildPetri build;
    build.setFileName(argv[1]);
    std::unique_ptr<dss::PetriNet> petri {build.getPetriNet()};
    if (!petri) return -1;

    rclcpp::init(argc, argv);

    {
        rclcpp::WallRate loop_rate(100ms);
        auto executor {std::make_shared<rclcpp::executors::MultiThreadedExecutor>()};
        {
            // Registration of the fusion sets by the master node
            auto syncNode {std::make_shared<SyncTransitionService>(petri.get())};
            executor->add_node(syncNode);
            while (rclcpp::ok() and !syncNode->shouldShutdown()) {
                try {
                    executor->spin_all(0ns);
                } catch (const rclcpp::exceptions::RCLError &e) {
                    RCLCPP_ERROR(rclcpp::get_logger("Main"), "Error in spin: %s", e.what());
                }
                loop_rate.sleep();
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
        // Main loop: building of the DSS, then finalisation and model checking
        while (rclcpp::ok() and !base_node->shouldShutdown()) {
            base_node->run();
            executor->spin_all(0ms);
        }
        executor->remove_node(base_node);
        if (fireSyncTransitionNodeService) executor->remove_node(fireSyncTransitionNodeService);
    }
    rclcpp::shutdown();
    return 0;
}
