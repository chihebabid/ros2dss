/*
 * ros2dss_checker: checks the LTL\X properties of a file on the DSS built by the ros2dss nodes.
 *  1. it learns the places and transitions of every module from dss/info (published by the nodes);
 *  2. every property is sent to the node of the first module having all its atomic propositions (as DSS-Checker
 *     does), through its service dss/module_<id>/check_property (offered once the DSS is finalised). The modules check
 *     their properties in parallel;
 *  3. it prints the verdict and the verification time of every property;
 *  4. with --quit, it then sends the command QUIT to the nodes. Without a file, it only sends QUIT (with --quit).
 */
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include "rclcpp/rclcpp.hpp"
#include "ros2dss_project/msg/command.hpp"
#include "ros2dss_project/msg/module_info.hpp"
#include "ros2dss_project/srv/check_property.hpp"
#include "ParseFormulaFile.h"
#include "Propositions.h"

using namespace std::chrono_literals;
using CheckProperty = ros2dss_project::srv::CheckProperty;
using Command = ros2dss_project::msg::Command;
using ModuleInfo = ros2dss_project::msg::ModuleInfo;

namespace {
    void usage(const char *program) {
        std::cout << "Usage: " << program << " [<ltl file>] [--fairness] [--quit] [--timeout <s>]\n"
                  << "  <ltl file>     LTL\\X properties to check, one formula per line (# starts a comment)\n"
                  << "  --fairness     model checking under fairness of the synchronisations\n"
                  << "  --quit         send the command QUIT to the ros2dss nodes at the end\n"
                  << "  --timeout <s>  how long to wait for the nodes (DSS built and finalised), default 600 s\n";
    }

    // A property of the file and its result
    struct Property {
        std::string formula;
        int module {-1};          // Node it is sent to, -1 if none
        std::string verdict;      // VERIFIED, VIOLATED, ERROR, SKIPPED
        std::string reason;
        uint32_t buchi_states {};
        double time {};
        rclcpp::Client<CheckProperty>::SharedFuture future;
    };

    class PropertyChecker : public rclcpp::Node {
    public:
        PropertyChecker() : Node("dss_checker") {
            // Same QoS as the publishers of the nodes: the information is kept for the late subscribers
            rclcpp::QoS qos(rclcpp::KeepLast(64));
            qos.reliable();
            qos.durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
            m_info_sub = create_subscription<ModuleInfo>("dss/info", qos, [this](const ModuleInfo &info) {
                if (info.modules == 0 || info.id >= info.modules) return;
                if (m_names.size() != info.modules) m_names.resize(info.modules);
                m_names[info.id] = dss::ModuleNames {info.places, info.transitions};
                m_received.insert(info.id);
            });
            rclcpp::QoS command_qos(rclcpp::KeepLast(1));
            command_qos.reliable();
            command_qos.durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
            m_command_pub = create_publisher<Command>("dss/command", command_qos);
        }

        // True once the information of all the modules has been received
        [[nodiscard]] bool allInfoReceived() const { return !m_names.empty() && m_received.size() == m_names.size(); }
        [[nodiscard]] const std::vector<dss::ModuleNames> &names() const { return m_names; }

        rclcpp::Client<CheckProperty>::SharedPtr client(const uint32_t module) {
            auto &client {m_clients[module]};
            // All the requests are sent at once: the responses are all kept (the default depth is 10)
            if (!client) {
                client = create_client<CheckProperty>("dss/module_" + std::to_string(module) + "/check_property",
                                                      rclcpp::ServicesQoS().keep_all());
            }
            return client;
        }

        /*
         * Send QUIT to the nodes. Every node listens to dss/command once its DSS is ready (the master node from then
         * on only): the command is sent once the modules nodes are subscribed (or after the timeout)
         */
        void quit(rclcpp::Executor &executor, const size_t modules, const std::chrono::steady_clock::time_point deadline) {
            while (rclcpp::ok() && m_command_pub->get_subscription_count() < std::max<size_t>(modules, 1)
                   && std::chrono::steady_clock::now() < deadline) {
                executor.spin_some(50ms);
            }
            Command command;
            command.cmd = "QUIT";
            m_command_pub->publish(command);
            m_command_pub->wait_for_all_acked(5s);
        }

    private:
        rclcpp::Subscription<ModuleInfo>::SharedPtr m_info_sub;
        rclcpp::Publisher<Command>::SharedPtr m_command_pub;
        std::vector<dss::ModuleNames> m_names;
        std::set<uint32_t> m_received;
        std::map<uint32_t, rclcpp::Client<CheckProperty>::SharedPtr> m_clients;
    };

    void printReport(const std::vector<Property> &properties, const bool fairness, const double wall) {
        const std::string rule(72, '=');
        std::ostringstream out;
        out << "\n" << rule << "\n LTL\\X model checking (" << (fairness ? "with" : "without") << " fairness)\n"
            << rule << "\n";
        size_t verified {}, violated {}, skipped {}, errors {};
        double total {};
        for (size_t i {}; i < properties.size(); ++i) {
            const auto &p {properties[i]};
            out << "\nProperty #" << i << "\n";
            out << "  Formula           : " << p.formula << "\n";
            if (p.module >= 0) out << "  Module            : " << p.module << "\n";
            if (p.buchi_states) out << "  Buchi automaton   : " << p.buchi_states << " states (negation of the formula)\n";
            out << "  Result            : " << p.verdict << "\n";
            if (!p.reason.empty()) out << "  Reason            : " << p.reason << "\n";
            if (p.verdict == "SKIPPED") out << "  Hint              : names starting with F, G or X must be double-quoted\n";
            if (p.verdict == "VERIFIED" || p.verdict == "VIOLATED") out << "  Verification time : " << p.time << " s\n";
            if (p.verdict == "VERIFIED") ++verified;
            else if (p.verdict == "VIOLATED") ++violated;
            else if (p.verdict == "SKIPPED") ++skipped;
            else ++errors;
            total += p.time;
        }
        out << "\n" << rule << "\n";
        out << "Summary           : " << properties.size() << " properties, " << verified << " verified, " << violated
            << " violated, " << skipped << " skipped";
        if (errors) out << ", " << errors << " errors";
        out << "\nVerification time : " << total << " s (total, the modules check their properties in parallel)\n";
        out << "Wall time         : " << wall << " s (from the first request to the last verdict)\n";
        out << rule << "\n";
        std::cout << out.str() << std::flush;
    }
}

int main(int argc, char *argv[]) {
    std::string file;
    bool fairness {false}, quit {false};
    double timeout {600};
    for (int i {1}; i < argc && std::string(argv[i]) != "--ros-args"; ++i) {
        const std::string arg {argv[i]};
        if (arg == "--fairness") fairness = true;
        else if (arg == "--no-fairness") fairness = false;
        else if (arg == "--quit") quit = true;
        else if (arg == "--timeout" && i + 1 < argc) timeout = std::stod(argv[++i]);
        else if (arg == "-h" || arg == "--help") {
            usage(argv[0]);
            return 0;
        } else if (file.empty() && arg[0] != '-') file = arg;
        else {
            std::cerr << "Unknown option: " << arg << "\n";
            usage(argv[0]);
            return -1;
        }
    }
    if (file.empty() && !quit) {
        usage(argv[0]);
        return -1;
    }
    if (!file.empty() && !std::filesystem::exists(file)) {
        std::cerr << "Error: formula file " << file << " not found\n";
        return -1;
    }

    // The properties are parsed first: a syntax error does not need the nodes
    std::vector<dss::Formula> formulas;
    if (!file.empty()) {
        dss::ParseFormulaFile parse {file};
        dss::Formula formula;
        while (parse.getNext(formula)) formulas.push_back(formula);
    }

    rclcpp::init(argc, argv);
    int status {0};
    {
        auto node {std::make_shared<PropertyChecker>()};
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        const auto deadline {std::chrono::steady_clock::now()
                             + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(timeout))};
        const auto timed_out {[&deadline] { return std::chrono::steady_clock::now() > deadline; }};

        if (!formulas.empty()) {
            // 1. Places and transitions of every module
            while (rclcpp::ok() && !node->allInfoReceived() && !timed_out()) executor.spin_some(50ms);
            if (!node->allInfoReceived()) {
                RCLCPP_ERROR(node->get_logger(), "No information from the ros2dss nodes (dss/info)");
                status = -1;
            } else {
                // 2. Module of every property, then the requests (all sent at once: the modules work in parallel)
                std::vector<Property> properties(formulas.size());
                std::set<uint32_t> modules;
                for (size_t i {}; i < formulas.size(); ++i) {
                    auto &p {properties[i]};
                    p.formula = formulas[i].text;
                    if (!formulas[i].error.empty()) {
                        p.verdict = "ERROR";
                        p.reason = formulas[i].error;
                        continue;
                    }
                    const auto resolved {dss::resolvePropositions(formulas[i].propositions, node->names())};
                    if (!resolved) {
                        p.verdict = "SKIPPED";
                        p.reason = "no module has all the transitions and places of the formula";
                        continue;
                    }
                    p.module = static_cast<int>(resolved->module);
                    modules.insert(resolved->module);
                }
                // The services are offered once the nodes have finalised their state space
                for (const auto module: modules) {
                    while (rclcpp::ok() && !node->client(module)->wait_for_service(100ms) && !timed_out()) {
                    }
                }
                const auto start {std::chrono::steady_clock::now()};
                for (auto &p: properties) {
                    if (p.module < 0) continue;
                    auto request {std::make_shared<CheckProperty::Request>()};
                    request->formula = p.formula;
                    request->fairness = fairness;
                    p.future = node->client(static_cast<uint32_t>(p.module))->async_send_request(request).future.share();
                }
                // 3. Verdicts
                for (auto &p: properties) {
                    if (p.module < 0) continue;
                    while (rclcpp::ok() && p.future.wait_for(0s) != std::future_status::ready && !timed_out()) {
                        executor.spin_some(10ms);
                    }
                    if (p.future.wait_for(0s) != std::future_status::ready) {
                        p.verdict = "ERROR";
                        p.reason = "no answer from module " + std::to_string(p.module);
                        status = -1;
                        continue;
                    }
                    const auto response {p.future.get()};
                    p.verdict = response->verdict;
                    p.reason = response->reason;
                    p.buchi_states = response->buchi_states;
                    p.time = response->time;
                }
                const double wall {std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()};
                printReport(properties, fairness, wall);
            }
        }
        // 4. The nodes stop, once ready (the number of modules is given by dss/info)
        if (quit) {
            while (rclcpp::ok() && !node->allInfoReceived() && !timed_out()) executor.spin_some(50ms);
            node->quit(executor, node->names().size(), deadline);
            std::cout << "Command QUIT sent to the ros2dss nodes" << std::endl;
        }
    }
    rclcpp::shutdown();
    return status;
}
