//
// Created by chiheb on 16/12/24.
//

#ifndef GMISC_H
#define GMISC_H

#define ENABLE_LOGGING 0  // 0: disable loggin, 1: enable

#if ENABLE_LOGGING
#define LOG_INFO RCLCPP_INFO
#define LOG_ERROR RCLCPP_ERROR
#else
#define LOG_INFO(...)
#define LOG_ERROR(...)
#endif


#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "ros2dss_project/msg/command.hpp"
#include "ros2dss_project/msg/response.hpp"
#include "ros2dss_project/srv/sync_transition.hpp"
#include "ros2dss_project/msg/firing.hpp"
#include "ros2dss_project/srv/firing_sync_transition_srv.hpp"
#include "ros2dss_project/srv/firing_info.hpp"
#include "ros2dss_project/msg/meta_state_info.hpp"
#include "ros2dss_project/msg/module_info.hpp"

namespace ros2dss {
    using SyncTransition=ros2dss_project::srv::SyncTransition;
    using FiringSyncTransitionSrv=ros2dss_project::srv::FiringSyncTransitionSrv;
    using Command=ros2dss_project::msg::Command;
    using Response=ros2dss_project::msg::Response;
    using Firing=ros2dss_project::msg::Firing;
    using InfoFiring=ros2dss_project::srv::FiringInfo;
    using MetaStateInfo=ros2dss_project::msg::MetaStateInfo;
    using ModuleInfo=ros2dss_project::msg::ModuleInfo;
}


#include "misc.h"
#include "ModelChecker.h"
#include "FiringSyncTransitionService.h"
#include "SyncTransitionService.h"

#include "AckManage.h"
#include "BaseNode.h"
#include "MasterNode.h"
#include "SlaveNode.h"




inline bool _enabled_reduction {false};
inline std::string _formula_file;   // LTL properties to check once the DSS is built (empty: none)
inline bool _fairness {false};      // Model checking under fairness
inline std::string _dot_file;       // Dot file the graph of the module is written to once finalised (empty: none)
inline std::mutex _mutex;
inline std::unique_ptr<dss::MarkingArray> _ptr_modules {};
inline std::unique_ptr<dss::ArrayModel<std::string>> _ptr_metastate_name;
inline std::string _current_meta_state_name;
inline std::atomic<uint32_t> _received_sync_count {};



#endif //MISC_H
