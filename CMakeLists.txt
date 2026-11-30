cmake_minimum_required(VERSION 3.8)
project(ros2dss_project)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)


find_package(rosidl_default_generators REQUIRED)

set(msg_files "msg/Command.msg" "srv/SyncTransition.srv" "msg/Firing.msg" "msg/Response.msg" "srv/FiringSyncTransitionSrv.srv"
            "srv/FiringInfo.srv" "msg/ModuleInfo.msg" "srv/CheckProperty.srv")

rosidl_generate_interfaces(${PROJECT_NAME}
        ${msg_files}
)

ament_export_dependencies(rosidl_default_runtime)
rosidl_get_typesupport_target(cpp_typesupport_target  ${PROJECT_NAME} rosidl_typesupport_cpp)

set(dependencies
        rclcpp std_msgs
)



# Inclure les fichiers sources du sous-dossier
file(GLOB_RECURSE SOURCES
        dss/*.cpp
)

# LTL\X model checking requires Spot (https://spot.lre.epita.fr); without it, ros2dss only builds the DSS
find_library(SPOT_LIBRARY spot)
find_library(BDDX_LIBRARY bddx)
find_path(SPOT_INCLUDE_DIR spot/twa/twa.hh)
if(SPOT_LIBRARY AND BDDX_LIBRARY AND SPOT_INCLUDE_DIR)
  message(STATUS "Spot found: ${SPOT_LIBRARY}, LTL model checking enabled")
  file(GLOB MC_SOURCES mc/*.cpp)
  set(WITH_SPOT TRUE)
else()
  message(WARNING "Spot not found: LTL model checking disabled")
  set(MC_SOURCES mc/ModelChecker.cpp mc/Propositions.cpp)
  set(WITH_SPOT FALSE)
endif()

# State space and model checking, shared by the nodes (ros2dss) and the property checker (ros2dss_checker)
add_library(ros2dss_core STATIC ${SOURCES} ${MC_SOURCES})
target_include_directories(ros2dss_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include/ros2dss
        ${CMAKE_CURRENT_SOURCE_DIR}/dss ${CMAKE_CURRENT_SOURCE_DIR}/mc)
if(WITH_SPOT)
  target_compile_definitions(ros2dss_core PUBLIC DSS_WITH_SPOT)
  target_include_directories(ros2dss_core PUBLIC ${SPOT_INCLUDE_DIR})
  target_link_libraries(ros2dss_core ${SPOT_LIBRARY} ${BDDX_LIBRARY})
endif()
ament_target_dependencies(ros2dss_core ${dependencies})

# A node per module: builds the DSS, then checks the properties it is asked for (until QUIT)
add_executable(ros2dss src/main.cpp src/SyncTransitionService.cpp
        src/FiringSyncTransitionService.cpp src/AckManage.cpp src/BaseNode.cpp src/MasterNode.cpp src/SlaveNode.cpp)
target_link_libraries(ros2dss ros2dss_core "${cpp_typesupport_target}")
ament_target_dependencies(ros2dss ${dependencies})
set(executables ros2dss)

# Sends the properties of a file to the nodes of their modules (requires Spot to read the formulas)
if(WITH_SPOT)
  add_executable(ros2dss_checker src/checker_main.cpp)
  target_link_libraries(ros2dss_checker ros2dss_core "${cpp_typesupport_target}")
  ament_target_dependencies(ros2dss_checker ${dependencies})
  list(APPEND executables ros2dss_checker)
endif()

# jemalloc replaces the malloc of glibc: the construction allocates and frees many small objects (markings, successor
# arrays, metastates destroyed by the periodic reduction), which fragments the heap of glibc and makes it slow
find_library(JEMALLOC_LIBRARY jemalloc)
if(JEMALLOC_LIBRARY)
  message(STATUS "jemalloc found: ${JEMALLOC_LIBRARY}")
  foreach(executable ${executables})
    target_link_libraries(${executable} ${JEMALLOC_LIBRARY})
  endforeach()
else()
  message(WARNING "jemalloc not found: the malloc of glibc is used (slower construction)")
endif()

install(TARGETS
        ${executables}
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Installer les fichiers de données
install(DIRECTORY models/
        DESTINATION share/${PROJECT_NAME}/models
)

install(PROGRAMS scripts/pn_tools.py
        DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch/
        DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
