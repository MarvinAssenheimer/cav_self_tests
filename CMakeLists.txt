cmake_minimum_required(VERSION 3.16)
project(cav_self_test_sandbox)

find_package(ament_cmake REQUIRED)
find_package(autoware_self_test_types REQUIRED)
find_package(autoware_self_test_infrastructure REQUIRED)
find_package(autoware_perception_msgs REQUIRED)
find_package(autoware_planning_msgs REQUIRED)

# C++ Library for the self-test component
add_library(cav_self_test_component SHARED
    src/tester_component.cpp
)

target_compile_features(cav_self_test_component PUBLIC cxx_std_17)

target_include_directories(cav_self_test_component PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# Install library
install(
    TARGETS cav_self_test_component
    EXPORT export_cav_self_test_component
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)

install(
    DIRECTORY include/
    DESTINATION include
)

ament_target_dependencies(cav_self_test_component
    autoware_self_test_types
    autoware_self_test_infrastructure
    autoware_planning_msgs
    autoware_perception_msgs
)

ament_export_targets(export_cav_self_test_component HAS_LIBRARY_TARGET)
ament_export_include_directories(include)

ament_package()
