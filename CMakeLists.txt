cmake_minimum_required(VERSION 3.10)
project(drone_interceptor)

set(CMAKE_BUILD_TYPE Release)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
#   add_compile_options(-Wall -Wextra -Wpedantic)
# endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(
    ${EIGEN3_INCLUDE_DIR}
)

# =============================================================================
# Main ROS2 Node
# =============================================================================

# The interceptor node: the observer stack (leso_guidance.h) + the controller
# (advanced_hybrid_controller.h). No acados / codegen step - links only libm.
add_executable(interceptor_node
    src/interceptor_node.cpp
)

ament_target_dependencies(interceptor_node
    rclcpp
    geometry_msgs
    nav_msgs
    vision_msgs
    quadrotor_msgs
    sensor_msgs
    std_msgs
    mavros_msgs
)

target_link_libraries(interceptor_node
    m
)

install(TARGETS
  interceptor_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

# Install parameter files
install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}/
)

# =============================================================================
# Regression tests for the header-only math used by the node
# (plain main() binaries; run via ctest / colcon test)
# =============================================================================
if(BUILD_TESTING)
    enable_testing()
    add_executable(guidance_limits_test test/guidance_limits_test.cpp)
    target_link_libraries(guidance_limits_test m)
    add_test(NAME guidance_limits_test COMMAND guidance_limits_test)

    add_executable(controller_thrust_test test/controller_thrust_test.cpp)
    target_link_libraries(controller_thrust_test m)
    add_test(NAME controller_thrust_test COMMAND controller_thrust_test)

    add_executable(controller_launch_hold_test test/controller_launch_hold_test.cpp)
    target_link_libraries(controller_launch_hold_test m)
    add_test(NAME controller_launch_hold_test COMMAND controller_launch_hold_test)

    # The latch release of the held launch: the boost ends when the accelerometer shows the craft
    # accelerating along its axis (on the latch that reading is g cos(tilt), whatever the thrust).
    add_executable(controller_launch_release_test test/controller_launch_release_test.cpp)
    target_link_libraries(controller_launch_release_test m)
    add_test(NAME controller_launch_release_test COMMAND controller_launch_release_test)

    add_executable(controller_gimbal_window_test test/controller_gimbal_window_test.cpp)
    target_link_libraries(controller_gimbal_window_test m)
    add_test(NAME controller_gimbal_window_test COMMAND controller_gimbal_window_test)

    # The axial push along the three-dimensional sight line (AdvancedHybridController::set_axial_along_los).
    add_executable(controller_axial_along_los_test test/controller_axial_along_los_test.cpp)
    target_link_libraries(controller_axial_along_los_test m)
    add_test(NAME controller_axial_along_los_test COMMAND controller_axial_along_los_test)

    # The thrust-axis drag feed-forward (AdvancedHybridController::set_axis_drag_coeff).
    add_executable(controller_axis_drag_test test/controller_axis_drag_test.cpp)
    target_link_libraries(controller_axis_drag_test m)
    add_test(NAME controller_axis_drag_test COMMAND controller_axis_drag_test)

    add_executable(controller_arrival_axial_cap_test test/controller_arrival_axial_cap_test.cpp)
    target_link_libraries(controller_arrival_axial_cap_test m)
    add_test(NAME controller_arrival_axial_cap_test COMMAND controller_arrival_axial_cap_test)

    add_executable(controller_leso_el_term_test test/controller_leso_el_term_test.cpp)
    target_link_libraries(controller_leso_el_term_test m)
    add_test(NAME controller_leso_el_term_test COMMAND controller_leso_el_term_test)

    # The elevation command's along-LOS part (LesoInput::el_along_los, leso.el_along_los).
    add_executable(controller_leso_along_los_test test/controller_leso_along_los_test.cpp)
    target_link_libraries(controller_leso_along_los_test m)
    add_test(NAME controller_leso_along_los_test COMMAND controller_leso_along_los_test)

    # The scale-free relative vector and speed laws (LesoInput::range_valid).
    add_executable(controller_scale_free_test test/controller_scale_free_test.cpp)
    target_link_libraries(controller_scale_free_test m)
    add_test(NAME controller_scale_free_test COMMAND controller_scale_free_test)

    # A standing start's climb bound (AdvancedHybridController::set_standing_start_climb_margin).
    add_executable(controller_standing_start_climb_test test/controller_standing_start_climb_test.cpp)
    target_link_libraries(controller_standing_start_climb_test m)
    add_test(NAME controller_standing_start_climb_test COMMAND controller_standing_start_climb_test)

    # A ground launch's settings for the observer's launch quarantine (the climb bound and its
    # acceleration cap, the lateral reference's slew cap and continuity, the quarantine law's
    # LOS-rate EMA, the heading's roll compensation and budget).
    add_executable(controller_launch_quarantine_test test/controller_launch_quarantine_test.cpp)
    target_link_libraries(controller_launch_quarantine_test m)
    add_test(NAME controller_launch_quarantine_test COMMAND controller_launch_quarantine_test)

    # Pins the observer stack bit-for-bit against its table (test/rail_exit_golden.h, re-recorded on
    # 2026-12-21 for the width-free stack and the azimuth clamp's order, unchanged by the reduction to
    # the single guidance) and the from-rest law's branches.
    add_executable(controller_rail_exit_test test/controller_rail_exit_test.cpp)
    target_link_libraries(controller_rail_exit_test m)
    add_test(NAME controller_rail_exit_test COMMAND controller_rail_exit_test)

    # The node's parameter wiring against the profile (static check, no ROS needed)
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_FOUND)
        add_test(NAME leso_params_consistency_test
                 COMMAND ${Python3_EXECUTABLE} -B -m unittest leso_params_consistency_test
                 WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/test)
        # The node itself starts on the profile and prints its [LESO-CFG] record: what the
        # controller's unit tests cannot see (the running node's parameter reads and log calls)
        add_test(NAME interceptor_node_startup_test
                 COMMAND ${Python3_EXECUTABLE} -B interceptor_node_startup_test.py
                         $<TARGET_FILE:interceptor_node>
                         ${CMAKE_CURRENT_SOURCE_DIR}/config/interceptor_params.yaml
                 WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/test)
    endif()

    add_executable(camera_pose_history_test test/camera_pose_history_test.cpp)
    add_test(NAME camera_pose_history_test COMMAND camera_pose_history_test)

    add_executable(attitude_increment_inserter_test test/attitude_increment_inserter_test.cpp)
    add_test(NAME attitude_increment_inserter_test COMMAND attitude_increment_inserter_test)

    add_executable(leso_guidance_test test/leso_guidance_test.cpp)
    target_link_libraries(leso_guidance_test m)
    add_test(NAME leso_guidance_test COMMAND leso_guidance_test)

    add_executable(leso_eta_slope_test test/leso_eta_slope_test.cpp)
    target_link_libraries(leso_eta_slope_test m)
    add_test(NAME leso_eta_slope_test COMMAND leso_eta_slope_test)

    add_executable(leso_eta_gate_test test/leso_eta_gate_test.cpp)
    target_link_libraries(leso_eta_gate_test m)
    add_test(NAME leso_eta_gate_test COMMAND leso_eta_gate_test)

    # Bit identity of the whole guidance chain in closed loop (observer stack, controller and the
    # node's glue between them, restated in the test) against the tables recorded from commit
    # 2f012bd, the source before the node was reduced to the leso backend
    # (test/guidance_chain_golden.h): five engagements, every value hashed.
    add_executable(guidance_chain_test test/guidance_chain_test.cpp)
    target_link_libraries(guidance_chain_test m)
    add_test(NAME guidance_chain_test COMMAND guidance_chain_test)

    # The camera-azimuth hold from the observer's activation on (controller.yaw_hold_rate_max /
    # yaw_hold_twist_frac / lateral_rate_max) and cameraAzimuthRate, the arithmetic it shares with
    # the launch quarantine's roll compensation.
    add_executable(controller_camera_hold_test test/controller_camera_hold_test.cpp)
    target_link_libraries(controller_camera_hold_test m)
    add_test(NAME controller_camera_hold_test COMMAND controller_camera_hold_test)

    # The MISSION gimbal pitch law (src/gimbal_command.h): the joint angle, its signs, the
    # first-order closed loop in a plant, the two feed-forwards as central differences, the row
    # offset, the invalid cases, the clamp and the reference (gimbal_command_test.cpp).
    add_executable(gimbal_command_test test/gimbal_command_test.cpp)
    target_link_libraries(gimbal_command_test m)
    add_test(NAME gimbal_command_test COMMAND gimbal_command_test)

    # The hold's closed-loop bench on the golden test's Engagement: the inertness of the bench's
    # additions against guidance_chain_golden::kLatch, and the law-on golden
    # (test/attitude_decoupling_golden.h). Built with the package's Release flags like
    # guidance_chain_test - the hashes depend on them. --bench / --calib / --sens / --trace are
    # not run by ctest.
    add_executable(attitude_decoupling_bench test/attitude_decoupling_bench.cpp)
    target_link_libraries(attitude_decoupling_bench m)
    add_test(NAME attitude_decoupling_bench COMMAND attitude_decoupling_bench)

    # The spec's own law as a reference (test/so3_spec_reference.h) against the flying tail on the
    # spec's Test 2, and the flying tail restated and pinned bit for bit on compute_control.
    add_executable(so3_spec_reference_test test/so3_spec_reference_test.cpp)
    target_link_libraries(so3_spec_reference_test m)
    add_test(NAME so3_spec_reference_test COMMAND so3_spec_reference_test)

    # The node's de-rotation path (the /fpv/gimbal stream at the box's stamp) under a roll and
    # pitch shake with a fixed target: the spec's Test 1.
    add_executable(derotation_shake_test test/derotation_shake_test.cpp)
    target_link_libraries(derotation_shake_test m)
    add_test(NAME derotation_shake_test COMMAND derotation_shake_test)
endif()

ament_package()
