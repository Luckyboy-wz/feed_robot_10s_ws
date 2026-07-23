cmake_minimum_required(VERSION 3.8)
project(feed_robot_scara_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
  ament_add_pytest_test(
    hardware_trajectory_timing
    test/test_hardware_trajectory_timing.py
  )
  ament_add_pytest_test(
    single_station_target_validator
    test/test_target_validator.py
  )
  ament_add_pytest_test(
    single_station_planner
    test/test_station_planner.py
  )
  ament_add_pytest_test(
    single_station_result_store
    test/test_task_result_store.py
  )
  ament_add_pytest_test(
    upper_arm1_hardware_backend
    test/test_upper_arm1_hardware_backend.py
  )
  ament_add_pytest_test(
    single_station_stop_safety
    test/test_task_manager_safety.py
  )
endif()

install(
  DIRECTORY urdf launch rviz meshes docs config worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY hardware
  DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/feed_left_cage_sequence.py
    scripts/publish_home_joint_state.py
    scripts/plan_to_feed_target.py
    scripts/plan_left_cage_sequence.py
    scripts/virtual_feed_target_camera.py
    scripts/validate_feed_target_centers.py
    scripts/target_validator.py
    scripts/station_planner.py
    scripts/station_task_manager.py
    scripts/virtual_single_station_target.py
    scripts/submit_single_station_target.py
    scripts/task_result_store.py
    scripts/execute_saved_trajectory.py
    scripts/send_single_joint_test_command.py
    scripts/send_multi_joint_test_command.py
    scripts/query_rs485_status.py
    scripts/home_upper_arm1_z_rs485.py
    scripts/rs485_modbus_driver.py
    scripts/rs04_can_driver.py
    scripts/rs04_usbcan_serial_driver.py
    scripts/plot_rs04_motion_curves.py
    scripts/analyze_rs04_multi_telemetry.py
    scripts/tune_upper_arm1_feed_pp.py
    scripts/tune_upper_arm1_feed_csp_gains.py
    scripts/tune_upper_arm1_id2_csp_12s.py
    scripts/tune_upper_arm1_id1_csp_12s.py
    scripts/test_upper_arm1_id2_only_12s.py
    scripts/test_upper_arm1_id1_only_12s.py
    scripts/check_rs04_usbcan_bus.py
    scripts/play_upper_arm1_smooth_hardware.py
    scripts/upper_arm1_can_trajectory_executor.py
    scripts/upper_arm1_hardware_bridge.py
    scripts/home_upper_arm1_can_zero.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
