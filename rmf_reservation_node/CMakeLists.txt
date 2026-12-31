cmake_minimum_required(VERSION 3.20)
project(rmf_reservation_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rmf_reservation_msgs REQUIRED)
find_package(rmf_building_map_msgs REQUIRED)
find_package(rmf_fleet_adapter REQUIRED)

add_executable(queue_manager src/main.cpp)
target_link_libraries(queue_manager
  rclcpp::rclcpp
  rmf_fleet_adapter::rmf_fleet_adapter
  ${rmf_building_map_msgs_TARGETS}
  ${rmf_reservation_msgs_TARGETS}
)

if(BUILD_TESTING)
  find_package(ament_cmake_catch2 REQUIRED)
  find_package(rmf_utils REQUIRED)

  ament_add_catch2(test_queue_manager test/test_queue_manager.cpp TIMEOUT 300)
  target_link_libraries(test_queue_manager
    rclcpp::rclcpp
    rmf_fleet_adapter::rmf_fleet_adapter
    rmf_utils::rmf_utils
    ${rmf_reservation_msgs_TARGETS}
  )
  target_compile_definitions(test_queue_manager PRIVATE
    QUEUE_MANAGER_PATH="$<TARGET_FILE:queue_manager>"
  )
  add_dependencies(test_queue_manager queue_manager)
endif()

install(TARGETS
  queue_manager
  DESTINATION lib/${PROJECT_NAME})

ament_package()
