cmake_minimum_required(VERSION 3.12)
project(dynamic_obstacles)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io search segmentation filters)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)
find_package(yaml-cpp REQUIRED)
set(deps rclcpp tf2 tf2_ros geometry_msgs sensor_msgs nav_msgs std_msgs
  pcl_conversions visualization_msgs ament_index_cpp)
foreach(dep IN LISTS deps)
  find_package(${dep} REQUIRED)
endforeach()
find_package(livox_ros_driver2 REQUIRED)

add_library(linefit_core STATIC
  src/ground_segmentation/bin.cc
  src/ground_segmentation/segment.cc
  src/ground_segmentation/ground_segmentation.cc)
target_include_directories(linefit_core PUBLIC include)
target_link_libraries(linefit_core PUBLIC pcl_common PRIVATE Eigen3::Eigen Threads::Threads)

add_library(observation_core STATIC src/parameters.cc)
target_include_directories(observation_core PUBLIC include)
ament_target_dependencies(observation_core ${deps})
target_link_libraries(observation_core linefit_core Eigen3::Eigen yaml-cpp)

add_executable(ground_segmentation_node src/ground_segmentation_node.cc)
ament_target_dependencies(ground_segmentation_node livox_ros_driver2)
target_link_libraries(ground_segmentation_node observation_core)
add_executable(difference_node src/difference_node.cpp)
target_link_libraries(difference_node observation_core ${PCL_LIBRARIES})

install(TARGETS ground_segmentation_node difference_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch rviz config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_linefit test/test_linefit.cpp)
  target_link_libraries(test_linefit PRIVATE linefit_core)
  add_test(NAME linefit_partitions_and_invalid_points COMMAND test_linefit)

  add_executable(check_difference test/check_difference.cpp)
  target_link_libraries(check_difference ${PCL_LIBRARIES})
  add_test(NAME direction_and_squared_distance COMMAND check_difference)

  add_executable(test_observation_pipeline test/test_observation_pipeline.cpp)
  ament_target_dependencies(test_observation_pipeline livox_ros_driver2)
  target_link_libraries(test_observation_pipeline observation_core)
  target_compile_definitions(test_observation_pipeline PRIVATE
    OBSTACLE_PARAMS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/obstacles.yaml")
  add_test(NAME observation_pipeline COMMAND test_observation_pipeline)
  set_tests_properties(observation_pipeline PROPERTIES
    ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=173;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/test_ros_logs")
endif()
ament_package()
