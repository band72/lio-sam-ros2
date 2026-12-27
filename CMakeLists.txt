cmake_minimum_required(VERSION 3.16...3.28)
project(lio_sam)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED)
find_package(OpenMP REQUIRED)
find_package(PCL REQUIRED)
find_package(GTSAM REQUIRED)
find_package(Eigen3 REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME} "msg/CloudInfo.msg" "srv/SaveMap.srv" DEPENDENCIES std_msgs sensor_msgs)
rosidl_get_typesupport_target(interfaces ${PROJECT_NAME} rosidl_typesupport_cpp)

set(PROGRAMS)
foreach(name featureExtraction imageProjection imuPreintegration mapOptimization targetDetector)
  set(program ${PROJECT_NAME}_${name})
  add_executable(${program} src/${name}.cpp)
  target_include_directories(${program} PRIVATE include/lio_sam)
  # pcl_conversions has a target from ROS 2 Kilted on, and before that a folder
  target_include_directories(${program} SYSTEM PRIVATE ${pcl_conversions_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
  target_compile_definitions(${program} PRIVATE ${PCL_DEFINITIONS})
  target_link_libraries(${program} PRIVATE
    ${interfaces}
    rclcpp::rclcpp
    ${std_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${visualization_msgs_TARGETS}
    ${pcl_conversions_TARGETS}
    tf2::tf2
    tf2_eigen::tf2_eigen
    tf2_geometry_msgs::tf2_geometry_msgs
    tf2_ros::tf2_ros
    Eigen3::Eigen
    OpenMP::OpenMP_CXX
    ${OpenCV_LIBS}
    ${PCL_LIBRARIES}
  )
  list(APPEND PROGRAMS ${program})
endforeach()
target_link_libraries(${PROJECT_NAME}_imuPreintegration PRIVATE gtsam)
target_link_libraries(${PROJECT_NAME}_mapOptimization PRIVATE gtsam)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}/
)

install(TARGETS
  ${PROGRAMS}
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY "include/"
  DESTINATION include
)

ament_export_include_directories(include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

