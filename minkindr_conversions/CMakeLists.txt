cmake_minimum_required(VERSION 3.8)
project(minkindr_conversions)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(glog REQUIRED)
find_package(gflags REQUIRED)
find_package(minkindr REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

#############
# LIBRARIES #
#############
add_library(${PROJECT_NAME} INTERFACE)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(${PROJECT_NAME} INTERFACE
  Eigen3::Eigen
  glog::glog
  gflags
  minkindr::minkindr
)

ament_target_dependencies(${PROJECT_NAME} INTERFACE
  rclcpp
  geometry_msgs
  tf2
  tf2_ros
  tf2_eigen
  tf2_geometry_msgs
)

##########
# GTESTS #
##########
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(kindr_tf_test
    test/kindr_tf_test.cc
  )
  if(TARGET kindr_tf_test)
    target_link_libraries(kindr_tf_test ${PROJECT_NAME})
  endif()

  ament_add_gtest(kindr_msg_test
    test/kindr_msg_test.cc
  )
  if(TARGET kindr_msg_test)
    target_link_libraries(kindr_msg_test ${PROJECT_NAME})
  endif()
endif()

##########
# EXPORT #
##########
install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  Eigen3
  glog
  gflags
  minkindr
  rclcpp
  geometry_msgs
  tf2
  tf2_ros
  tf2_eigen
  tf2_geometry_msgs
)

ament_package()
