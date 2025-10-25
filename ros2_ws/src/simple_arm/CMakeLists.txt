cmake_minimum_required(VERSION 3.16)
project(simple_arm LANGUAGES CXX)

find_package(ros2_control_cmake REQUIRED)
set_compiler_options()
export_windows_symbols()

# if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
#   add_compile_options(-Wall -Wextra -Wpedantic)
# endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(urdf REQUIRED)
find_package(xacro REQUIRED) # For later if you use xacro
find_package(ros2_control REQUIRED)
find_package(gz_ros2_control REQUIRED)
find_package(controller_manager 4.0.0)
find_package(backward_ros REQUIRED) # When a program crashes, the integrated backward-cpp library will automatically print a detailed stack trace to the console, showing the sequence of function calls that led to the error. 
set(ROS2_CONTROL_INCLUDE_DEPENDS
  pluginlib
  hardware_interface
  kdl_parser
  rclcpp
  trajectory_msgs
  pluginlib
  controller_interface
  realtime_tools
  trajectory_msgs
)
foreach(Dependency IN ITEMS ${ROS2_CONTROL_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()
find_package(ament_cmake_gtest REQUIRED)
#find_package(libserial REQUIRED) #  Arduino class uses it, but the apt install libserial did not provide cmake files, instead it provided .pc
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBSERIAL REQUIRED libserial)
# if(LIBSERIAL_FOUND)
#   message(STATUS "Found LibSerial via pkg-config:")
#   message(STATUS "  Include directories: ${LIBSERIAL_INCLUDE_DIRS}")
#   message(STATUS "  Libraries: ${LIBSERIAL_LIBRARIES}")
# else()
#   message(FATAL_ERROR "LibSerial not found via pkg-config.")
# endif()

## COMPILE
add_executable(send_trajectory src/send_trajectory.cpp)

target_link_libraries(send_trajectory PUBLIC
  ${trajectory_msgs_TARGETS}
  kdl_parser::kdl_parser
  rclcpp::rclcpp
)

add_library(
  simple_arm
  SHARED
  hardware/simple_arm_hardware.cpp
  hardware/arduino.cpp
  controller/simple_arm_controller.cpp
)

target_link_libraries(simple_arm PRIVATE ${LIBSERIAL_LIBRARIES})
target_include_directories(simple_arm PRIVATE ${LIBSERIAL_INCLUDE_DIRS})

# FIXME: shall I use cxx 17 for all targets?
target_compile_features(simple_arm PUBLIC cxx_std_17)
target_include_directories(simple_arm PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/hardware/include>
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/controller/include>
  $<INSTALL_INTERFACE:include/simple_arm>
)
target_link_libraries(simple_arm PUBLIC
  ${trajectory_msgs_TARGETS}
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  realtime_tools::realtime_tools
  ${LIBSERIAL_LIBRARIES}
)

# Export hardware plugins
pluginlib_export_plugin_description_file(hardware_interface simple_arm.xml)
# Export controller plugins
pluginlib_export_plugin_description_file(controller_interface simple_arm.xml)

# INSTALL
install(
  DIRECTORY hardware/include/
  DESTINATION include/simple_arm
)
install(
  DIRECTORY launch ros2_control urdf rviz config mesh
  DESTINATION share/simple_arm
)
install(
  TARGETS send_trajectory
  RUNTIME DESTINATION lib/simple_arm
)
install(
  TARGETS simple_arm
  EXPORT export_simple_arm
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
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

# Add the gtest executable
ament_add_gtest(
  ${PROJECT_NAME}_test_arduino # Name of your test executable
  "${CMAKE_CURRENT_SOURCE_DIR}/test/test_arduino.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/hardware/arduino.cpp"
)
ament_target_dependencies(${PROJECT_NAME}_test_arduino rclcpp)
target_include_directories(${PROJECT_NAME}_test_arduino PRIVATE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/hardware/include>
        $<INSTALL_INTERFACE:include>
        ${LIBSERIAL_INCLUDE_DIRS}
      )
target_link_libraries(${PROJECT_NAME}_test_arduino
  ${LIBSERIAL_LIBRARIES})
  
## EXPORTS
ament_export_targets(export_simple_arm HAS_LIBRARY_TARGET)
ament_export_dependencies(${ROS2_CONTROL_INCLUDE_DEPENDS})
ament_package()
