cmake_minimum_required(VERSION 3.8)
project(oculus_sonar_driver)

# Use C++17
if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif()

add_compile_options(-std=c++17)

# Find ROS2 packages
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(marine_acoustic_msgs REQUIRED)
find_package(g3log_ros REQUIRED)
find_package(liboculus REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)
find_package(g3log REQUIRED)
find_package(rclcpp_components REQUIRED)

# Ensure CMake can find g3log_rosConfig.cmake
list(APPEND CMAKE_PREFIX_PATH "${CMAKE_INSTALL_PREFIX}/g3log_ros")

# Include headers
include_directories(
    include
    ../liboculus/include
    ../liboculus/thirdparty
    ${CMAKE_INSTALL_PREFIX}/include/g3log
    ${CMAKE_INSTALL_PREFIX}/include
)
include_directories(${CMAKE_SOURCE_DIR}/liboculus)

# Build the ROS2 node executable only
add_library(${PROJECT_NAME}_component SHARED src/oculus_driver_node.cpp)

target_link_libraries(
    ${PROJECT_NAME}_component
    PUBLIC
        ${marine_acoustic_msgs_TARGETS}
        ${sensor_msgs_TARGETS}
        ${std_msgs_TARGETS}
        g3log_ros::g3log_ros
        liboculus::oculus
        rclcpp::rclcpp
        rclcpp_components::component
        sensor_msgs::sensor_msgs_library
        # Couldn't get this dependency to be automatically passed through g3log_ros
        # to be fixed later...
        g3log
)

rclcpp_components_register_node(
    ${PROJECT_NAME}_component
    PLUGIN "oculus_sonar_driver::OculusDriver"
    EXECUTABLE oculus_sonar_driver
)

ament_export_targets(export_${PROJECT_NAME})
install(
    TARGETS ${PROJECT_NAME}_component
    EXPORT export_${PROJECT_NAME}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)

# Install launch and config files
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME}/)

# Export package
ament_package()
