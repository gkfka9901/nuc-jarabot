cmake_minimum_required(VERSION 3.8)
project(motor_controller)

set(CMAKE_CXX_STANDARD 20)

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_util REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

find_package(fmt CONFIG REQUIRED)
find_package(PkgConfig)
pkg_check_modules(SERIAL libserial)

set(DEPENDENCIES
        rclcpp
        nav2_util
        tf2_ros
        tf2
        tf2_geometry_msgs
        nav_msgs
        std_msgs
        geometry_msgs
)
set(EXECUTABLE_NAME motor_controller)

include_directories(include)

install(
        DIRECTORY include
        DESTINATION include
)

install(
        DIRECTORY params
        DESTINATION share/${PROJECT_NAME}
)

add_executable(${PROJECT_NAME}
        src/main.cpp
        src/motor_controller.cpp
        src/odometry_publisher.cpp
        src/serial_port.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
        ${SERIAL_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME} ${rclcpp_LIBRARIES} ${SERIAL_LDFLAGS} ${CMAKE_THREAD_LIBS_INIT} fmt::fmt)

install(TARGETS ${PROJECT_NAME} DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY params DESTINATION share/${PROJECT_NAME})

if (BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    set(ament_cmake_copyright_FOUND TRUE)
    set(ament_cmake_cpplint_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()
endif ()

ament_target_dependencies(${PROJECT_NAME} ${DEPENDENCIES})
ament_export_include_directories(include)
ament_package()
