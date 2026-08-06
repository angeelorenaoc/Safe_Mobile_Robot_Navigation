cmake_minimum_required(VERSION 3.8)
project(kalman_diff_robot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

set(SOURCES
    src/main.cpp
    src/sfnode_linear.cpp
    src/robot_model.cpp
    src/kalman_filter.cpp
)

# ── Ejecutable ────────────────────────────────────────────
add_executable(sfnode_linear ${SOURCES})

# ── Includes ──────────────────────────────────────────────
target_include_directories(sfnode_linear
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# ── Dependencias ROS2 ─────────────────────────────────────
ament_target_dependencies(sfnode_linear
  rclcpp
  sensor_msgs
  std_msgs
)

# ── Eigen (no es paquete ROS2, se linkea directamente) ────
target_link_libraries(sfnode_linear
  Eigen3::Eigen
)

# ── Instalación ───────────────────────────────────────────
install(TARGETS sfnode_linear
  DESTINATION lib/${PROJECT_NAME}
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

ament_package()
