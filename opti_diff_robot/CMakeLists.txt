cmake_minimum_required(VERSION 3.8)
project(opti_diff_robot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(osqp REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

set(SOURCES
  src/main.cpp
  src/dynamics.cpp
  src/cbf_clf.cpp
  src/qp_formulation.cpp
)

add_executable(cbf_clf_opti ${SOURCES})

target_include_directories(cbf_clf_opti
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(cbf_clf_opti
  osqp::osqp
  Eigen3::Eigen
)

ament_target_dependencies(cbf_clf_opti
  rclcpp
  std_msgs
)

target_compile_features(cbf_clf_opti PRIVATE cxx_std_17)

install(TARGETS cbf_clf_opti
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
