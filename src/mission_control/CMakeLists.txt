cmake_minimum_required(VERSION 3.8)
project(mission_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
	"msg/ErrorCode.msg"
	"msg/RoverStatus.msg"
)
ament_export_dependencies(rosidl_default_runtime)

add_executable(mission_node
	src/main.cpp
	src/mission_node.cpp
)
ament_target_dependencies(mission_node
  rclcpp
  std_msgs
)

include_directories(include)

install(TARGETS
  mission_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} rosidl_typesupport_cpp)

target_link_libraries(mission_node "${cpp_typesupport_target}")

ament_package()
