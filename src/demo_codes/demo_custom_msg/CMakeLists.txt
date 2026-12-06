cmake_minimum_required(VERSION 3.8)
project(demo_custom_msg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Generate custom interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CustomMsg.msg"
)

# Install Python scripts as executable nodes
install(PROGRAMS
  scripts/custom_msg_publisher.py
  scripts/custom_msg_subscriber.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
