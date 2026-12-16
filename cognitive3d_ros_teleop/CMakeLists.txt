cmake_minimum_required(VERSION 3.16)
project(cognitive3d_ros_teleop)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(cognitive3d_ros REQUIRED)

# The transport. Optional at build time so the package, and everything in it that decides whether
# a robot moves, builds and is tested on a machine without the SDK; a node built that way refuses
# to start. Point CMake at an unpacked SDK with -DLiveKit_DIR=<sdk>/lib/cmake/LiveKit.
find_package(LiveKit CONFIG QUIET)

add_library(cognitive3d_ros_teleop SHARED
  src/protocol.cpp
  src/command_gate.cpp
  src/livekit_transport.cpp
  src/teleop_node.cpp
)
target_include_directories(cognitive3d_ros_teleop PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
ament_target_dependencies(cognitive3d_ros_teleop
  rclcpp geometry_msgs sensor_msgs std_msgs std_srvs rcl_interfaces cognitive3d_ros)
target_compile_options(cognitive3d_ros_teleop PRIVATE -Wall -Wextra)

if(LiveKit_FOUND)
  message(STATUS "cognitive3d_ros_teleop: LiveKit C++ SDK found, building the transport")
  target_link_libraries(cognitive3d_ros_teleop LiveKit::livekit)
  target_compile_definitions(cognitive3d_ros_teleop PRIVATE C3D_TELEOP_HAVE_LIVEKIT=1)
  # The SDK's libraries go beside this package's own, so a sourced workspace finds them: the
  # SDK's library names its companion without a run path of its own.
  get_target_property(C3D_LIVEKIT_LIBRARY LiveKit::livekit LOCATION)
  get_filename_component(C3D_LIVEKIT_LIBRARY_DIR "${C3D_LIVEKIT_LIBRARY}" DIRECTORY)
  install(DIRECTORY "${C3D_LIVEKIT_LIBRARY_DIR}/" DESTINATION lib
    FILES_MATCHING PATTERN "liblivekit*.so*" PATTERN "cmake" EXCLUDE)
else()
  message(WARNING
    "cognitive3d_ros_teleop: the LiveKit C++ SDK was not found, so the node this build produces "
    "cannot connect and will refuse to start. Pass -DLiveKit_DIR=<sdk>/lib/cmake/LiveKit.")
endif()

add_executable(teleop_node src/node_main.cpp)
target_link_libraries(teleop_node cognitive3d_ros_teleop)
ament_target_dependencies(teleop_node rclcpp)
target_compile_options(teleop_node PRIVATE -Wall -Wextra)
install(TARGETS teleop_node DESTINATION lib/${PROJECT_NAME})

install(TARGETS cognitive3d_ros_teleop
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS ${CMAKE_CURRENT_SOURCE_DIR}/../tools/teleop_token.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES LICENSE ${CMAKE_CURRENT_SOURCE_DIR}/../THIRD_PARTY_NOTICES.md
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_command_gate test/test_command_gate.cpp)
  target_link_libraries(test_command_gate cognitive3d_ros_teleop)

  # A real node on a real graph, with a transport made of function calls, so it owns its ROS
  # domain as the other packages' node tests do.
  ament_add_gtest(test_teleop_node test/test_teleop_node.cpp
    TIMEOUT 120
    ENV ROS_DOMAIN_ID=94 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_link_libraries(test_teleop_node cognitive3d_ros_teleop)
  ament_target_dependencies(test_teleop_node rclcpp geometry_msgs sensor_msgs std_msgs std_srvs)
endif()

ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_libraries(cognitive3d_ros_teleop)
ament_export_dependencies(rclcpp geometry_msgs sensor_msgs std_msgs std_srvs cognitive3d_ros)
ament_package()
