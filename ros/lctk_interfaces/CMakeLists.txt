cmake_minimum_required(VERSION 3.10)
project(lctk_interfaces)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Generate interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CalibrationTargetIdentity.msg"
  "msg/BoardObservation.msg"
  "srv/GetBBoxParams.srv"
  "srv/SetBBoxParams.srv"
  "srv/SaveBBoxParams.srv"
  "srv/AddDetectionToBuffer.srv"
  "srv/ClearDetectionBuffer.srv"
  "srv/GetBufferStatus.srv"
  "srv/ListDetectionBuffer.srv"
  "srv/RemoveDetectionFromBuffer.srv"
  "srv/DumpDetections.srv"
  "srv/LoadDetections.srv"
  "srv/AdjustTransform.srv"
  "srv/ResetTransform.srv"
  "srv/GetPoseInfo.srv"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
