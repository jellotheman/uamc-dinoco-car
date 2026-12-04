cmake_minimum_required(VERSION 3.16)
project(uamc_interfaces)

find_package(ament_cmake REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/DrivePractice.action"
  "msg/AuthorityStatus.msg"
  "msg/AuthorizedDrive.msg"
  "msg/BackendStatus.msg"
  "msg/BasicState.msg"
  "msg/CourseFeatures.msg"
  "msg/CrossingOccupancy.msg"
  "msg/DriveIntent.msg"
  "msg/DriveRequest.msg"
  "msg/LaneObservation.msg"
  "msg/MissionStatus.msg"
  "msg/MotionFeedback.msg"
  "msg/RecorderStatus.msg"
  "msg/SessionSetup.msg"
  "msg/StoppingAssessment.msg"
  "srv/ChangeAuthority.srv"
  DEPENDENCIES ackermann_msgs builtin_interfaces nav_msgs std_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
