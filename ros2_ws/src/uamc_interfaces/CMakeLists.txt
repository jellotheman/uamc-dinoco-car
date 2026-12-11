cmake_minimum_required(VERSION 3.16)
project(uamc_interfaces)

find_package(ament_cmake REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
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
  "msg/WheelEncoder.msg"
  "srv/ChangeAuthority.srv"
  "msg/RunIdentity.msg"
  "msg/SourceRef.msg"
  "msg/AuthorityReply.msg"
  "msg/AuthorityStatusV2.msg"
  "msg/AuthorizedDriveV2.msg"
  "msg/DriveIntentV2.msg"
  "msg/DriveRequestV2.msg"
  "msg/StoppingAssessmentV2.msg"
  "msg/MissionStatusV2.msg"
  "msg/BasicStateV2.msg"
  "msg/NamedSourceRef.msg"
  "msg/TaskState.msg"
  "msg/RouteProgress.msg"
  "msg/LandmarkEvent.msg"
  "msg/ObservationMeta.msg"
  "msg/SignalState.msg"
  "msg/SignalObservation.msg"
  "msg/SignInstance.msg"
  "msg/SignObservation.msg"
  "msg/BayState.msg"
  "msg/BayObservation.msg"
  "msg/ZoneState.msg"
  "msg/ZoneObservation.msg"
  "msg/ObjectInstance.msg"
  "msg/ObjectObservation.msg"
  "msg/HandlerProposal.msg"
  "msg/DecisionRecord.msg"
  "srv/ArmAuthority.srv"
  "srv/ResetAuthority.srv"
  "srv/StopAuthority.srv"
  "srv/RegisterRun.srv"
  "srv/CancelRun.srv"
  "srv/CompleteRun.srv"
  "srv/FaultRun.srv"
  DEPENDENCIES ackermann_msgs builtin_interfaces geometry_msgs nav_msgs std_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
  ament_add_gtest(test_increment3_messages test/test_increment3_messages.cpp)
  target_link_libraries(test_increment3_messages "${cpp_typesupport_target}")
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
