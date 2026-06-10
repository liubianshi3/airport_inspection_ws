cmake_minimum_required(VERSION 3.8)
project(airport_inspection_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SemanticAnchor.msg"
  "msg/SemanticAnchorArray.msg"
  "msg/InspectionGoal.msg"
  "msg/InspectionGoalArray.msg"
  "msg/EvidenceScore.msg"
  "msg/EvidenceScoreArray.msg"
  "msg/InspectionState.msg"
  "msg/ReacquisitionGoal.msg"
  "srv/GenerateInspectionGoals.srv"
  "srv/EvaluateEvidence.srv"
  "srv/GenerateReacquisitionGoal.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
