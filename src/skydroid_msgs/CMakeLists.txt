cmake_minimum_required(VERSION 3.8)
project(skydroid_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GimbalAngleCmd.msg"
  "msg/GimbalState.msg"
  "msg/GimbalInfo.msg"
  "msg/PointingState.msg"
  "msg/CameraStream.msg"
  "msg/RecordingState.msg"
  "msg/CameraStatus.msg"
  "msg/SettingValue.msg"
  "msg/CameraSettings.msg"
  "msg/ZoomState.msg"
  "msg/ImageCaptured.msg"
  "msg/TrackStatus.msg"
  "msg/TrackTarget.msg"
  "msg/TrackTargets.msg"
  "msg/LandingDetection.msg"
  "msg/MediaFile.msg"
  "msg/MediaResult.msg"
  "msg/FirmwareImage.msg"
  "msg/FirmwareStatus.msg"
  "srv/SetGimbalAngle.srv"
  "srv/MoveGimbalRelative.srv"
  "srv/SetZoom.srv"
  "srv/SetPalette.srv"
  "srv/GetSetting.srv"
  "srv/SetSetting.srv"
  "srv/SetSettings.srv"
  "srv/ListSettings.srv"
  "srv/Capture.srv"
  "srv/CaptureTo.srv"
  "srv/RecordTo.srv"
  "srv/GimbalCalibrate.srv"
  "srv/GimbalTrim.srv"
  "srv/SetMount.srv"
  "srv/TrackStart.srv"
  "srv/MeasureRange.srv"
  "srv/GetSystemInfo.srv"
  "srv/SetNetwork.srv"
  "srv/ListMedia.srv"
  "srv/FetchMedia.srv"
  "srv/DeleteMedia.srv"
  "srv/GetFirmwareStatus.srv"
  "action/PointGimbal.action"
  "action/PushFirmware.action"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs action_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
