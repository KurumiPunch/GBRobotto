#pragma once

#include <opencv2/core.hpp>

#include <string>
#include <vector>

#include "robomini_vision/types.hpp"

namespace robomini_vision
{

struct OverlayInfo
{
  std::string side = "blue";
  double fps = 0.0;
  bool camera_info_valid = false;
  bool gimbal_valid = false;
  bool control_enabled = true;
  bool fire_enabled = true;
  bool aim_valid = false;
  bool aim_reachable = false;
  bool pnp_ok = false;
  bool fire_ready = false;
  bool hub_velocity_valid = false;
  bool searching = false;
  int selected = -1;
  const std::vector<TargetDetection> * detections = nullptr;

  double gimbal_yaw = 0.0;
  double gimbal_pitch = 0.0;
  double bullet_speed = 0.0;
  double aim_yaw = 0.0;
  double aim_pitch = 0.0;
  double err_yaw_deg = 0.0;
  double err_pitch_deg = 0.0;
  double target_omega = 0.0;
  double flight_time = 0.0;
  double latency_sec = 0.0;
  double detection_ms = 0.0;
  cv::Point2f principal_point{640.0f, 360.0f};
  cv::Vec3d target_position{0.0, 0.0, 0.0};
  std::string fire_status = "IDLE";
};

/// 绘制状态框与标签、当前选中靶的准星以及信息 HUD。
/// 输入图像会被原地修改。
void drawOverlay(cv::Mat & bgr, const OverlayInfo & info);

}  // 命名空间 robomini_vision
