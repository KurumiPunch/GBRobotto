#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <robomini_interfaces/msg/gimbal_to_vision.hpp>
#include <robomini_interfaces/msg/vision_to_gimbal.hpp>

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "robomini_vision/hub_tracker.hpp"
#include "robomini_vision/pose_solver.hpp"
#include "robomini_vision/rune_detector.hpp"
#include "robomini_vision/visualizer.hpp"

namespace
{

std::vector<std::pair<int, int>> parseHueRanges(const std::string & text)
{
  std::vector<std::pair<int, int>> ranges;
  std::stringstream groups(text);
  std::string group;
  while (std::getline(groups, group, ';')) {
    const auto comma = group.find(',');
    if (comma == std::string::npos) {
      continue;
    }
    try {
      const int lo = std::stoi(group.substr(0, comma));
      const int hi = std::stoi(group.substr(comma + 1));
      if (lo >= 0 && lo <= 179 && hi >= 0 && hi <= 179) {
        ranges.emplace_back(lo, hi);
      }
    } catch (const std::exception &) {
      // 忽略格式错误的项；调用方会回退到本方默认色相区间。
    }
  }
  return ranges;
}

bool imageToBgr(const sensor_msgs::msg::Image & msg, cv::Mat & bgr)
{
  if (msg.width == 0 || msg.height == 0 || msg.data.empty()) {
    return false;
  }
  const int width = static_cast<int>(msg.width);
  const int height = static_cast<int>(msg.height);
  const int step = msg.step > 0 ? static_cast<int>(msg.step) : width * 3;
  const std::string & encoding = msg.encoding;
  try {
    if (encoding == "rgb8") {
      if (msg.data.size() < static_cast<std::size_t>(step) * height) {
        return false;
      }
      cv::Mat view(height, width, CV_8UC3,
                   const_cast<std::uint8_t *>(msg.data.data()), step);
      cv::cvtColor(view, bgr, cv::COLOR_RGB2BGR);
      return true;
    }
    if (encoding == "bgr8") {
      if (msg.data.size() < static_cast<std::size_t>(step) * height) {
        return false;
      }
      cv::Mat view(height, width, CV_8UC3,
                   const_cast<std::uint8_t *>(msg.data.data()), step);
      bgr = view.clone();
      return true;
    }
    if (encoding == "rgba8" || encoding == "bgra8") {
      if (msg.data.size() < static_cast<std::size_t>(step) * height) {
        return false;
      }
      cv::Mat view(height, width, CV_8UC4,
                   const_cast<std::uint8_t *>(msg.data.data()), step);
      cv::cvtColor(view, bgr, encoding == "rgba8" ? cv::COLOR_RGBA2BGR
                                                  : cv::COLOR_BGRA2BGR);
      return true;
    }
    if (encoding == "mono8") {
      if (msg.data.size() < static_cast<std::size_t>(step) * height) {
        return false;
      }
      cv::Mat view(height, width, CV_8UC1,
                   const_cast<std::uint8_t *>(msg.data.data()), step);
      cv::cvtColor(view, bgr, cv::COLOR_GRAY2BGR);
      return true;
    }
  } catch (const cv::Exception &) {
    return false;
  }
  return false;
}

std::string formatDouble(double value, int precision = 2)
{
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(precision) << value;
  return ss.str();
}

}  // 匿名命名空间

namespace robomini_vision
{

class AimNode : public rclcpp::Node
{
public:
  AimNode();
  ~AimNode() override;

private:
  struct AimSolution
  {
    bool valid = false;
    bool reachable = false;
    bool pnp_ok = false;
    double yaw = 0.0;
    double pitch = 0.0;
    double yaw_rate = 0.0;
    double pitch_rate = 0.0;
    double flight_time = 0.0;
    double latency_sec = 0.0;
    double target_omega = 0.0;       // 目标极角速度，rad/s
    double stamp_sec = 0.0;
    cv::Vec3d predicted_position{0.0, 0.0, 0.0};
  };

  enum class FireDecision
  {
    Ready,
    ControlOff,
    FireOff,
    NoTarget,
    Stale,
    Unreachable,
    NoFeedback,
    OffTarget,
    Cooldown,
    Searching,
    Acquiring,
  };

  // 回调函数。
  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr msg);
  void onCameraInfo(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg);
  void onGimbal(const robomini_interfaces::msg::GimbalToVision::ConstSharedPtr msg);
  void onControlTimer();

  // 辅助函数。
  FireDecision evaluateFire(double now_sec, double & err_yaw_deg,
                            double & err_pitch_deg) const;
  static const char * fireDecisionName(FireDecision decision);
  bool buildAim(const TargetPose3D & target_pose, double theta_observed,
                double now_sec, double latency_sec,
                double bullet_speed, AimSolution & out) const;
  bool buildSearchAim(double & yaw, double & pitch) const;
  void publishAnnotated(const cv::Mat & bgr,
                        const sensor_msgs::msg::Image & source_image, double now_sec);
  void showFrame(const cv::Mat & bgr);
  void warnThrottled(const std::string & key, const std::string & text,
                     double period_sec = 2.0);
  void logPeriodic(const OverlayInfo & info, double now_sec);

  // 配置参数。
  std::string side_;
  std::string image_topic_;
  std::string camera_info_topic_;
  std::string gimbal_feedback_topic_;
  std::string gimbal_command_topic_;
  std::string annotated_topic_;
  bool show_window_ = true;
  bool control_enabled_ = true;
  bool fire_enabled_ = true;
  bool use_imu_orientation_ = true;
  bool pnp_enabled_ = true;
  bool feedforward_enabled_ = true;
  double annotated_publish_rate_hz_ = 10.0;
  double control_rate_hz_ = 100.0;
  double fallback_hfov_deg_ = 60.0;
  int fallback_width_ = 1280;
  int fallback_height_ = 720;
  double max_aim_age_sec_ = 0.25;
  double gimbal_feedback_timeout_sec_ = 0.25;
  double latency_compensation_sec_ = 0.02;
  double fire_tolerance_deg_ = 0.5;
  double fire_cooldown_sec_ = 0.36;
  double max_feedforward_rate_ = 1.5;
  double default_bullet_speed_ = 12.0;
  double pnp_square_radius_ = 0.0475;
  double search_delay_sec_ = 0.35;
  double fire_arm_delay_sec_ = 0.08;

  // 核心对象。
  std::unique_ptr<RuneDetector> detector_;
  std::unique_ptr<PoseSolver> solver_;
  HubVelocityTracker hub_tracker_;
  CameraModel camera_model_;

  // 运行状态。
  bool camera_info_valid_ = false;
  GimbalState gimbal_;
  AimSolution aim_;
  bool has_fired_ = false;
  double last_fire_sec_ = -1.0;
  bool searching_ = false;
  double search_yaw_ = 0.0;
  double search_pitch_ = 0.0;
  double search_stamp_sec_ = -1.0;
  double last_pending_seen_sec_ = -1.0;
  double first_image_sec_ = -1.0;
  bool pending_visible_last_frame_ = false;
  double pending_tracking_since_sec_ = -1.0;

  // 显示与标注发布。
  bool display_ready_ = false;
  bool display_failed_ = false;
  double last_annotated_publish_sec_ = -1.0;
  double fps_window_start_sec_ = -1.0;
  int fps_frame_count_ = 0;
  double fps_ = 0.0;
  double last_status_log_sec_ = -1.0;
  double last_callback_time_sec_ = -1.0;
  std::map<std::string, double> last_warn_sec_;
  std::string window_name_ = "ROBOMINI | Rune Vision";

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<robomini_interfaces::msg::GimbalToVision>::SharedPtr gimbal_sub_;
  rclcpp::Publisher<robomini_interfaces::msg::VisionToGimbal>::SharedPtr command_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr annotated_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

AimNode::AimNode()
: rclcpp::Node("aim_node")
{
  // ------------------------------------------------------------ 参数
  side_ = declare_parameter<std::string>("side", "blue");
  if (side_ != "blue" && side_ != "red") {
    throw std::runtime_error("参数 side 必须是“blue”或“red”，收到“" + side_ + "”");
  }
  image_topic_ = declare_parameter<std::string>("image_topic", "/camera/image_raw");
  camera_info_topic_ = declare_parameter<std::string>(
    "camera_info_topic", "/camera/camera_info");
  gimbal_feedback_topic_ = declare_parameter<std::string>(
    "gimbal_feedback_topic", "/gimbal_to_vision");
  gimbal_command_topic_ = declare_parameter<std::string>(
    "gimbal_command_topic", "/vision_to_gimbal");
  annotated_topic_ = declare_parameter<std::string>("annotated_topic", "/aim/annotated");
  show_window_ = declare_parameter<bool>("show_window", true);
  control_enabled_ = declare_parameter<bool>("control_enabled", true);
  fire_enabled_ = declare_parameter<bool>("fire_enabled", true);
  use_imu_orientation_ = declare_parameter<bool>("use_imu_orientation", true);
  pnp_enabled_ = declare_parameter<bool>("pnp_enabled", true);
  feedforward_enabled_ = declare_parameter<bool>("feedforward_enabled", true);
  annotated_publish_rate_hz_ = declare_parameter<double>(
    "annotated_publish_rate_hz", 10.0);
  control_rate_hz_ = declare_parameter<double>("control_rate_hz", 100.0);
  fallback_width_ = declare_parameter<int>("fallback_image_width", 1280);
  fallback_height_ = declare_parameter<int>("fallback_image_height", 720);
  fallback_hfov_deg_ = declare_parameter<double>("fallback_hfov_deg", 60.0);
  max_aim_age_sec_ = declare_parameter<double>("max_aim_age_sec", 0.25);
  gimbal_feedback_timeout_sec_ = declare_parameter<double>(
    "gimbal_feedback_timeout_sec", 0.25);
  latency_compensation_sec_ = declare_parameter<double>(
    "latency_compensation_sec", 0.02);
  fire_tolerance_deg_ = declare_parameter<double>("fire_tolerance_deg", 0.5);
  fire_cooldown_sec_ = declare_parameter<double>("fire_cooldown_sec", 0.36);
  max_feedforward_rate_ = declare_parameter<double>("max_feedforward_rate_rad_s", 1.5);
  default_bullet_speed_ = declare_parameter<double>("default_bullet_speed", 12.0);
  pnp_square_radius_ = declare_parameter<double>("pnp_square_radius", 0.0475);
  search_delay_sec_ = declare_parameter<double>("search_delay_sec", 0.35);
  fire_arm_delay_sec_ = declare_parameter<double>("fire_arm_delay_sec", 0.08);

  DetectorParams detector_params;
  detector_params.min_bar_area = declare_parameter<double>("min_bar_area", 35.0);
  detector_params.max_bar_area = declare_parameter<double>("max_bar_area", 3500.0);
  detector_params.min_bar_aspect = declare_parameter<double>("min_bar_aspect", 1.25);
  detector_params.max_bar_aspect = declare_parameter<double>("max_bar_aspect", 6.0);
  detector_params.min_bar_fill = declare_parameter<double>("min_bar_fill", 0.40);
  detector_params.cluster_eps_factor = declare_parameter<double>(
    "cluster_eps_factor", 3.6);
  detector_params.min_cluster_eps_px = declare_parameter<double>(
    "min_cluster_eps_px", 14.0);
  detector_params.max_cluster_eps_px = declare_parameter<double>(
    "max_cluster_eps_px", 90.0);
  detector_params.max_bar_axis_error_deg = declare_parameter<double>(
    "max_bar_axis_error_deg", 40.0);
  detector_params.sat_min = declare_parameter<int>("sat_min", 100);
  detector_params.sat_max = declare_parameter<int>("sat_max", 255);
  detector_params.val_min = declare_parameter<int>("val_min", 130);
  detector_params.val_max = declare_parameter<int>("val_max", 255);
  const std::string hue_ranges_param = declare_parameter<std::string>("hue_ranges", "");
  detector_params.hue_ranges = parseHueRanges(hue_ranges_param);
  if (detector_params.hue_ranges.empty()) {
    detector_params.hue_ranges = RuneDetector::defaultHueRanges(side_);
  }
  detector_.reset(new RuneDetector(detector_params));

  const RuneGeometry geometry = RuneGeometry::forSide(side_);
  solver_.reset(new PoseSolver(geometry, CameraExtrinsics{}, pnp_square_radius_));
  camera_model_ = CameraModel::fallback(fallback_width_, fallback_height_,
                                         fallback_hfov_deg_);

  // 在无显示设备的主机上，OpenCV 窗口后端在首次使用时可能抛异常，
  // 甚至直接中止。先检查 Linux 常见的显示环境变量。
  if (show_window_) {
#if defined(__linux__)
    const char * display = std::getenv("DISPLAY");
    const char * wayland = std::getenv("WAYLAND_DISPLAY");
    if ((display == nullptr || *display == '\0') &&
        (wayland == nullptr || *wayland == '\0'))
    {
      show_window_ = false;
      RCLCPP_WARN(get_logger(),
                  "请求打开显示窗口（show_window），但未检测到 DISPLAY/WAYLAND_DISPLAY；"
                  "已禁用窗口。可改用 /aim/annotated 查看标注画面。");
    }
#endif
  }

  // ------------------------------------------------------------ ROS 对象
  const auto image_qos = rclcpp::SensorDataQoS().keep_last(1);
  image_sub_ = create_subscription<sensor_msgs::msg::Image>(
    image_topic_, image_qos,
    std::bind(&AimNode::onImage, this, std::placeholders::_1));
  camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    camera_info_topic_, image_qos,
    std::bind(&AimNode::onCameraInfo, this, std::placeholders::_1));
  gimbal_sub_ = create_subscription<robomini_interfaces::msg::GimbalToVision>(
    gimbal_feedback_topic_, rclcpp::QoS(10),
    std::bind(&AimNode::onGimbal, this, std::placeholders::_1));

  command_pub_ = create_publisher<robomini_interfaces::msg::VisionToGimbal>(
    gimbal_command_topic_, rclcpp::QoS(10));
  // 可靠发布可同时服务可靠订阅者（rqt_image_view 等）和尽力而为订阅者；
  // 若改用尽力而为发布，则无法服务可靠订阅者。
  annotated_pub_ = create_publisher<sensor_msgs::msg::Image>(annotated_topic_,
                                                             rclcpp::QoS(1));

  const double safe_rate = std::max(1.0, control_rate_hz_);
  control_timer_ = create_wall_timer(
    std::chrono::nanoseconds(static_cast<std::int64_t>(1.0e9 / safe_rate)),
    std::bind(&AimNode::onControlTimer, this));

  RCLCPP_INFO(get_logger(),
              "robomini_vision 已启动：side=%s control=%s fire=%s show=%s",
              side_.c_str(), control_enabled_ ? "开" : "关",
              fire_enabled_ ? "开" : "关", show_window_ ? "开" : "关");
  RCLCPP_INFO(get_logger(),
              "话题：图像=%s 内参=%s 反馈=%s 指令=%s 标注=%s",
              image_topic_.c_str(), camera_info_topic_.c_str(),
              gimbal_feedback_topic_.c_str(), gimbal_command_topic_.c_str(),
              annotated_topic_.c_str());
}

AimNode::~AimNode()
{
  if (display_ready_ && !display_failed_) {
    try {
      cv::destroyWindow(window_name_);
    } catch (const cv::Exception &) {
      // 窗口已经关闭时，忽略析构阶段的异常。
    }
  }
}

void AimNode::onCameraInfo(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
{
  if (msg->k.size() != 9) {
    warnThrottled("camera_info_k", "camera_info 没有有效的 3×3 K 矩阵，已忽略");
    return;
  }
  CameraModel model;
  model.width = static_cast<int>(msg->width);
  model.height = static_cast<int>(msg->height);
  if (model.width <= 0 || model.height <= 0) {
    model.width = fallback_width_;
    model.height = fallback_height_;
  }
  model.K = cv::Matx33d(msg->k[0], msg->k[1], msg->k[2],
                        msg->k[3], msg->k[4], msg->k[5],
                        msg->k[6], msg->k[7], msg->k[8]);
  if (msg->d.empty()) {
    model.dist = cv::Mat::zeros(1, 5, CV_64F);
    model.has_distortion = false;
  } else {
    cv::Mat dist(1, static_cast<int>(msg->d.size()), CV_64F);
    for (std::size_t i = 0; i < msg->d.size(); ++i) {
      dist.at<double>(0, static_cast<int>(i)) = msg->d[i];
    }
    model.dist = dist;
    double max_abs = 0.0;
    for (double v : msg->d) {
      max_abs = std::max(max_abs, std::abs(v));
    }
    model.has_distortion = max_abs > 1e-12;
  }
  model.valid = model.K(0, 0) > 1.0 && model.K(1, 1) > 1.0 &&
    std::isfinite(model.K(0, 0)) && std::isfinite(model.K(1, 1));
  if (!model.valid) {
    warnThrottled("camera_info_k", "camera_info 的 K 焦距无效，继续使用兜底内参");
    return;
  }
  const bool first = !camera_info_valid_;
  camera_model_ = model;
  camera_info_valid_ = true;
  if (first) {
    RCLCPP_INFO(get_logger(), "相机内参：%dx%d fx=%.2f fy=%.2f cx=%.2f cy=%.2f dist=%zu",
                model.width, model.height, model.K(0, 0), model.K(1, 1),
                model.K(0, 2), model.K(1, 2), msg->d.size());
  }
}

void AimNode::onGimbal(
  const robomini_interfaces::msg::GimbalToVision::ConstSharedPtr msg)
{
  if (!std::isfinite(msg->yaw) || !std::isfinite(msg->pitch) ||
      !std::isfinite(msg->bullet_speed))
  {
    warnThrottled("gimbal_nonfinite", "云台反馈中的 yaw/pitch/bullet_speed 含非有限值，已忽略");
    return;
  }
  GimbalState state;
  state.valid = true;
  state.yaw = msg->yaw;
  state.pitch = msg->pitch;
  state.bullet_speed = msg->bullet_speed;
  state.bullet_count = msg->bullet_count;
  state.q = {msg->q[0], msg->q[1], msg->q[2], msg->q[3]};
  const double qnorm = std::sqrt(state.q[0] * state.q[0] + state.q[1] * state.q[1] +
                                 state.q[2] * state.q[2] + state.q[3] * state.q[3]);
  state.q_valid = std::isfinite(qnorm) && qnorm > 0.5;
  state.stamp = now().seconds();
  gimbal_ = state;
}

bool AimNode::buildAim(const TargetPose3D & target_pose, double theta_observed,
                       double now_sec, double latency_sec,
                       double bullet_speed, AimSolution & out) const
{
  out = AimSolution{};
  if (!gimbal_.valid || !std::isfinite(theta_observed) ||
      !std::isfinite(bullet_speed) || bullet_speed < 0.1)
  {
    return false;
  }

  const double target_omega = hub_tracker_.valid() ? -hub_tracker_.omega() : 0.0;
  if (!std::isfinite(target_omega)) {
    return false;
  }

  GimbalState current = gimbal_;
  current.bullet_speed = bullet_speed;
  cv::Vec3d muzzle = solver_->muzzlePosition(current);
  double flight = 0.15;
  {
    const cv::Vec3d observed = solver_->circlePoint(theta_observed);
    const double horizontal = std::hypot(observed[0] - muzzle[0],
                                         observed[1] - muzzle[1]);
    if (horizontal > 1e-4) {
      flight = clampd(horizontal / bullet_speed, 0.0, 2.0);
    }
  }

  BallisticSolution solution;
  double predicted_theta = theta_observed;
  for (int iteration = 0; iteration < 4; ++iteration) {
    predicted_theta = theta_observed + target_omega * (flight + latency_sec);
    const cv::Vec3d predicted = solver_->circlePoint(predicted_theta);
    solution = solver_->solveBallistic(muzzle, predicted, bullet_speed);
    if (!solution.valid) {
      return false;
    }
    flight = solution.flight_time;

    // 下一轮使用“实际击发时的云台姿态”对应的枪口位置，
    // 而不是当前实测姿态。
    GimbalState future = gimbal_;
    future.yaw = solution.yaw;
    future.pitch = solution.pitch;
    muzzle = solver_->muzzlePosition(future);
  }

  // 最后再解算一次，使飞行时间、预测角和枪口位姿相互一致。
  predicted_theta = theta_observed + target_omega * (flight + latency_sec);
  solution = solver_->solveBallistic(muzzle,
                                     solver_->circlePoint(predicted_theta),
                                     bullet_speed);
  if (!solution.valid) {
    return false;
  }
  flight = solution.flight_time;

  double yaw_rate = 0.0;
  double pitch_rate = 0.0;
  if (feedforward_enabled_) {
    const double dt = 0.02;
    GimbalState future = gimbal_;
    future.yaw = solution.yaw;
    future.pitch = solution.pitch;
    const cv::Vec3d future_muzzle = solver_->muzzlePosition(future);
    const double theta_next = theta_observed +
      target_omega * (flight + latency_sec + dt);
    const BallisticSolution next = solver_->solveBallistic(
      future_muzzle, solver_->circlePoint(theta_next), bullet_speed);
    if (next.valid) {
      yaw_rate = clampd(wrapPi(next.yaw - solution.yaw) / dt,
                        -max_feedforward_rate_, max_feedforward_rate_);
      pitch_rate = clampd((next.pitch - solution.pitch) / dt,
                          -max_feedforward_rate_, max_feedforward_rate_);
    }
  }

  if (!std::isfinite(yaw_rate) || !std::isfinite(pitch_rate)) {
    return false;
  }

  out.valid = true;
  out.reachable = solution.reachable;
  out.pnp_ok = target_pose.pnp_ok;
  out.yaw = solution.yaw;
  out.pitch = solution.pitch;
  out.yaw_rate = yaw_rate;
  out.pitch_rate = pitch_rate;
  out.flight_time = flight;
  out.latency_sec = latency_sec;
  out.target_omega = target_omega;
  out.stamp_sec = now_sec;
  out.predicted_position = solver_->circlePoint(predicted_theta);
  return true;
}

bool AimNode::buildSearchAim(double & yaw, double & pitch) const
{
  if (!gimbal_.valid) {
    return false;
  }
  GimbalState future = gimbal_;
  const cv::Vec3d scan_point = solver_->geometry().rune_axis;
  // 相机偏离俯仰轴，因此让相机光轴穿过机关中心所需的云台姿态
  // 是一个小型不动点迭代。
  for (int iteration = 0; iteration < 4; ++iteration) {
    const cv::Vec3d camera = solver_->cameraPosition(future);
    if (!solver_->solveDirect(camera, scan_point, future.yaw, future.pitch)) {
      return false;
    }
  }
  if (!std::isfinite(future.yaw) || !std::isfinite(future.pitch)) {
    return false;
  }
  yaw = future.yaw;
  pitch = future.pitch;
  return true;
}

void AimNode::onImage(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  cv::Mat bgr;
  if (!imageToBgr(*msg, bgr)) {
    warnThrottled("image_encoding",
                  "图像消息为空或编码不受支持（应为 rgb8/bgr8/mono8），已忽略该帧");
    return;
  }

  const double now_sec = now().seconds();
  if (last_callback_time_sec_ >= 0.0 && now_sec + 1.0 < last_callback_time_sec_) {
    // 仿真复位或时钟源切换：所有依赖时间戳的状态都要重置，
    // 避免日志和冷却计时停留在过去。
    hub_tracker_.reset();
    fps_window_start_sec_ = -1.0;
    fps_frame_count_ = 0;
    last_annotated_publish_sec_ = -1.0;
    last_status_log_sec_ = -1.0;
    last_warn_sec_.clear();
    last_fire_sec_ = -1.0;
    has_fired_ = false;
    searching_ = false;
    search_stamp_sec_ = -1.0;
    last_pending_seen_sec_ = -1.0;
    first_image_sec_ = now_sec;
    pending_visible_last_frame_ = false;
    pending_tracking_since_sec_ = -1.0;
    warnThrottled("time_rewind", "节点时间回退，已重置计时状态");
  }
  last_callback_time_sec_ = now_sec;
  if (first_image_sec_ < 0.0) {
    first_image_sec_ = now_sec;
  }

  double stamp_sec = now_sec;
  if (msg->header.stamp.sec != 0 || msg->header.stamp.nanosec != 0) {
    stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
  }
  double image_time = stamp_sec;
  if (std::abs(stamp_sec - now_sec) > 0.5) {
    // 未启用 use_sim_time（或时钟未对齐）。混用两个时间源会破坏
    // 速度/时延估计，因此统一改用节点时钟。
    image_time = now_sec;
    warnThrottled("image_clock",
                  "图像时间戳与节点时钟相差超过 0.5 s，已改用节点时钟。"
                  "仿真时请以 use_sim_time:=true 启动。");
  }

  if (fps_window_start_sec_ < 0.0) {
    fps_window_start_sec_ = now_sec;
    fps_frame_count_ = 0;
  }
  ++fps_frame_count_;
  const double fps_elapsed = now_sec - fps_window_start_sec_;
  if (fps_elapsed >= 0.5) {
    fps_ = static_cast<double>(fps_frame_count_) / fps_elapsed;
    fps_window_start_sec_ = now_sec;
    fps_frame_count_ = 0;
  }

  const auto detect_start = std::chrono::steady_clock::now();
  const std::vector<TargetDetection> detections = detector_->detect(bgr);
  const double detection_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - detect_start).count();

  const bool gimbal_fresh = gimbal_.valid &&
    (now_sec - gimbal_.stamp) <= gimbal_feedback_timeout_sec_;

  CameraPose camera_pose;
  const bool camera_pose_ok = gimbal_fresh &&
    solver_->cameraPose(gimbal_, use_imu_orientation_, camera_pose);
  const bool geometry_ok = camera_pose_ok && camera_model_.valid;

  std::vector<TargetPose3D> target_poses(detections.size());
  std::vector<double> observed_angles;
  observed_angles.reserve(detections.size());
  if (geometry_ok) {
    for (std::size_t i = 0; i < detections.size(); ++i) {
      const TargetDetection & det = detections[i];
      cv::Vec3d raw;
      if (!solver_->planeIntersection(camera_pose, camera_model_, det.center, raw)) {
        continue;
      }
      cv::Vec3d snapped;
      double theta = 0.0;
      if (!solver_->snapToRuneCircle(raw, snapped, &theta)) {
        continue;
      }
      TargetPose3D pose;
      pose.valid = true;
      pose.position = snapped;
      pose.theta = theta;

      if (det.state == TargetState::Pending && pnp_enabled_ && det.bars.size() == 4) {
        TargetPose3D pnp_pose;
        if (solver_->solveTargetPose(det.centers(), camera_pose, camera_model_,
                                     snapped, pnp_pose))
        {
          cv::Vec3d pnp_snapped;
          double pnp_theta = 0.0;
          if (solver_->snapToRuneCircle(pnp_pose.position, pnp_snapped, &pnp_theta) &&
              cv::norm(pnp_snapped - snapped) <= 0.15)
          {
            pose = pnp_pose;
            pose.position = pnp_snapped;
            pose.theta = pnp_theta;
            pose.pnp_ok = true;
            pose.valid = true;
          }
        }
      }
      target_poses[i] = pose;
      observed_angles.push_back(pose.theta);
    }
  }

  // 即使当前待激活靶之后发生切换，也要让转盘角速度保持连续：
  // 五个靶共享同一个模 72° 的转盘相位。
  hub_tracker_.update(observed_angles, image_time);

  int selected = -1;
  double best_score = -std::numeric_limits<double>::max();
  for (std::size_t i = 0; i < detections.size(); ++i) {
    if (detections[i].state != TargetState::Pending || !target_poses[i].valid) {
      continue;
    }
    const double score = static_cast<double>(detections[i].score) +
      (target_poses[i].pnp_ok ? 0.05 : 0.0);
    if (score > best_score) {
      best_score = score;
      selected = static_cast<int>(i);
    }
  }

  if (selected >= 0) {
    if (!pending_visible_last_frame_) {
      pending_tracking_since_sec_ = now_sec;
    }
    pending_visible_last_frame_ = true;
  } else {
    pending_visible_last_frame_ = false;
    pending_tracking_since_sec_ = -1.0;
  }

  aim_ = AimSolution{};
  if (selected >= 0 && geometry_ok) {
    const double bullet_speed = (gimbal_.bullet_speed > 0.1 &&
                                 std::isfinite(gimbal_.bullet_speed))
      ? gimbal_.bullet_speed : default_bullet_speed_;
    const double capture_latency = clampd(now_sec - image_time, 0.0, 0.20);
    const double latency = capture_latency + std::max(0.0, latency_compensation_sec_);
    buildAim(target_poses[static_cast<std::size_t>(selected)],
             target_poses[static_cast<std::size_t>(selected)].theta,
             now_sec, latency, bullet_speed, aim_);
  }

  // 如果短时间内看不到待激活靶（启动、刚命中或阶段切换），就把相机
  // 转向机关中心。此时五个靶都能落入相机的垂直视场，从而在云台仍
  // 停在旧目标上时，重新捕获原本在画面外的待激活靶。
  searching_ = false;
  if (selected >= 0) {
    last_pending_seen_sec_ = now_sec;
  } else if (control_enabled_ && geometry_ok) {
    const double reference = last_pending_seen_sec_ >= 0.0
      ? last_pending_seen_sec_ : first_image_sec_;
    if (reference >= 0.0 && (now_sec - reference) >= search_delay_sec_) {
      double search_yaw = 0.0;
      double search_pitch = 0.0;
      if (buildSearchAim(search_yaw, search_pitch)) {
        searching_ = true;
        search_yaw_ = search_yaw;
        search_pitch_ = search_pitch;
        search_stamp_sec_ = now_sec;
      }
    }
  }

  double err_yaw_deg = 0.0;
  double err_pitch_deg = 0.0;
  const FireDecision fire_decision = evaluateFire(now_sec, err_yaw_deg,
                                                 err_pitch_deg);

  const bool publish_needed = annotated_pub_->get_subscription_count() > 0;
  const bool need_annotation = show_window_ || publish_needed;

  OverlayInfo overlay;
  overlay.side = side_;
  overlay.fps = fps_;
  overlay.camera_info_valid = camera_info_valid_;
  overlay.gimbal_valid = gimbal_fresh;
  overlay.control_enabled = control_enabled_;
  overlay.fire_enabled = fire_enabled_;
  overlay.aim_valid = aim_.valid;
  overlay.aim_reachable = aim_.reachable;
  overlay.pnp_ok = aim_.pnp_ok;
  overlay.fire_ready = fire_decision == FireDecision::Ready;
  overlay.hub_velocity_valid = hub_tracker_.valid();
  overlay.searching = searching_;
  overlay.selected = selected;
  overlay.detections = &detections;
  overlay.gimbal_yaw = gimbal_.yaw;
  overlay.gimbal_pitch = gimbal_.pitch;
  overlay.bullet_speed = gimbal_.bullet_speed;
  overlay.aim_yaw = aim_.yaw;
  overlay.aim_pitch = aim_.pitch;
  overlay.err_yaw_deg = err_yaw_deg;
  overlay.err_pitch_deg = err_pitch_deg;
  overlay.target_omega = aim_.target_omega;
  overlay.flight_time = aim_.flight_time;
  overlay.latency_sec = aim_.latency_sec;
  overlay.detection_ms = detection_ms;
  overlay.principal_point = cv::Point2f(
    static_cast<float>(camera_model_.K(0, 2)),
    static_cast<float>(camera_model_.K(1, 2)));
  overlay.target_position = aim_.predicted_position;
  overlay.fire_status = fireDecisionName(fire_decision);

  if (need_annotation) {
    cv::Mat annotated = bgr.clone();
    drawOverlay(annotated, overlay);
    if (publish_needed) {
      publishAnnotated(annotated, *msg, now_sec);
    }
    if (show_window_) {
      showFrame(annotated);
    }
  }

  logPeriodic(overlay, now_sec);
}

AimNode::FireDecision AimNode::evaluateFire(double now_sec, double & err_yaw_deg,
                                           double & err_pitch_deg) const
{
  err_yaw_deg = 0.0;
  err_pitch_deg = 0.0;
  if (aim_.valid && gimbal_.valid) {
    err_yaw_deg = radToDeg(wrapPi(aim_.yaw - gimbal_.yaw));
    err_pitch_deg = radToDeg(aim_.pitch - gimbal_.pitch);
  }
  if (!control_enabled_) {
    return FireDecision::ControlOff;
  }
  if (!fire_enabled_) {
    return FireDecision::FireOff;
  }
  if (!aim_.valid) {
    return searching_ ? FireDecision::Searching : FireDecision::NoTarget;
  }
  if (now_sec < aim_.stamp_sec ||
      (now_sec - aim_.stamp_sec) > max_aim_age_sec_)
  {
    return FireDecision::Stale;
  }
  if (pending_tracking_since_sec_ < 0.0 || now_sec < pending_tracking_since_sec_ ||
      (now_sec - pending_tracking_since_sec_) < fire_arm_delay_sec_)
  {
    return FireDecision::Acquiring;
  }
  if (!aim_.reachable) {
    return FireDecision::Unreachable;
  }
  if (!gimbal_.valid || (now_sec - gimbal_.stamp) > gimbal_feedback_timeout_sec_) {
    return FireDecision::NoFeedback;
  }
  if (std::abs(err_yaw_deg) > fire_tolerance_deg_ ||
      std::abs(err_pitch_deg) > fire_tolerance_deg_)
  {
    return FireDecision::OffTarget;
  }
  if (has_fired_ && now_sec >= last_fire_sec_ &&
      (now_sec - last_fire_sec_) < fire_cooldown_sec_)
  {
    return FireDecision::Cooldown;
  }
  return FireDecision::Ready;
}

const char * AimNode::fireDecisionName(FireDecision decision)
{
  switch (decision) {
    case FireDecision::Ready: return "READY";
    case FireDecision::ControlOff: return "CONTROL OFF";
    case FireDecision::FireOff: return "FIRE OFF";
    case FireDecision::NoTarget: return "NO TARGET";
    case FireDecision::Stale: return "AIM STALE";
    case FireDecision::Unreachable: return "OUT OF RANGE";
    case FireDecision::NoFeedback: return "WAIT FEEDBACK";
    case FireDecision::OffTarget: return "SLEWING";
    case FireDecision::Cooldown: return "COOLDOWN";
    case FireDecision::Searching: return "SEARCH";
    case FireDecision::Acquiring: return "ACQUIRING";
  }
  return "UNKNOWN";
}

void AimNode::onControlTimer()
{
  if (!control_enabled_) {
    return;
  }
  const double now_sec = now().seconds();
  robomini_interfaces::msg::VisionToGimbal cmd;
  cmd.mode = 0;

  if (aim_.valid && now_sec >= aim_.stamp_sec &&
      (now_sec - aim_.stamp_sec) <= max_aim_age_sec_)
  {
    cmd.mode = 1;
    cmd.yaw = aim_.yaw;
    cmd.pitch = aim_.pitch;
    cmd.yaw_vel = feedforward_enabled_ ? aim_.yaw_rate : 0.0;
    cmd.pitch_vel = feedforward_enabled_ ? aim_.pitch_rate : 0.0;
    cmd.yaw_acc = 0.0;
    cmd.pitch_acc = 0.0;

    double err_yaw_deg = 0.0;
    double err_pitch_deg = 0.0;
    const FireDecision decision = evaluateFire(now_sec, err_yaw_deg, err_pitch_deg);
    if (decision == FireDecision::Ready) {
      cmd.mode = 2;
      has_fired_ = true;
      last_fire_sec_ = now_sec;
      RCLCPP_INFO(get_logger(),
                  "发射：瞄准 yaw=%.2f 度，pitch=%.2f 度；误差 yaw=%.2f 度，"
                  "pitch=%.2f 度；飞行时间=%.3f s；提前角速度=%.2f 度/秒",
                  radToDeg(aim_.yaw), radToDeg(aim_.pitch), err_yaw_deg,
                  err_pitch_deg, aim_.flight_time, radToDeg(aim_.target_omega));
    }
  } else if (searching_ && now_sec >= search_stamp_sec_ &&
             (now_sec - search_stamp_sec_) <= max_aim_age_sec_)
  {
    // 搜索时只把相机转向机关中心，绝不发射。
    cmd.mode = 1;
    cmd.yaw = search_yaw_;
    cmd.pitch = search_pitch_;
    cmd.yaw_vel = 0.0;
    cmd.pitch_vel = 0.0;
    cmd.yaw_acc = 0.0;
    cmd.pitch_acc = 0.0;
  }
  command_pub_->publish(cmd);
}

void AimNode::publishAnnotated(const cv::Mat & bgr,
                               const sensor_msgs::msg::Image & source_image,
                               double now_sec)
{
  if (annotated_publish_rate_hz_ <= 0.0) {
    return;
  }
  if (last_annotated_publish_sec_ >= 0.0 &&
      now_sec >= last_annotated_publish_sec_ &&
      (now_sec - last_annotated_publish_sec_) < 1.0 / annotated_publish_rate_hz_)
  {
    return;
  }
  last_annotated_publish_sec_ = now_sec;

  cv::Mat rgb;
  cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
  if (!rgb.isContinuous()) {
    rgb = rgb.clone();
  }

  sensor_msgs::msg::Image out;
  out.header = source_image.header;
  out.height = static_cast<std::uint32_t>(rgb.rows);
  out.width = static_cast<std::uint32_t>(rgb.cols);
  out.encoding = "rgb8";
  out.is_bigendian = 0;
  out.step = static_cast<std::uint32_t>(rgb.cols * 3);
  const std::size_t bytes = static_cast<std::size_t>(out.step) * out.height;
  out.data.resize(bytes);
  std::memcpy(out.data.data(), rgb.data, bytes);
  annotated_pub_->publish(out);
}

void AimNode::showFrame(const cv::Mat & bgr)
{
  if (display_failed_) {
    return;
  }
  try {
    if (!display_ready_) {
      cv::namedWindow(window_name_, cv::WINDOW_NORMAL);
      cv::resizeWindow(window_name_, 1280, 720);
      display_ready_ = true;
    }
    cv::imshow(window_name_, bgr);
    cv::waitKey(1);
  } catch (const cv::Exception & error) {
    display_failed_ = true;
    show_window_ = false;
    warnThrottled("display",
                  std::string("OpenCV 显示窗口失败（") + error.what() +
                  "），请改用 /aim/annotated 查看标注画面");
  }
}

void AimNode::warnThrottled(const std::string & key, const std::string & text,
                            double period_sec)
{
  const double now_sec = now().seconds();
  const auto it = last_warn_sec_.find(key);
  if (it != last_warn_sec_.end() && now_sec >= it->second &&
      (now_sec - it->second) < period_sec)
  {
    return;
  }
  last_warn_sec_[key] = now_sec;
  RCLCPP_WARN(get_logger(), "%s", text.c_str());
}

void AimNode::logPeriodic(const OverlayInfo & info, double now_sec)
{
  const double period = aim_.valid ? 1.0 : 2.0;
  if (last_status_log_sec_ >= 0.0 && now_sec >= last_status_log_sec_ &&
      (now_sec - last_status_log_sec_) < period)
  {
    return;
  }
  last_status_log_sec_ = now_sec;

  int pending_count = 0;
  int active_count = 0;
  if (info.detections != nullptr) {
    for (const auto & det : *info.detections) {
      if (det.state == TargetState::Pending) {
        ++pending_count;
      } else if (det.state == TargetState::Active) {
        ++active_count;
      }
    }
  }
  std::ostringstream ss;
  ss << "帧率=" << std::fixed << std::setprecision(1) << info.fps
     << " 待激活=" << pending_count << " 已激活=" << active_count
     << " | 云台=(" << formatDouble(radToDeg(gimbal_.yaw)) << ", "
     << formatDouble(radToDeg(gimbal_.pitch)) << ")度"
     << " | 发射=" << info.fire_status;
  if (aim_.valid) {
    ss << " | 瞄准=(" << formatDouble(radToDeg(aim_.yaw)) << ", "
       << formatDouble(radToDeg(aim_.pitch)) << ")度"
       << " 误差=(" << formatDouble(info.err_yaw_deg) << ", "
       << formatDouble(info.err_pitch_deg) << ")度"
       << " 目标=(" << formatDouble(aim_.predicted_position[0], 3) << ", "
       << formatDouble(aim_.predicted_position[1], 3) << ", "
       << formatDouble(aim_.predicted_position[2], 3) << ")m"
       << " PnP=" << (aim_.pnp_ok ? "成功" : "回退")
       << " 角速度=" << formatDouble(radToDeg(aim_.target_omega)) << "度/秒";
  }
  RCLCPP_INFO(get_logger(), "%s", ss.str().c_str());
}

}  // 命名空间 robomini_vision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<robomini_vision::AimNode>();
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("aim_node"), "致命错误：%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
