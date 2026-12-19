#pragma once

#include <opencv2/core.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace robomini_vision
{

constexpr double kPi = 3.14159265358979323846;

inline double degToRad(double deg) { return deg * kPi / 180.0; }
inline double radToDeg(double rad) { return rad * 180.0 / kPi; }

inline double clampd(double value, double lo, double hi)
{
  return value < lo ? lo : (value > hi ? hi : value);
}

/// 将角度归一化到 (-π, π]。
inline double wrapPi(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

/// 单个能量机关靶的灯态，与仿真的 target_states 编码一致：
/// 0 = 未点亮（off），1 = 待激活（pending，唯一有效目标），2 = 已激活（active）。
enum class TargetState : std::uint8_t
{
  Off = 0,
  Pending = 1,
  Active = 2,
};

inline const char * targetStateName(TargetState state)
{
  switch (state) {
    case TargetState::Pending: return "PENDING";
    case TargetState::Active: return "ACTIVE";
    case TargetState::Off: default: return "OFF";
  }
}

struct DetectorParams
{
  /// OpenCV 色相区间 [0, 179]（单位：度）。红方拆分为两段。
  std::vector<std::pair<int, int>> hue_ranges{{95, 135}};
  int sat_min = 100;
  int sat_max = 255;
  int val_min = 130;
  int val_max = 255;

  /// 灯条面积上下限，以 1280×720 为基准，并随图像分辨率缩放。
  double min_bar_area = 35.0;
  double max_bar_area = 3500.0;
  double min_bar_aspect = 1.25;   // 长边 / 短边
  double max_bar_aspect = 6.0;
  double min_bar_fill = 0.40;     // 轮廓面积 / minAreaRect 面积

  /// 空间聚类阈值 = 系数 × sqrt(灯条面积中位数)，并做钳位。
  double cluster_eps_factor = 3.6;
  double min_cluster_eps_px = 14.0;
  double max_cluster_eps_px = 90.0;

  /// 单靶的四根（或两根）灯条都位于从靶心出发的径向射线上。
  /// 灯条长轴不满足径向关系的簇将被剔除。
  double max_bar_axis_error_deg = 40.0;

  double reference_width = 1280.0;
  double reference_height = 720.0;
  bool apply_morphology = true;
};

struct TargetBar
{
  cv::Point2f center{};
  /// 灯条长边方向的单位向量，正负方向无关。
  cv::Point2f axis{1.0f, 0.0f};
  float length = 0.0f;
  float thickness = 0.0f;
  float area = 0.0f;
  cv::Rect bbox{};
};

struct TargetDetection
{
  TargetState state = TargetState::Off;
  /// 所有灯条质心的平均值。待激活与已激活图案下，它就是靶板中心
  /// （与仿真的靶心定义一致）。
  cv::Point2f center{};
  /// 整个 195 mm 靶板的估计半径（像素）。
  float radius_px = 0.0f;
  /// 启发式质量分数；一帧中有效的待激活靶通常得分最高。
  float score = 0.0f;
  std::vector<TargetBar> bars;

  std::vector<cv::Point2f> centers() const
  {
    std::vector<cv::Point2f> out;
    out.reserve(bars.size());
    for (const auto & bar : bars) {
      out.push_back(bar.center);
    }
    return out;
  }
};

/// ROBOMINI 场地单侧的固定几何，取值与
/// ros2_ws/src/robomini_sim/robomini_sim/geometry.py 及 SDF 资源一致。
struct RuneGeometry
{
  std::string side = "blue";
  double base_yaw = 0.0;                 // 云台模型在世界系中的偏航角
  cv::Vec3d base_position{0.0, -2.07, 0.31};
  cv::Vec3d rune_axis{0.0, -0.116, 0.928};
  double target_radius = 0.35;
  cv::Vec2d forward{0.0, 1.0};           // 云台 yaw=0 时枪管的 XY 朝向
  cv::Vec3d plate_normal{0.0, -1.0, 0.0};  // 靶面法向，指向本方发射架
  std::array<double, 5> target_base_angles{{0.0, 0.0, 0.0, 0.0, 0.0}};

  static RuneGeometry forSide(const std::string & side);
  cv::Vec3d circlePoint(double theta) const;
};

/// 相机安装参数，取自 assets/models/launcher/model.sdf。
struct CameraExtrinsics
{
  /// 俯仰关节相对云台基座原点的高度：偏航关节在 0.040 m 处，
  /// 俯仰关节再高 0.145 m。
  double pitch_axis_height = 0.185;
  /// 相机传感器原点相对俯仰关节的位置，在俯仰连杆坐标系内。
  cv::Vec3d camera_offset{0.0, 0.036, 0.075};
  /// 子弹发射点相对俯仰关节的位置：muzzle_link 的 y=0.095，
  /// 再加仿真插件中 0.025 m 的枪口偏移。
  cv::Vec3d muzzle_offset{0.0, 0.120, 0.0};
};

struct CameraModel
{
  int width = 0;
  int height = 0;
  cv::Matx33d K = cv::Matx33d::eye();
  cv::Mat dist;          // 1×N，CV_64F（默认零畸变）
  bool has_distortion = false;
  bool valid = false;

  static CameraModel fallback(int width, int height, double hfov_deg);
  /// 像素坐标 → 归一化相机射线（z = 1），有畸变时先去畸变。
  cv::Vec3d pixelToNormalized(double u, double v) const;
};

struct GimbalState
{
  bool valid = false;
  double yaw = 0.0;
  double pitch = 0.0;
  double bullet_speed = 12.0;
  std::uint16_t bullet_count = 0;
  /// IMU 姿态四元数，顺序 w, x, y, z；仿真上报的是俯仰连杆相对世界的姿态。
  std::array<double, 4> q{{1.0, 0.0, 0.0, 0.0}};
  bool q_valid = false;
  /// 节点时钟收到消息的时间（秒）。
  double stamp = 0.0;
};

struct CameraPose
{
  bool valid = false;
  /// 光学系在世界系中的姿态与原点；光学系：z 向前、x 向右、y 向下。
  cv::Matx33d R_world_camera = cv::Matx33d::eye();
  cv::Vec3d position_world{0.0, 0.0, 0.0};
};

struct TargetPose3D
{
  bool valid = false;
  bool pnp_ok = false;
  cv::Vec3d position{0.0, 0.0, 0.0};   // 世界系中的靶板中心，已约束到靶圆
  double theta = 0.0;                 // 靶心极角：atan2(z - axis.z, x - axis.x)
  double reprojection_error = 0.0;    // PnP 重投影均方根误差（像素）
  cv::Matx33d R_world_target = cv::Matx33d::eye();
};

struct BallisticSolution
{
  bool valid = false;
  bool reachable = false;
  bool yaw_clamped = false;
  bool pitch_clamped = false;
  double yaw = 0.0;
  double pitch = 0.0;
  double flight_time = 0.0;
};

}  // 命名空间 robomini_vision
