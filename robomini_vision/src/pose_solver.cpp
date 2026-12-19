#include "robomini_vision/pose_solver.hpp"

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace robomini_vision
{
namespace
{

constexpr double kGravity = 9.81;
constexpr double kYawLimit = kPi / 2.0;
constexpr double kPitchMin = -10.0 * kPi / 180.0;
constexpr double kPitchMax = 45.0 * kPi / 180.0;

// 从俯仰连杆系（炮管 +Y、向上 +Z）到标准光学系
// （z 向前、x 向右、y 向下）的旋转。各列是光学轴在连杆系中的方向。
const cv::Matx33d kLinkToOptical(
  1.0, 0.0, 0.0,
  0.0, 0.0, 1.0,
  0.0, -1.0, 0.0);

cv::Matx33d rotationZ(double angle)
{
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  return cv::Matx33d(c, -s, 0.0,
                     s, c, 0.0,
                     0.0, 0.0, 1.0);
}

cv::Matx33d rotationX(double angle)
{
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  return cv::Matx33d(1.0, 0.0, 0.0,
                     0.0, c, -s,
                     0.0, s, c);
}

cv::Matx33d rotationFromQuaternion(double w, double x, double y, double z)
{
  const double n = std::sqrt(w * w + x * x + y * y + z * z);
  if (n < 1e-9) {
    return cv::Matx33d::eye();
  }
  w /= n;
  x /= n;
  y /= n;
  z /= n;
  return cv::Matx33d(
    1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
    2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
    2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y));
}

bool allFinite(const cv::Vec3d & v)
{
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

}  // 匿名命名空间

RuneGeometry RuneGeometry::forSide(const std::string & side)
{
  RuneGeometry g;
  g.side = side;
  g.target_radius = 0.35;
  if (side == "blue") {
    g.base_yaw = 0.0;
    g.base_position = cv::Vec3d(0.0, -2.07, 0.31);
    g.rune_axis = cv::Vec3d(0.0, -0.116, 0.928);
    g.forward = cv::Vec2d(0.0, 1.0);
    g.plate_normal = cv::Vec3d(0.0, -1.0, 0.0);
    g.target_base_angles = {{degToRad(-121.504), degToRad(-49.504),
                             degToRad(22.496), degToRad(94.496),
                             degToRad(166.496)}};
  } else if (side == "red") {
    g.base_yaw = kPi;
    g.base_position = cv::Vec3d(0.0, 2.07, 0.31);
    g.rune_axis = cv::Vec3d(0.0, 0.116, 0.928);
    g.forward = cv::Vec2d(0.0, -1.0);
    g.plate_normal = cv::Vec3d(0.0, 1.0, 0.0);
    g.target_base_angles = {{degToRad(-157.504), degToRad(-85.504),
                             degToRad(-13.504), degToRad(58.496),
                             degToRad(130.496)}};
  } else {
    throw std::invalid_argument("RuneGeometry::forSide：side 必须是“blue”或“red”，收到“" +
                                side + "”");
  }
  return g;
}

cv::Vec3d RuneGeometry::circlePoint(double theta) const
{
  return cv::Vec3d(rune_axis[0] + target_radius * std::cos(theta),
                   rune_axis[1],
                   rune_axis[2] + target_radius * std::sin(theta));
}

CameraModel CameraModel::fallback(int width, int height, double hfov_deg)
{
  CameraModel model;
  model.width = width;
  model.height = height;
  const double fx = 0.5 * static_cast<double>(width) /
    std::tan(degToRad(hfov_deg) * 0.5);
  model.K = cv::Matx33d(fx, 0.0, 0.5 * static_cast<double>(width),
                        0.0, fx, 0.5 * static_cast<double>(height),
                        0.0, 0.0, 1.0);
  model.dist = cv::Mat::zeros(1, 5, CV_64F);
  model.has_distortion = false;
  model.valid = width > 0 && height > 0 && std::isfinite(fx) && fx > 1.0;
  return model;
}

cv::Vec3d CameraModel::pixelToNormalized(double u, double v) const
{
  if (!valid) {
    return cv::Vec3d(0.0, 0.0, 1.0);
  }
  if (has_distortion) {
    std::vector<cv::Point2d> src{cv::Point2d(u, v)};
    std::vector<cv::Point2d> dst;
    cv::undistortPoints(src, dst, K, dist);
    if (!dst.empty()) {
      return cv::Vec3d(dst[0].x, dst[0].y, 1.0);
    }
  }
  return cv::Vec3d((u - K(0, 2)) / K(0, 0),
                   (v - K(1, 2)) / K(1, 1),
                   1.0);
}

PoseSolver::PoseSolver(const RuneGeometry & geometry,
                       const CameraExtrinsics & extrinsics,
                       double pnp_square_radius)
: geometry_(geometry),
  extrinsics_(extrinsics),
  pnp_square_radius_(pnp_square_radius)
{
}

cv::Vec3d PoseSolver::cameraPosition(const GimbalState & gimbal) const
{
  const cv::Matx33d yaw_rotation = rotationZ(geometry_.base_yaw + gimbal.yaw);
  const cv::Matx33d pitch_rotation = rotationX(gimbal.pitch);
  const cv::Vec3d joint_origin = geometry_.base_position +
    cv::Vec3d(0.0, 0.0, extrinsics_.pitch_axis_height);
  return joint_origin + yaw_rotation * (pitch_rotation * extrinsics_.camera_offset);
}

cv::Vec3d PoseSolver::muzzlePosition(const GimbalState & gimbal) const
{
  const cv::Matx33d yaw_rotation = rotationZ(geometry_.base_yaw + gimbal.yaw);
  const cv::Matx33d pitch_rotation = rotationX(gimbal.pitch);
  const cv::Vec3d joint_origin = geometry_.base_position +
    cv::Vec3d(0.0, 0.0, extrinsics_.pitch_axis_height);
  return joint_origin + yaw_rotation * (pitch_rotation * extrinsics_.muzzle_offset);
}

cv::Vec3d PoseSolver::circlePoint(double theta) const
{
  return geometry_.circlePoint(theta);
}

bool PoseSolver::cameraPose(const GimbalState & gimbal, bool use_imu_orientation,
                            CameraPose & out) const
{
  out = CameraPose{};
  if (!gimbal.valid) {
    return false;
  }
  if (!std::isfinite(gimbal.yaw) || !std::isfinite(gimbal.pitch)) {
    return false;
  }

  const cv::Matx33d kinematic = rotationZ(geometry_.base_yaw + gimbal.yaw) *
    rotationX(gimbal.pitch);

  cv::Matx33d link_orientation = kinematic;
  if (use_imu_orientation && gimbal.q_valid) {
    const auto & q = gimbal.q;
    const double norm = std::sqrt(q[0] * q[0] + q[1] * q[1] +
                                  q[2] * q[2] + q[3] * q[3]);
    if (std::isfinite(norm) && norm > 0.1) {
      const cv::Matx33d from_imu = rotationFromQuaternion(q[0], q[1], q[2], q[3]);
      const cv::Matx33d relative = from_imu.t() * kinematic;
      const double cosine = clampd(
        (relative(0, 0) + relative(1, 1) + relative(2, 2) - 1.0) * 0.5,
        -1.0, 1.0);
      const double angle = std::acos(cosine);
      // IMU 姿态与运动学兜底应描述同一个俯仰连杆。差异过大说明 IMU
      // 坐标系或约定与预期不符（例如红方某条兜底四元数没有带 180°
      // 基座偏航），此时改用运动学姿态。
      if (angle < degToRad(10.0)) {
        link_orientation = from_imu;
      }
    }
  }

  out.R_world_camera = link_orientation * kLinkToOptical;
  out.position_world = cameraPosition(gimbal);
  out.valid = allFinite(out.position_world);
  return out.valid;
}

bool PoseSolver::planeIntersection(const CameraPose & camera,
                                   const CameraModel & model,
                                   const cv::Point2f & pixel,
                                   cv::Vec3d & out) const
{
  if (!camera.valid || !model.valid) {
    return false;
  }
  const cv::Vec3d ray_camera = model.pixelToNormalized(pixel.x, pixel.y);
  const cv::Vec3d ray_world = camera.R_world_camera * ray_camera;
  if (std::abs(ray_world[1]) < 1e-6) {
    return false;
  }
  const double lambda = (geometry_.rune_axis[1] - camera.position_world[1]) /
    ray_world[1];
  if (!std::isfinite(lambda) || lambda < 0.05 || lambda > 50.0) {
    return false;
  }
  out = camera.position_world + lambda * ray_world;
  return allFinite(out);
}

bool PoseSolver::snapToRuneCircle(const cv::Vec3d & point, cv::Vec3d & out,
                                  double * theta) const
{
  if (!allFinite(point)) {
    return false;
  }
  const double dx = point[0] - geometry_.rune_axis[0];
  const double dz = point[2] - geometry_.rune_axis[2];
  const double radius = std::hypot(dx, dz);
  if (radius < 1e-4 ||
      std::abs(radius - geometry_.target_radius) > 0.25)
  {
    return false;
  }
  const double angle = std::atan2(dz, dx);
  out = geometry_.circlePoint(angle);
  if (theta != nullptr) {
    *theta = angle;
  }
  return true;
}

bool PoseSolver::solveTargetPose(const std::vector<cv::Point2f> & bar_centers,
                                 const CameraPose & camera,
                                 const CameraModel & model,
                                 const cv::Vec3d & prior,
                                 TargetPose3D & out) const
{
  out = TargetPose3D{};
  if (!camera.valid || !model.valid || bar_centers.size() != 4) {
    return false;
  }
  for (const auto & p : bar_centers) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      return false;
    }
  }

  // 在 y 轴向上的图像坐标系中，把像点按逆时针排序
  // （图像 y 轴向下，所以取负号）。顺序只差一个循环移位：
  // 物点是正方形，任意移位只会让平面内位姿旋转 90°，
  // 不会改变中心平移。
  cv::Point2f mean(0.0f, 0.0f);
  for (const auto & p : bar_centers) {
    mean += p;
  }
  mean *= 0.25f;
  std::vector<int> order{0, 1, 2, 3};
  std::sort(order.begin(), order.end(), [&](int a, int b) {
    const double aa = std::atan2(-(bar_centers[static_cast<std::size_t>(a)].y - mean.y),
                                 bar_centers[static_cast<std::size_t>(a)].x - mean.x);
    const double ab = std::atan2(-(bar_centers[static_cast<std::size_t>(b)].y - mean.y),
                                 bar_centers[static_cast<std::size_t>(b)].x - mean.x);
    return aa < ab;
  });

  std::vector<cv::Point2f> image_points;
  image_points.reserve(4);
  for (int idx : order) {
    image_points.push_back(bar_centers[static_cast<std::size_t>(idx)]);
  }

  const double h = pnp_square_radius_ / std::sqrt(2.0);
  const std::vector<cv::Point3f> object_points{
    cv::Point3f(static_cast<float>(h), static_cast<float>(h), 0.0f),
    cv::Point3f(static_cast<float>(-h), static_cast<float>(h), 0.0f),
    cv::Point3f(static_cast<float>(-h), static_cast<float>(-h), 0.0f),
    cv::Point3f(static_cast<float>(h), static_cast<float>(-h), 0.0f)};

  std::vector<cv::Mat> rvecs;
  std::vector<cv::Mat> tvecs;
  try {
    cv::solvePnPGeneric(object_points, image_points, cv::Mat(model.K), model.dist,
                        rvecs, tvecs, false, cv::SOLVEPNP_IPPE);
  } catch (const cv::Exception &) {
    return false;
  }
  if (rvecs.empty() || rvecs.size() != tvecs.size()) {
    return false;
  }

  double best_cost = std::numeric_limits<double>::max();
  bool found = false;
  TargetPose3D best;
  for (std::size_t i = 0; i < rvecs.size(); ++i) {
    if (tvecs[i].total() != 3) {
      continue;
    }
    cv::Mat rotation_camera;
    try {
      cv::Rodrigues(rvecs[i], rotation_camera);
    } catch (const cv::Exception &) {
      continue;
    }
    cv::Matx33d R_camera_target;
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        R_camera_target(r, c) = rotation_camera.at<double>(r, c);
      }
    }
    const cv::Vec3d t_camera(tvecs[i].at<double>(0),
                             tvecs[i].at<double>(1),
                             tvecs[i].at<double>(2));
    if (!allFinite(t_camera) || t_camera[2] < 0.05) {
      continue;
    }

    const cv::Vec3d center_world = camera.position_world +
      camera.R_world_camera * t_camera;
    if (!allFinite(center_world)) {
      continue;
    }
    const cv::Matx33d R_world_target = camera.R_world_camera * R_camera_target;
    const cv::Vec3d normal_world = R_world_target * cv::Vec3d(0.0, 0.0, 1.0);
    const double normal_dot = normal_world.dot(geometry_.plate_normal);

    const double plane_error = std::abs(center_world[1] - geometry_.rune_axis[1]);
    const double dx = center_world[0] - geometry_.rune_axis[0];
    const double dz = center_world[2] - geometry_.rune_axis[2];
    const double radial_error = std::abs(std::hypot(dx, dz) -
                                         geometry_.target_radius);
    const double prior_error = cv::norm(center_world - prior);
    if (plane_error > 0.20 || radial_error > 0.20 || prior_error > 0.30) {
      continue;
    }

    // 优先选择：靶面法向朝向发射架、落在已知靶平面/靶圆上，
    // 且与像素射线先验一致的解。
    const double cost = 10.0 * plane_error + 10.0 * radial_error +
      8.0 * prior_error + 0.8 * (1.0 - normal_dot);
    if (cost < best_cost) {
      best_cost = cost;
      best = TargetPose3D{};
      best.valid = true;
      best.pnp_ok = true;
      best.position = center_world;
      best.theta = std::atan2(dz, dx);
      best.R_world_target = R_world_target;
      try {
        std::vector<cv::Point2f> projected;
        cv::projectPoints(object_points, rvecs[i], tvecs[i], cv::Mat(model.K),
                          model.dist, projected);
        double squared = 0.0;
        for (std::size_t j = 0; j < projected.size(); ++j) {
          const cv::Point2f d = projected[j] - image_points[j];
          squared += static_cast<double>(d.x * d.x + d.y * d.y);
        }
        best.reprojection_error = std::sqrt(squared /
                                            static_cast<double>(projected.size()));
      } catch (const cv::Exception &) {
        best.reprojection_error = 0.0;
      }
      found = true;
    }
  }

  if (!found) {
    return false;
  }
  out = best;
  return true;
}

BallisticSolution PoseSolver::solveBallistic(const cv::Vec3d & muzzle,
                                             const cv::Vec3d & target,
                                             double bullet_speed) const
{
  BallisticSolution solution;
  if (!allFinite(muzzle) || !allFinite(target) ||
      !std::isfinite(bullet_speed) || bullet_speed < 0.1)
  {
    return solution;
  }

  const double dx = target[0] - muzzle[0];
  const double dy = target[1] - muzzle[1];
  const double dz = target[2] - muzzle[2];
  const double horizontal = std::hypot(dx, dy);
  if (horizontal < 1e-4) {
    return solution;
  }

  const double fx = geometry_.forward[0];
  const double fy = geometry_.forward[1];
  const double yaw = wrapPi(std::atan2(fx * dy - fy * dx, fx * dx + fy * dy));

  solution.valid = true;
  solution.yaw = yaw;
  if (yaw > kYawLimit || yaw < -kYawLimit) {
    solution.yaw = clampd(yaw, -kYawLimit, kYawLimit);
    solution.yaw_clamped = true;
  }

  auto heightError = [&](double theta) {
    const double c = std::cos(theta);
    return horizontal * std::tan(theta) -
           0.5 * kGravity * horizontal * horizontal /
           (bullet_speed * bullet_speed * c * c) - dz;
  };

  double low = kPitchMin;
  double high = kPitchMax;
  const double f_low = heightError(low);
  const double f_high = heightError(high);
  double pitch = 0.0;
  if (f_low > 0.0) {
    pitch = low;
    solution.pitch_clamped = true;
  } else if (f_high < 0.0) {
    pitch = high;
    solution.pitch_clamped = true;
  } else {
    for (int i = 0; i < 70; ++i) {
      const double mid = 0.5 * (low + high);
      if (heightError(mid) < 0.0) {
        low = mid;
      } else {
        high = mid;
      }
    }
    pitch = 0.5 * (low + high);
  }
  solution.pitch = pitch;
  if (!std::isfinite(solution.pitch) || !std::isfinite(solution.yaw)) {
    return BallisticSolution{};
  }

  const double c = std::cos(pitch);
  if (c < 0.05) {
    return BallisticSolution{};
  }
  solution.flight_time = horizontal / (bullet_speed * c);
  solution.reachable = !solution.yaw_clamped && !solution.pitch_clamped;
  return solution;
}

bool PoseSolver::solveDirect(const cv::Vec3d & origin, const cv::Vec3d & target,
                             double & yaw, double & pitch) const
{
  if (!allFinite(origin) || !allFinite(target)) {
    return false;
  }
  const double dx = target[0] - origin[0];
  const double dy = target[1] - origin[1];
  const double dz = target[2] - origin[2];
  const double horizontal = std::hypot(dx, dy);
  if (horizontal < 1e-6) {
    return false;
  }
  const double fx = geometry_.forward[0];
  const double fy = geometry_.forward[1];
  yaw = clampd(wrapPi(std::atan2(fx * dy - fy * dx, fx * dx + fy * dy)),
               -kYawLimit, kYawLimit);
  pitch = clampd(std::atan2(dz, horizontal), kPitchMin, kPitchMax);
  return std::isfinite(yaw) && std::isfinite(pitch);
}

}  // 命名空间 robomini_vision
