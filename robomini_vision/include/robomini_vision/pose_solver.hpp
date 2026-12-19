#pragma once

#include <opencv2/calib3d.hpp>

#include <vector>

#include "robomini_vision/types.hpp"

namespace robomini_vision
{

/// 几何、PnP 位姿与弹道辅助类。不依赖 ROS，
/// 只使用 OpenCV 完成矩阵运算、去畸变和 solvePnP。
class PoseSolver
{
public:
  PoseSolver(const RuneGeometry & geometry, const CameraExtrinsics & extrinsics,
             double pnp_square_radius = 0.0475);

  const RuneGeometry & geometry() const { return geometry_; }
  const CameraExtrinsics & extrinsics() const { return extrinsics_; }

  /// 相机在世界系中的姿态与原点。当 IMU 四元数与实测 yaw/pitch
  /// 一致时优先采用 IMU；否则回退到运动学姿态
  /// Rz(base_yaw + yaw) * Rx(pitch)。相机位置始终由实测关节角和
  /// SDF 安装偏移计算。
  bool cameraPose(const GimbalState & gimbal, bool use_imu_orientation,
                  CameraPose & out) const;

  /// 将像素射线与靶板平面 y = rune_axis.y 求交。
  bool planeIntersection(const CameraPose & camera, const CameraModel & model,
                         const cv::Point2f & pixel, cv::Vec3d & out) const;

  /// 把点约束到已知的机关圆半径和靶平面 y 上。
  bool snapToRuneCircle(const cv::Vec3d & point, cv::Vec3d & out,
                        double * theta = nullptr) const;

  /// 对 PENDING 靶做 PnP：四个灯条质心位于以靶心为中心、半径
  /// 0.0475 m 的正方形顶点上。物点位于相机光学系的 z=0 平面，使用 IPPE。
  /// \param prior 由 planeIntersection() 得到的近似世界坐标。
  bool solveTargetPose(const std::vector<cv::Point2f> & bar_centers,
                       const CameraPose & camera, const CameraModel & model,
                       const cv::Vec3d & prior, TargetPose3D & out) const;

  cv::Vec3d muzzlePosition(const GimbalState & gimbal) const;
  cv::Vec3d cameraPosition(const GimbalState & gimbal) const;
  cv::Vec3d circlePoint(double theta) const;

  /// 计算从枪口到目标的 yaw/pitch（含重力补偿）。角度以本方的
  /// 前进方向为零点，并钳位到云台限位（yaw ±90°，pitch -10°..+45°）。
  /// 只要发生限位裁剪，reachable 就为 false。
  BallisticSolution solveBallistic(const cv::Vec3d & muzzle,
                                   const cv::Vec3d & target,
                                   double bullet_speed) const;

  /// 从一点到目标的直接视线 yaw/pitch（不计重力，按关节限位钳位）。
  /// 用于回中搜索姿态：让相机光轴看向机关轴心，使五个靶都能落入
  /// 相机的垂直视场。
  bool solveDirect(const cv::Vec3d & origin, const cv::Vec3d & target,
                   double & yaw, double & pitch) const;

private:
  RuneGeometry geometry_;
  CameraExtrinsics extrinsics_;
  double pnp_square_radius_;
};

}  // 命名空间 robomini_vision
