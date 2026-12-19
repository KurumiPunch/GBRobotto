#pragma once

#include <deque>
#include <utility>
#include <vector>

namespace robomini_vision
{

/// 根据检测到的靶心位置估计能量机关转盘的角速度。
///
/// 五个靶相隔 72° 且刚性固定在转盘上。对任意观测靶，设其极角为
/// theta（X-Z 平面）：
///
/// 极角关系：
///     theta = theta0_i - hub_angle
///     -theta = hub_angle - theta0_i  ==  hub_angle (mod 72°)
///
/// 所有 theta0_i 都只相差 72° 的整数倍，因此 -theta 对 72° 取模后与
/// 当前检测到的是哪一个靶无关。这样，在待激活靶切换时速度估计也不会
/// 跳变：新靶给出同一个展开后的转盘相位。短窗口局部线性回归可得到
/// 低噪声角速度，用来为运动靶计算提前量。
class HubVelocityTracker
{
public:
  explicit HubVelocityTracker(double period_rad = 1.2566370614359172,  // 72°
                              double window_sec = 0.25,
                              double max_gap_sec = 0.25);

  void reset();

  /// \param target_angles 本帧所有检测靶的极角（rad）。
  /// \param stamp_sec 观测时间戳（秒，同一次调用内时钟一致）。
  /// \return 当前角速度估计有效时返回 true。
  bool update(const std::vector<double> & target_angles, double stamp_sec);

  bool valid() const { return valid_; }
  /// 转盘角速度 d(hub_angle)/dt。目标极角速度为 -omega()。
  double omega() const { return omega_; }
  double lastStamp() const { return last_stamp_; }

private:
  double wrapPeriod(double value) const;
  double median(std::vector<double> values) const;

  double period_rad_;
  double window_sec_;
  double max_gap_sec_;
  bool initialized_ = false;
  bool valid_ = false;
  double last_hub_ = 0.0;
  double last_stamp_ = -1.0e9;
  double omega_ = 0.0;
  std::deque<std::pair<double, double>> samples_;  // (时间, 展开后的转盘相位)
};

}  // 命名空间 robomini_vision
