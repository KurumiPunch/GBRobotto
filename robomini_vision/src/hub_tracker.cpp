#include "robomini_vision/hub_tracker.hpp"

#include <algorithm>
#include <cmath>

namespace robomini_vision
{

HubVelocityTracker::HubVelocityTracker(double period_rad, double window_sec,
                                       double max_gap_sec)
: period_rad_(period_rad),
  window_sec_(window_sec),
  max_gap_sec_(max_gap_sec)
{
}

void HubVelocityTracker::reset()
{
  initialized_ = false;
  valid_ = false;
  omega_ = 0.0;
  last_hub_ = 0.0;
  last_stamp_ = -1.0e9;
  samples_.clear();
}

double HubVelocityTracker::wrapPeriod(double value) const
{
  const double period = period_rad_;
  double wrapped = std::fmod(value + 0.5 * period, period);
  if (wrapped < 0.0) {
    wrapped += period;
  }
  return wrapped - 0.5 * period;
}

double HubVelocityTracker::median(std::vector<double> values) const
{
  if (values.empty()) {
    return 0.0;
  }
  const std::size_t mid = values.size() / 2;
  std::nth_element(values.begin(), values.begin() + mid, values.end());
  double result = values[mid];
  if (values.size() % 2 == 0) {
    const double lower = *std::max_element(values.begin(), values.begin() + mid);
    result = 0.5 * (result + lower);
  }
  return result;
}

bool HubVelocityTracker::update(const std::vector<double> & target_angles,
                                double stamp_sec)
{
  if (!std::isfinite(stamp_sec)) {
    return valid_;
  }
  if (target_angles.empty()) {
    if (initialized_ && last_stamp_ > 0.0 &&
        stamp_sec - last_stamp_ > max_gap_sec_)
    {
      reset();
    }
    return valid_;
  }

  // 每个检测都对应同一个转盘相位（模 72°）。
  std::vector<double> phases;
  phases.reserve(target_angles.size());
  for (double theta : target_angles) {
    if (std::isfinite(theta)) {
      phases.push_back(wrapPeriod(-theta));
    }
  }
  if (phases.empty()) {
    return valid_;
  }

  const bool restart = !initialized_ || last_stamp_ < 0.0 ||
    stamp_sec <= last_stamp_ || (stamp_sec - last_stamp_) > max_gap_sec_;
  if (restart) {
    const double hub = median(phases);
    initialized_ = true;
    valid_ = false;
    omega_ = 0.0;
    last_hub_ = hub;
    last_stamp_ = stamp_sec;
    samples_.clear();
    samples_.emplace_back(stamp_sec, hub);
    return false;
  }

  // 把每个候选相位展开到离上一帧转盘相位最近的一支。
  std::vector<double> unwrapped;
  unwrapped.reserve(phases.size());
  for (double phase : phases) {
    unwrapped.push_back(last_hub_ + wrapPeriod(phase - last_hub_));
  }
  const double hub = median(unwrapped);

  last_hub_ = hub;
  last_stamp_ = stamp_sec;
  samples_.emplace_back(stamp_sec, hub);
  while (!samples_.empty() && stamp_sec - samples_.front().first > window_sec_) {
    samples_.pop_front();
  }

  if (samples_.size() < 2) {
    valid_ = false;
    omega_ = 0.0;
    return false;
  }
  const double span = samples_.back().first - samples_.front().first;
  if (span < 0.02) {
    valid_ = false;
    omega_ = 0.0;
    return false;
  }

  // 在滑动窗口内对（时间, 相位）做最小二乘斜率拟合。
  const double t_ref = samples_.back().first;
  double t_mean = 0.0;
  double u_mean = 0.0;
  for (const auto & sample : samples_) {
    t_mean += sample.first - t_ref;
    u_mean += sample.second;
  }
  const double inv_n = 1.0 / static_cast<double>(samples_.size());
  t_mean *= inv_n;
  u_mean *= inv_n;
  double numerator = 0.0;
  double denominator = 0.0;
  for (const auto & sample : samples_) {
    const double dt = (sample.first - t_ref) - t_mean;
    numerator += dt * (sample.second - u_mean);
    denominator += dt * dt;
  }
  if (denominator < 1e-10) {
    valid_ = false;
    omega_ = 0.0;
    return false;
  }
  omega_ = numerator / denominator;
  if (!std::isfinite(omega_)) {
    omega_ = 0.0;
    valid_ = false;
  } else {
    valid_ = true;
  }
  return valid_;
}

}  // 命名空间 robomini_vision
