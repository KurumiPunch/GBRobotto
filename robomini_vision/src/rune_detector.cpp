#include "robomini_vision/rune_detector.hpp"

#include <opencv2/opencv.hpp>
#if __has_include(<opencv2/geometry.hpp>)
#include <opencv2/geometry.hpp>
#endif

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <unordered_map>
#include <vector>

namespace robomini_vision
{
namespace
{

class DisjointSet
{
public:
  explicit DisjointSet(std::size_t n) : parent_(n), rank_(n, 0)
  {
    std::iota(parent_.begin(), parent_.end(), 0);
  }

  int find(int x)
  {
    if (parent_[x] != x) {
      parent_[x] = find(parent_[x]);
    }
    return parent_[x];
  }

  void unite(int a, int b)
  {
    a = find(a);
    b = find(b);
    if (a == b) {
      return;
    }
    if (rank_[a] < rank_[b]) {
      std::swap(a, b);
    }
    parent_[b] = a;
    if (rank_[a] == rank_[b]) {
      ++rank_[a];
    }
  }

private:
  std::vector<int> parent_;
  std::vector<int> rank_;
};

double median(std::vector<double> values)
{
  if (values.empty()) {
    return 0.0;
  }
  const std::size_t mid = values.size() / 2;
  std::nth_element(values.begin(), values.begin() + mid, values.end());
  double result = values[mid];
  if (values.size() % 2 == 0) {
    const auto lower = std::max_element(values.begin(), values.begin() + mid);
    result = 0.5 * (result + *lower);
  }
  return result;
}

struct GroupGeometry
{
  cv::Point2f center{};
  double mean_radius = 0.0;
  double radius_std = 0.0;
  double mean_length = 0.0;
  double min_area = std::numeric_limits<double>::max();
  double max_area = 0.0;
  double total_area = 0.0;
  double max_axis_error_deg = 0.0;
  double mean_axis_error_deg = 0.0;
};

GroupGeometry measureGroup(const std::vector<TargetBar> & bars,
                           const std::vector<int> & indices)
{
  GroupGeometry g;
  cv::Point2f sum(0.0f, 0.0f);
  for (int idx : indices) {
    sum += bars[static_cast<std::size_t>(idx)].center;
  }
  g.center = sum * (1.0f / static_cast<float>(indices.size()));

  double axis_error_sum = 0.0;
  for (int idx : indices) {
    const TargetBar & b = bars[static_cast<std::size_t>(idx)];
    const cv::Point2f rel = b.center - g.center;
    const double radius = cv::norm(rel);
    g.mean_length += b.length;
    g.total_area += b.area;
    g.min_area = std::min(g.min_area, static_cast<double>(b.area));
    g.max_area = std::max(g.max_area, static_cast<double>(b.area));
    if (radius < 1e-3) {
      g.max_axis_error_deg = 180.0;
      continue;
    }
    const cv::Point2f radial(static_cast<float>(rel.x / radius),
                             static_cast<float>(rel.y / radius));
    const double dot = std::abs(static_cast<double>(b.axis.x * radial.x +
                                                    b.axis.y * radial.y));
    const double err_deg = radToDeg(std::acos(clampd(dot, 0.0, 1.0)));
    g.max_axis_error_deg = std::max(g.max_axis_error_deg, err_deg);
    axis_error_sum += err_deg;
  }
  g.mean_length /= static_cast<double>(indices.size());
  g.mean_axis_error_deg = axis_error_sum / static_cast<double>(indices.size());

  // 相对簇中心的半径统计。
  double r_sum = 0.0;
  for (int idx : indices) {
    const TargetBar & b = bars[static_cast<std::size_t>(idx)];
    r_sum += cv::norm(b.center - g.center);
  }
  g.mean_radius = r_sum / static_cast<double>(indices.size());
  double var_sum = 0.0;
  for (int idx : indices) {
    const TargetBar & b = bars[static_cast<std::size_t>(idx)];
    const double d = cv::norm(b.center - g.center) - g.mean_radius;
    var_sum += d * d;
  }
  g.radius_std = std::sqrt(var_sum / static_cast<double>(indices.size()));
  return g;
}

double alignmentScore(double max_axis_error_deg, double param_max_deg)
{
  if (param_max_deg <= 1e-3) {
    return 0.0;
  }
  return 1.0 - clampd(max_axis_error_deg / param_max_deg, 0.0, 1.0);
}

double radiusRatioScore(double ratio, double expected_ratio, double tolerance)
{
  return 1.0 - clampd(std::abs(ratio - expected_ratio) / tolerance, 0.0, 1.0);
}

}  // 匿名命名空间

RuneDetector::RuneDetector(const DetectorParams & params)
: params_(params)
{
}

std::vector<std::pair<int, int>> RuneDetector::defaultHueRanges(const std::string & side)
{
  if (side == "red") {
    return {{0, 10}, {168, 179}};
  }
  return {{95, 135}};
}

std::vector<TargetDetection> RuneDetector::detect(const cv::Mat & bgr,
                                                 cv::Mat * mask_out) const
{
  std::vector<TargetDetection> detections;
  if (bgr.empty() || bgr.type() != CV_8UC3) {
    return detections;
  }

  cv::Mat hsv;
  cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);

  cv::Mat mask = cv::Mat::zeros(hsv.size(), CV_8UC1);
  for (const auto & range : params_.hue_ranges) {
    int h0 = range.first;
    int h1 = range.second;
    if (h0 > h1) {
      std::swap(h0, h1);
    }
    h0 = std::max(0, std::min(179, h0));
    h1 = std::max(0, std::min(179, h1));
    cv::Mat part;
    cv::inRange(hsv,
                cv::Scalar(h0, params_.sat_min, params_.val_min),
                cv::Scalar(h1, params_.sat_max, params_.val_max),
                part);
    mask |= part;
  }

  if (params_.apply_morphology) {
    const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    // 闭运算桥接灯条内部的抗锯齿空洞；开运算去除孤立像素。
    // 不做大核膨胀：相邻灯条必须保持分离，才能观察它们的数量（4 根或 2 根）。
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
  }

  if (mask_out != nullptr) {
    *mask_out = mask.clone();
  }

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  const double content_scale = (static_cast<double>(bgr.cols) * bgr.rows) /
    (params_.reference_width * params_.reference_height);
  const double linear_scale = std::sqrt(std::max(content_scale, 1e-6));
  const double min_area = params_.min_bar_area * content_scale;
  const double max_area = params_.max_bar_area * content_scale;

  std::vector<TargetBar> bars;
  bars.reserve(contours.size());

  for (const auto & contour : contours) {
    const double area = cv::contourArea(contour);
    if (area < min_area || area > max_area) {
      continue;
    }

    const cv::RotatedRect rect = cv::minAreaRect(contour);
    const double rw = rect.size.width;
    const double rh = rect.size.height;
    if (rw < 1.5 || rh < 1.5) {
      continue;
    }
    const double length = std::max(rw, rh);
    const double thickness = std::min(rw, rh);
    const double aspect = length / thickness;
    if (aspect < params_.min_bar_aspect || aspect > params_.max_bar_aspect) {
      continue;
    }
    const double rect_area = rw * rh;
    if (rect_area <= 1e-6 || area / rect_area < params_.min_bar_fill) {
      continue;
    }

    const cv::Moments moments = cv::moments(contour);
    if (moments.m00 < 1e-6) {
      continue;
    }

    TargetBar bar;
    bar.center = cv::Point2f(static_cast<float>(moments.m10 / moments.m00),
                             static_cast<float>(moments.m01 / moments.m00));
    bar.length = static_cast<float>(length);
    bar.thickness = static_cast<float>(thickness);
    bar.area = static_cast<float>(area);
    bar.bbox = cv::boundingRect(contour);

    // 由最小面积外接矩形求长边方向。
    cv::Point2f corners[4];
    rect.points(corners);
    const cv::Point2f e0 = corners[1] - corners[0];
    const cv::Point2f e1 = corners[2] - corners[1];
    cv::Point2f long_edge = (cv::norm(e0) >= cv::norm(e1)) ? e0 : e1;
    const float norm = static_cast<float>(cv::norm(long_edge));
    if (norm < 1e-3f) {
      continue;
    }
    bar.axis = long_edge * (1.0f / norm);
    bars.push_back(bar);
  }

  if (bars.size() < 2) {
    return detections;
  }

  // 自适应聚类半径：同一靶板的四根灯条最近间距约 0.067 m，
  // 相邻靶板的灯条间距大于 0.2 m。按观测到的灯条尺寸缩放阈值，
  // 可在不同距离和视场下保持这个比例。
  std::vector<double> sizes;
  sizes.reserve(bars.size());
  for (const auto & bar : bars) {
    sizes.push_back(std::sqrt(static_cast<double>(bar.area)));
  }
  const double median_size = median(sizes);
  const double eps = clampd(params_.cluster_eps_factor * median_size,
                            params_.min_cluster_eps_px * linear_scale,
                            params_.max_cluster_eps_px * linear_scale);

  DisjointSet dsu(bars.size());
  for (std::size_t i = 0; i < bars.size(); ++i) {
    for (std::size_t j = i + 1; j < bars.size(); ++j) {
      if (cv::norm(bars[i].center - bars[j].center) <= eps) {
        dsu.unite(static_cast<int>(i), static_cast<int>(j));
      }
    }
  }

  std::unordered_map<int, std::vector<int>> groups;
  for (std::size_t i = 0; i < bars.size(); ++i) {
    groups[dsu.find(static_cast<int>(i))].push_back(static_cast<int>(i));
  }

  for (const auto & entry : groups) {
    const std::vector<int> & indices = entry.second;
    const std::size_t count = indices.size();
    if (count != 2 && count != 4) {
      continue;
    }

    // 只取本组中灯条形状的连通域，并保持顺序稳定。
    std::vector<TargetBar> group_bars;
    group_bars.reserve(indices.size());
    for (int idx : indices) {
      group_bars.push_back(bars[static_cast<std::size_t>(idx)]);
    }
    std::vector<int> local_indices;
    local_indices.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
      local_indices.push_back(static_cast<int>(i));
    }
    const GroupGeometry geom = measureGroup(group_bars, local_indices);

    if (geom.max_axis_error_deg > params_.max_bar_axis_error_deg) {
      continue;
    }
    if (geom.min_area <= 0.0 || geom.max_area / geom.min_area > 5.0) {
      continue;
    }

    TargetDetection det;
    det.center = geom.center;
    det.bars = group_bars;
    det.radius_px = static_cast<float>(geom.mean_radius * 2.0526);

    if (count == 4) {
      // 四个灯条质心构成正方形，对角线/边长比为 sqrt(2)；
      // 透视会改变长度，但不会偏离太多。
      double d_min = std::numeric_limits<double>::max();
      double d_max = 0.0;
      for (std::size_t i = 0; i < group_bars.size(); ++i) {
        for (std::size_t j = i + 1; j < group_bars.size(); ++j) {
          const double d = cv::norm(group_bars[i].center - group_bars[j].center);
          d_min = std::min(d_min, d);
          d_max = std::max(d_max, d);
        }
      }
      if (d_min <= 1e-6 || d_max / d_min > 1.9) {
        continue;
      }
      const double radius_cv = geom.mean_radius / std::max(geom.radius_std, 1e-6);
      if (radius_cv < 2.5) {  // 要求 标准差 / 均值 < 0.4
        continue;
      }
      if (geom.mean_length <= 1e-6) {
        continue;
      }
      const double radius_length_ratio = geom.mean_radius / geom.mean_length;
      if (radius_length_ratio < 0.65 || radius_length_ratio > 1.8) {
        continue;
      }

      det.state = TargetState::Pending;
      const double align = alignmentScore(geom.max_axis_error_deg,
                                          params_.max_bar_axis_error_deg);
      const double symmetry = 1.0 - clampd(geom.radius_std /
                                           std::max(geom.mean_radius, 1e-6), 0.0, 1.0);
      const double shape = radiusRatioScore(geom.mean_radius / geom.mean_length,
                                            1.1585, 0.55);
      det.score = static_cast<float>(0.45 * align + 0.30 * symmetry + 0.25 * shape);
    } else {  // 数量为 2：若几何符合切向灯条对，则判为 ACTIVE
      const double separation = cv::norm(group_bars[0].center - group_bars[1].center);
      const double ratio = separation / std::max(geom.mean_length, 1e-6);
      if (ratio < 1.4 || ratio > 4.2) {
        continue;
      }
      const double radius_length_ratio = geom.mean_radius / std::max(geom.mean_length, 1e-6);
      if (radius_length_ratio < 0.65 || radius_length_ratio > 1.9) {
        continue;
      }
      const double axis_parallel = std::abs(
        static_cast<double>(group_bars[0].axis.x * group_bars[1].axis.x +
                            group_bars[0].axis.y * group_bars[1].axis.y));
      if (axis_parallel < 0.65) {
        continue;
      }

      det.state = TargetState::Active;
      const double align = alignmentScore(geom.max_axis_error_deg,
                                          params_.max_bar_axis_error_deg);
      const double shape = radiusRatioScore(geom.mean_radius / geom.mean_length,
                                            1.1585, 0.60);
      det.score = static_cast<float>(0.65 * align + 0.35 * shape);
    }

    detections.push_back(det);
  }

  auto state_rank = [](TargetState state) {
      switch (state) {
        case TargetState::Pending: return 0;
        case TargetState::Active: return 1;
        case TargetState::Off: default: return 2;
      }
    };
  std::sort(detections.begin(), detections.end(),
            [&](const TargetDetection & a, const TargetDetection & b) {
              const int ra = state_rank(a.state);
              const int rb = state_rank(b.state);
              if (ra != rb) {
                return ra < rb;
              }
              return a.score > b.score;
            });
  return detections;
}

}  // 命名空间 robomini_vision
