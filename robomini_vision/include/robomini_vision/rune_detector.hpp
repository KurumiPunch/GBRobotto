#pragma once

#include <opencv2/core.hpp>

#include <vector>

#include "robomini_vision/types.hpp"

namespace robomini_vision
{

/// 仅依赖 OpenCV 的能量机关灯条检测器。
///
/// 处理流程：
///   1. 按本方颜色（蓝/红）生成 HSV 颜色掩膜。
///   2. 提取连通域，筛选出灯条形状的亮块。
///   3. 对灯条质心做单链接聚类，按靶板分组。
///   4. 几何校验并进行灯态分类：
///        靶心周围 4 根灯条 → 待激活（PENDING，径向 + 切向）
///        靶心周围 2 根灯条 → 已激活（ACTIVE，仅切向对）
///
/// 未点亮的靶没有亮条，程序刻意不报出它。
class RuneDetector
{
public:
  explicit RuneDetector(const DetectorParams & params);

  const DetectorParams & params() const { return params_; }

  /// \param bgr 8 位、3 通道 BGR 图像。
  /// \param mask_out 可选的调试掩膜（CV_8UC1），在轮廓筛选之前输出。
  std::vector<TargetDetection> detect(const cv::Mat & bgr, cv::Mat * mask_out = nullptr) const;

  /// 本方默认色相区间（OpenCV 取值 0..179）。
  static std::vector<std::pair<int, int>> defaultHueRanges(const std::string & side);

private:
  DetectorParams params_;
};

}  // 命名空间 robomini_vision
