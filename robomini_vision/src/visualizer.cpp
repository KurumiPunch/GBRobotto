#include "robomini_vision/visualizer.hpp"

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <cctype>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace robomini_vision
{
namespace
{

const cv::Scalar kPendingColor(0, 215, 255);   // BGR：黄/橙色
const cv::Scalar kActiveColor(70, 230, 100);   // BGR：绿色
const cv::Scalar kAimColor(0, 165, 255);       // BGR：橙色
const cv::Scalar kTextColor(245, 245, 245);
const cv::Scalar kMutedColor(190, 200, 210);
const cv::Scalar kBlack(15, 15, 15);

void drawOutlinedText(cv::Mat & image, const std::string & text,
                      const cv::Point & origin, double scale,
                      const cv::Scalar & color, int thickness = 1)
{
  cv::putText(image, text, origin, cv::FONT_HERSHEY_SIMPLEX, scale,
              kBlack, thickness + 3, cv::LINE_AA);
  cv::putText(image, text, origin, cv::FONT_HERSHEY_SIMPLEX, scale,
              color, thickness, cv::LINE_AA);
}

std::string upper(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(),
                 [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  return value;
}

std::string signedDeg(double value)
{
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(2) << (value >= 0.0 ? "+" : "") << value;
  return ss.str();
}

void drawCross(cv::Mat & image, const cv::Point2f & point, int arm,
               const cv::Scalar & color, int thickness)
{
  const int x = cvRound(point.x);
  const int y = cvRound(point.y);
  cv::line(image, cv::Point(x - arm, y), cv::Point(x + arm, y), color, thickness,
           cv::LINE_AA);
  cv::line(image, cv::Point(x, y - arm), cv::Point(x, y + arm), color, thickness,
           cv::LINE_AA);
}

struct TextLine
{
  std::string text;
  cv::Scalar color;
};

}  // 匿名命名空间

void drawOverlay(cv::Mat & bgr, const OverlayInfo & info)
{
  if (bgr.empty()) {
    return;
  }
  const double s = clampd(static_cast<double>(bgr.cols) / 1280.0, 0.55, 2.0);
  const int hud_font = std::max(1, cvRound(1.0 * s));
  const double hud_scale = 0.48 * s;
  const double label_scale = 0.55 * s;

  if (info.detections != nullptr) {
    const auto & detections = *info.detections;
    for (std::size_t i = 0; i < detections.size(); ++i) {
      const TargetDetection & det = detections[i];
      if (det.state == TargetState::Off) {
        continue;
      }
      const bool selected = static_cast<int>(i) == info.selected &&
        det.state == TargetState::Pending;
      const cv::Scalar color = (det.state == TargetState::Pending)
        ? kPendingColor : kActiveColor;
      const cv::Point center(cvRound(det.center.x), cvRound(det.center.y));
      const int radius = std::max(8, cvRound(det.radius_px));

      cv::circle(bgr, center, radius, color, 2, cv::LINE_AA);
      if (selected) {
        cv::circle(bgr, center, radius + 5 * static_cast<int>(s), color,
                   1, cv::LINE_AA);
        drawCross(bgr, det.center, radius + 14, color, 2);
        cv::circle(bgr, center, 4, color, cv::FILLED, cv::LINE_AA);
      } else {
        cv::circle(bgr, center, 3, color, cv::FILLED, cv::LINE_AA);
      }

      // 标出用于聚类/PnP 的各灯条中心。
      for (const auto & bar : det.bars) {
        cv::circle(bgr, cv::Point(cvRound(bar.center.x), cvRound(bar.center.y)),
                   2, kBlack, cv::FILLED, cv::LINE_AA);
        cv::circle(bgr, cv::Point(cvRound(bar.center.x), cvRound(bar.center.y)),
                   1, kTextColor, cv::FILLED, cv::LINE_AA);
      }

      std::string label = targetStateName(det.state);
      if (selected) {
        label += " [AIM]";
      }
      const cv::Size text_size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX,
                                                 label_scale, 1, nullptr);
      int label_x = center.x - text_size.width / 2;
      int label_y = center.y - radius - 10;
      label_x = std::max(6, std::min(bgr.cols - text_size.width - 6, label_x));
      if (label_y < text_size.height + 6) {
        label_y = std::min(bgr.rows - 8, center.y + radius + text_size.height + 8);
      }
      drawOutlinedText(bgr, label, cv::Point(label_x, label_y), label_scale,
                       color, 1);
    }
  }

  // 相机光轴（主点）。炮管轴与相机光轴平行，
  // 二者的偏移由程序解析补偿。
  const cv::Point2f pp = info.principal_point;
  if (pp.x >= 0.0f && pp.x < static_cast<float>(bgr.cols) &&
      pp.y >= 0.0f && pp.y < static_cast<float>(bgr.rows))
  {
    drawCross(bgr, pp, cvRound(9 * s), kMutedColor, 1);
    cv::circle(bgr, cv::Point(cvRound(pp.x), cvRound(pp.y)),
               cvRound(3 * s), kMutedColor, 1, cv::LINE_AA);
  }

  std::vector<TextLine> lines;
  lines.push_back({"ROBOMINI RUNE VISION  |  side " + upper(info.side), kTextColor});
  {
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
    ss << "FPS " << std::fixed << std::setprecision(1) << info.fps
       << "  detections " << (info.detections ? info.detections->size() : 0)
       << "  PENDING " << pending_count
       << "  ACTIVE " << active_count
       << "  infer " << std::setprecision(1) << info.detection_ms << " ms";
    lines.push_back({ss.str(), kTextColor});
  }

  if (info.gimbal_valid) {
    std::ostringstream ss;
    ss << "gimbal yaw " << signedDeg(radToDeg(info.gimbal_yaw))
       << "  pitch " << signedDeg(radToDeg(info.gimbal_pitch))
       << "  bullet " << std::fixed << std::setprecision(1) << info.bullet_speed
       << " m/s  " << (info.camera_info_valid ? "camera_info OK" : "camera_info fallback");
    lines.push_back({ss.str(), kTextColor});
  } else {
    lines.push_back({"gimbal feedback waiting on /gimbal_to_vision", kMutedColor});
  }

  if (info.aim_valid) {
    std::ostringstream ss;
    ss << "aim yaw " << signedDeg(radToDeg(info.aim_yaw))
       << "  pitch " << signedDeg(radToDeg(info.aim_pitch))
       << "  err yaw " << signedDeg(info.err_yaw_deg)
       << "  pitch " << signedDeg(info.err_pitch_deg) << " deg";
    lines.push_back({ss.str(), info.pnp_ok ? kPendingColor : kMutedColor});

    std::ostringstream ss2;
    ss2 << "target x " << std::fixed << std::setprecision(3) << info.target_position[0]
        << " z " << info.target_position[2]
        << "  PnP " << (info.pnp_ok ? "OK" : "fallback")
        << "  flight " << std::setprecision(3) << info.flight_time << " s";
    if (info.hub_velocity_valid) {
      ss2 << "  target rate " << signedDeg(radToDeg(info.target_omega)) << " deg/s";
    } else {
      ss2 << "  target rate n/a";
    }
    lines.push_back({ss2.str(), kMutedColor});
  } else {
    lines.push_back({info.searching
      ? "searching rune centre to reacquire a PENDING target"
      : "aim waiting for a valid PENDING target", kMutedColor});
  }

  lines.push_back({"fire: " + info.fire_status, info.fire_ready ? kActiveColor : kMutedColor});

  // 半透明 HUD 面板。
  int max_width = 0;
  for (const auto & line : lines) {
    const cv::Size size = cv::getTextSize(line.text, cv::FONT_HERSHEY_SIMPLEX,
                                          hud_scale, hud_font, nullptr);
    max_width = std::max(max_width, size.width);
  }
  const int line_height = cvRound(24.0 * s) + 4;
  const int padding = cvRound(10.0 * s);
  const cv::Rect panel(0, 0, std::min(bgr.cols, max_width + 2 * padding),
                       std::min(bgr.rows, static_cast<int>(lines.size()) * line_height + 2 * padding));
  if (panel.width > 0 && panel.height > 0) {
    cv::Mat roi = bgr(panel);
    cv::Mat dark(roi.size(), roi.type(), kBlack);
    cv::addWeighted(dark, 0.60, roi, 0.40, 0.0, roi);
    for (std::size_t i = 0; i < lines.size(); ++i) {
      drawOutlinedText(bgr, lines[i].text,
                       cv::Point(padding, padding + cvRound((i + 0.85) * line_height)),
                       hud_scale, lines[i].color, hud_font);
    }
  }

  const std::string legend = "PENDING = 4 bars (radial + tangential)   ACTIVE = 2 tangential bars";
  const double legend_scale = 0.46 * s;
  const cv::Size legend_size = cv::getTextSize(legend, cv::FONT_HERSHEY_SIMPLEX,
                                               legend_scale, 1, nullptr);
  const cv::Point legend_org(std::max(6, bgr.cols - legend_size.width - 10),
                             bgr.rows - 12);
  drawOutlinedText(bgr, legend, legend_org, legend_scale, kMutedColor, 1);
}

}  // 命名空间 robomini_vision
