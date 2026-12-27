#pragma once

#include <cmath>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace sensor_monitor_perception
{

struct DetectorConfig
{

  int hue_min{100};
  int hue_max{130};
  int sat_min{120};
  int val_min{50};

  double min_area_ratio{0.0005};

  double horizontal_fov_rad{1.047};
};

struct DetectionResult
{
  bool found{false};
  double center_x{0.0};    // pixel
  double center_y{0.0};    // pixel
  double bearing{0.0};     
  double area_ratio{0.0}; 
  cv::Rect box;
};


class ColorDetector
{
public:
  explicit ColorDetector(DetectorConfig config = DetectorConfig{})
  : config_(config)
  {
  }

  
  DetectionResult detect(const cv::Mat & bgr, cv::Mat * mask_out = nullptr) const
  {
    DetectionResult result;
    if (bgr.empty() || bgr.type() != CV_8UC3) {
      return result;
    }

    cv::Mat hsv;
    cv::Mat mask;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
    cv::inRange(
      hsv,
      cv::Scalar(config_.hue_min, config_.sat_min, config_.val_min),
      cv::Scalar(config_.hue_max, 255, 255),
      mask);

    
    const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);

    if (mask_out != nullptr) {
      *mask_out = mask.clone();
    }

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    int best = -1;
    double best_area = 0.0;
    for (std::size_t i = 0; i < contours.size(); ++i) {
      const double area = cv::contourArea(contours[i]);
      if (area > best_area) {
        best_area = area;
        best = static_cast<int>(i);
      }
    }
    if (best < 0) {
      return result;
    }

    const double image_area = static_cast<double>(bgr.cols) * static_cast<double>(bgr.rows);
    const double area_ratio = best_area / image_area;
    if (area_ratio < config_.min_area_ratio) {
      return result;
    }

    const cv::Moments m = cv::moments(contours[static_cast<std::size_t>(best)]);
    if (m.m00 <= 0.0) {
      return result;
    }

    const double half_width = bgr.cols / 2.0;
    const double fx = half_width / std::tan(config_.horizontal_fov_rad / 2.0);

    result.found = true;
    result.center_x = m.m10 / m.m00;
    result.center_y = m.m01 / m.m00;
    result.bearing = std::atan2(half_width - result.center_x, fx);
    result.area_ratio = area_ratio;
    result.box = cv::boundingRect(contours[static_cast<std::size_t>(best)]);
    return result;
  }

private:
  DetectorConfig config_;
};

}  // namespace sensor_monitor_perception