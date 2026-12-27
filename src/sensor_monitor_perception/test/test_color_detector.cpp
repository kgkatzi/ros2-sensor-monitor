#include <gtest/gtest.h>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "sensor_monitor_perception/color_detector.hpp"

using sensor_monitor_perception::ColorDetector;

namespace
{

cv::Mat black_image()
{
  return cv::Mat(240, 320, CV_8UC3, cv::Scalar(0, 0, 0));
}


const cv::Scalar kBlue(255, 0, 0);
const cv::Scalar kRed(0, 0, 255);

void paint(cv::Mat & image, const cv::Rect & rect, const cv::Scalar & color)
{
  cv::rectangle(image, rect, color, cv::FILLED);
}

} 

TEST(ColorDetectorTest, DetectsBlueSquareOnTheLeft)
{
  cv::Mat image = black_image();
  paint(image, cv::Rect(40, 100, 40, 40), kBlue);

  const auto result = ColorDetector().detect(image);

  ASSERT_TRUE(result.found);
  EXPECT_NEAR(result.center_x, 60.0, 1.0);
  EXPECT_GT(result.bearing, 0.0);  
  EXPECT_NEAR(result.area_ratio, 0.02, 0.005);
}

TEST(ColorDetectorTest, TargetOnTheRightHasNegativeBearing)
{
  cv::Mat image = black_image();
  paint(image, cv::Rect(240, 100, 40, 40), kBlue);

  const auto result = ColorDetector().detect(image);

  ASSERT_TRUE(result.found);
  EXPECT_LT(result.bearing, 0.0);
}

TEST(ColorDetectorTest, CenteredTargetHasZeroBearing)
{
  cv::Mat image = black_image();
  paint(image, cv::Rect(140, 100, 40, 40), kBlue);

  const auto result = ColorDetector().detect(image);

  ASSERT_TRUE(result.found);
  EXPECT_NEAR(result.bearing, 0.0, 0.01);
}

TEST(ColorDetectorTest, IgnoresRedObjects)
{
  cv::Mat image = black_image();
  paint(image, cv::Rect(100, 100, 60, 60), kRed);

  EXPECT_FALSE(ColorDetector().detect(image).found);
}

TEST(ColorDetectorTest, IgnoresGreyBackground)
{
  const cv::Mat image(240, 320, CV_8UC3, cv::Scalar(128, 128, 128));

  EXPECT_FALSE(ColorDetector().detect(image).found);
}

TEST(ColorDetectorTest, PicksTheLargestBlob)
{
  cv::Mat image = black_image();
  paint(image, cv::Rect(20, 20, 20, 20), kBlue);    
  paint(image, cv::Rect(240, 100, 60, 60), kBlue);  

  const auto result = ColorDetector().detect(image);

  ASSERT_TRUE(result.found);
  EXPECT_GT(result.center_x, 160.0);
  EXPECT_LT(result.bearing, 0.0);
}

TEST(ColorDetectorTest, IgnoresTinyBlobs)
{
  cv::Mat image = black_image();
  paint(image, cv::Rect(100, 100, 3, 3), kBlue);

  sensor_monitor_perception::DetectorConfig config;
  config.min_area_ratio = 0.001;
  EXPECT_FALSE(ColorDetector(config).detect(image).found);
}

TEST(ColorDetectorTest, EmptyImageIsNotFound)
{
  EXPECT_FALSE(ColorDetector().detect(cv::Mat()).found);
}