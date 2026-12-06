// Copyright (c) 2026
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the copyright holder nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <thread>

#include <opencv2/imgcodecs.hpp>
#include "image_transport/image_transport.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::CompressedImage;
using sensor_msgs::msg::Image;

class JpegPassthrough : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  template<typename Predicate>
  bool waitFor(Predicate ready)
  {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (!ready() && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(5ms);
    }
    return ready();
  }

  rclcpp::executors::SingleThreadedExecutor executor;
};

TEST_F(JpegPassthrough, routes_one_capture_on_demand)
{
  const auto node = rclcpp::Node::make_shared("jpeg_passthrough", "test");
  executor.add_node(node);
  node->declare_parameter("camera.image.enable_pub_plugins",
    std::vector<std::string>{"image_transport/raw", "image_transport/compressed"});
  const auto qos = rclcpp::QoS(5);
  auto pub = image_transport::create_camera_publisher(*node, "camera/image", qos);
  ASSERT_EQ(node->count_publishers("camera/image/compressed"), 1u);

  CameraInfo info;
  info.header.frame_id = "optical";
  info.header.stamp.sec = 123;
  auto jpeg = std::make_shared<CompressedImage>();
  jpeg->header = info.header;
  jpeg->format = "rgb8; jpeg compressed bgr8";
  ASSERT_TRUE(cv::imencode(".jpg", cv::Mat(4, 4, CV_8UC3, cv::Scalar(70, 80, 90)), jpeg->data));
  // A valid JPEG comment that a decode/encode round trip would strip.
  jpeg->data.insert(jpeg->data.begin() + 2, {0xff, 0xfe, 0, 4, 'o', 'k'});

  unsigned int jpeg_calls = 0;
  unsigned int raw_calls = 0;
  const auto get_jpeg = [&]() {
      ++jpeg_calls;
      return jpeg;
    };
  const auto get_raw = [&]() {
      ++raw_calls;
      auto pixels = std::make_shared<Image>();
      pixels->header = info.header;
      pixels->encoding = "rgb8";
      pixels->height = pixels->width = 4;
      pixels->step = 12;
      pixels->data.resize(48, 33);
      return pixels;
    };

  CameraInfo::ConstSharedPtr calibration;
  auto info_sub = node->create_subscription<CameraInfo>("camera/camera_info", qos,
      [&](CameraInfo::ConstSharedPtr m) {calibration = m;});
  ASSERT_TRUE(waitFor([&]() {return info_sub->get_publisher_count() == 1;}));
  pub.publish(get_jpeg, get_raw, info);
  ASSERT_TRUE(waitFor([&]() {return calibration != nullptr;}));
  EXPECT_EQ(calibration->header, info.header);
  EXPECT_EQ(jpeg_calls, 0u);
  EXPECT_EQ(raw_calls, 0u);

  CompressedImage::ConstSharedPtr compressed;
  auto sub = node->create_subscription<CompressedImage>("camera/image/compressed", qos,
      [&](CompressedImage::ConstSharedPtr m) {compressed = m;});
  ASSERT_TRUE(waitFor([&]() {return sub->get_publisher_count() == 1;}));
  pub.publish(get_jpeg, get_raw, info);
  ASSERT_TRUE(waitFor([&]() {return compressed != nullptr;}));
  EXPECT_EQ(*compressed, *jpeg);
  EXPECT_EQ(jpeg_calls, 1u);
  EXPECT_EQ(raw_calls, 0u);

  compressed.reset();
  pub.publish(jpeg, info);
  ASSERT_TRUE(waitFor([&]() {return compressed != nullptr;}));
  EXPECT_EQ(*compressed, *jpeg);

  Image::ConstSharedPtr pixels;
  auto raw_sub = node->create_subscription<Image>("camera/image", qos,
      [&](Image::ConstSharedPtr m) {pixels = m;});
  ASSERT_TRUE(waitFor([&]() {return pub.getNumSubscribers() == 2;}));
  ++info.header.stamp.sec;
  jpeg->header = info.header;
  compressed.reset();
  calibration.reset();
  pub.publish(get_jpeg, get_raw, info);
  ASSERT_TRUE(waitFor([&]() {return pixels && compressed && calibration;}));
  EXPECT_EQ(*compressed, *jpeg);
  EXPECT_EQ(pixels->header, calibration->header);
  EXPECT_EQ(compressed->header, calibration->header);
  EXPECT_EQ(raw_calls, 1u);

  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("camera.image.compressed.format", "png"))
    .successful);
  pixels.reset();
  compressed.reset();
  pub.publish(get_jpeg, get_raw, info);
  ASSERT_TRUE(waitFor([&]() {return pixels && compressed;}));
  EXPECT_NE(compressed->format.find("png"), std::string::npos);
  EXPECT_EQ(jpeg_calls, 2u);
  EXPECT_EQ(raw_calls, 2u);  // raw and PNG share one conversion

  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("camera.image.compressed.format", "jpeg"))
    .successful);
  jpeg.reset();
  compressed.reset();
  pub.publish(get_jpeg, get_raw, info);
  ASSERT_TRUE(waitFor([&]() {return compressed != nullptr;}));
  EXPECT_FALSE(compressed->data.empty());
  EXPECT_NE(compressed->format.find("jpeg"), std::string::npos);
  EXPECT_EQ(raw_calls, 3u);

  sub.reset();
  ASSERT_TRUE(waitFor([&]() {return pub.getNumSubscribers() == 1;}));
  pixels.reset();
  pub.publish(get_jpeg, get_raw, info);
  ASSERT_TRUE(waitFor([&]() {return pixels != nullptr;}));
  EXPECT_EQ(jpeg_calls, 3u);
  EXPECT_EQ(raw_calls, 4u);
}
