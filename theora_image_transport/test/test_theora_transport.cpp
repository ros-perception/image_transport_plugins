// Copyright (c) 2026, Open Source Robotics Foundation, Inc.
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

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <image_transport/image_transport.hpp>
#include <sensor_msgs/msg/image.hpp>

using namespace std::chrono_literals;

namespace
{

struct Bgr
{
  uint8_t b, g, r;
};

// Build a bgr8 image whose left half has one colour and right half another.
// The dimensions must be multiples of 32, so that each half is made of whole
// 16x16 macroblocks (theora's coding unit) and the colours do not bleed.
sensor_msgs::msg::Image makeTwoColourBgr8(uint32_t w, uint32_t h, Bgr left, Bgr right)
{
  sensor_msgs::msg::Image img;
  img.header.frame_id = "camera";
  img.height = h;
  img.width = w;
  img.encoding = "bgr8";
  img.is_bigendian = 0;
  img.step = w * 3;
  img.data.resize(static_cast<size_t>(img.step) * h);
  for (uint32_t y = 0; y < h; ++y) {
    for (uint32_t x = 0; x < w; ++x) {
      const Bgr & c = x < w / 2 ? left : right;
      uint8_t * px = &img.data[static_cast<size_t>(y) * img.step + x * 3];
      px[0] = c.b;
      px[1] = c.g;
      px[2] = c.r;
    }
  }
  return img;
}

// Largest per-channel difference between a colour and the mean colour of the
// bgr8 pixels in columns [x0, x1) of the image.
int meanColourError(const sensor_msgs::msg::Image & img, uint32_t x0, uint32_t x1, Bgr expected)
{
  uint64_t sum[3] = {0, 0, 0};
  for (uint32_t y = 0; y < img.height; ++y) {
    for (uint32_t x = x0; x < x1; ++x) {
      const uint8_t * px = &img.data[static_cast<size_t>(y) * img.step + x * 3];
      for (int c = 0; c < 3; ++c) {
        sum[c] += px[c];
      }
    }
  }
  const uint64_t count = static_cast<uint64_t>(img.height) * (x1 - x0);
  const int want[3] = {expected.b, expected.g, expected.r};
  int err = 0;
  for (int c = 0; c < 3; ++c) {
    err = std::max(err, std::abs(static_cast<int>(sum[c] / count) - want[c]));
  }
  return err;
}

}  // namespace

class TheoraTransportTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }
};

// The theora transport plugin must be discoverable through pluginlib.
TEST_F(TheoraTransportTest, TransportIsLoadable)
{
  bool found = false;
  for (const auto & name : image_transport::getLoadableTransports()) {
    if (name == "image_transport/theora") {
      found = true;
      break;
    }
  }
  EXPECT_TRUE(found) << "theora transport not found among loadable transports";
}

// Full integration over the theora transport. Theora is a stateful streaming
// codec (header packets + a keyframe must arrive before a frame decodes), so a
// stream of frames is published. Theora is lossy: only structure is checked.
TEST_F(TheoraTransportTest, PublishSubscribeRoundTrip)
{
  auto node = std::make_shared<rclcpp::Node>("theora_transport_test");

  // A topic unique to this test, so that transport tests running in parallel
  // (colcon runs packages concurrently) never receive each other's images.
  const std::string topic = "theora_transport_test_image";

  const auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
  sensor_msgs::msg::Image::ConstSharedPtr received;
  auto sub = image_transport::create_subscription(
    *node, topic,
    [&received](const sensor_msgs::msg::Image::ConstSharedPtr & msg) {received = msg;},
    "theora", qos);
  const std::string theora_topic = node->get_node_topics_interface()->resolve_topic_name(
    topic + "/theora");

  const Bgr left{40, 90, 160};
  const Bgr right{200, 160, 30};
  const auto original = makeTwoColourBgr8(64, 64, left, right);

  rclcpp::executors::SingleThreadedExecutor exec;

  // Theora sends its stream header packets only once, when the publisher's encoder
  // is created, so the subscriber must be matched before the first frame goes out
  // or it can never decode. The publisher seeing the subscriber does not mean the
  // subscriber has matched the publisher (discovery is asynchronous), so wait for
  // both sides. If they do not match in time, or a round of frames decodes
  // nothing, start over with a new publisher, which sends the headers again.
  const auto deadline = std::chrono::steady_clock::now() + 30s;
  int attempts = 0;
  bool ever_matched = false;
  while (!received && std::chrono::steady_clock::now() < deadline && rclcpp::ok()) {
    ++attempts;
    auto pub = image_transport::create_publisher(*node, topic, qos);

    const auto match_deadline = std::chrono::steady_clock::now() + 5s;
    while ((pub.getNumSubscribers() == 0 || node->count_publishers(theora_topic) == 0) &&
      std::chrono::steady_clock::now() < match_deadline && rclcpp::ok())
    {
      exec.spin_node_some(node);
      std::this_thread::sleep_for(10ms);
    }
    if (pub.getNumSubscribers() == 0 || node->count_publishers(theora_topic) == 0) {
      continue;  // not matched on both sides: retry with a new publisher
    }
    ever_matched = true;

    const auto round_deadline = std::chrono::steady_clock::now() + 5s;
    while (!received && std::chrono::steady_clock::now() < round_deadline && rclcpp::ok()) {
      pub.publish(original);
      for (int i = 0; i < 20 && !received; ++i) {
        exec.spin_node_some(node);
        std::this_thread::sleep_for(10ms);
      }
    }
  }

  ASSERT_TRUE(ever_matched) << "publisher and theora subscriber never matched on both sides";
  ASSERT_TRUE(received) << "no image decoded through the theora transport within the timeout ("
                        << attempts << " attempts)";
  ASSERT_EQ(received->width, original.width);
  ASSERT_EQ(received->height, original.height);
  ASSERT_EQ(received->encoding, "bgr8");
  ASSERT_EQ(received->step, received->width * 3);
  ASSERT_EQ(received->data.size(), static_cast<size_t>(received->step) * received->height);

  // Theora is lossy, so compare the mean colour of each half, away from the
  // border between them. This also catches an all-black or single-colour image.
  const uint32_t w = received->width;
  EXPECT_LE(meanColourError(*received, 0, w / 2 - 8, left), 12) << "left half colour drifted";
  EXPECT_LE(meanColourError(*received, w / 2 + 8, w, right), 12) << "right half colour drifted";
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
