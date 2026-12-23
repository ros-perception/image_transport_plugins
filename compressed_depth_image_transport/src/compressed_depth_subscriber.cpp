// Copyright (c) 2012, Willow Garage, Inc.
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

#include "compressed_depth_image_transport/compressed_depth_subscriber.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <string>

#include <pluginlib/class_list_macros.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>

#include "compressed_depth_image_transport/codec.hpp"
#include "compressed_depth_image_transport/compression_common.hpp"

namespace compressed_depth_image_transport
{

void CompressedDepthSubscriber::subscribeImpl(
  image_transport::RequiredInterfaces node_interfaces,
  const std::string & base_topic,
  const Callback & callback,
  rclcpp::QoS custom_qos,
  rclcpp::SubscriptionOptions options)
{
  node_param_interface_ = node_interfaces.get_node_parameters_interface();
  logger_ = node_interfaces.get_node_logging_interface()->get_logger();
  using Base = image_transport::SimpleSubscriberPlugin<sensor_msgs::msg::CompressedImage>;
  Base::subscribeImpl(node_interfaces, base_topic, callback, custom_qos, options);

  // Transport scoped parameter, e.g. camera.depth.image_raw.compressedDepth.rvl_max_pixels
  const size_t ns_len =
    std::string(node_interfaces.get_node_base_interface()->get_namespace()).length();
  std::string param_base_name = base_topic.substr(ns_len);
  std::replace(param_base_name.begin(), param_base_name.end(), '/', '.');
  rvl_max_pixels_param_ = param_base_name + "." + getTransportName() + ".rvl_max_pixels";

  rcl_interfaces::msg::IntegerRange range;
  range.from_value = 1;
  range.to_value = std::numeric_limits<int>::max();
  range.step = 1;
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.name = "rvl_max_pixels";
  descriptor.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  descriptor.description =
    "Maximum number of pixels (width * height) of an RVL-compressed image. "
    "Larger images are rejected before any memory is allocated for them.";
  descriptor.integer_range.push_back(range);

  try {
    node_param_interface_->declare_parameter(
      rvl_max_pixels_param_,
      rclcpp::ParameterValue(static_cast<int64_t>(kDefaultMaxRvlPixels)), descriptor);
  } catch (const rclcpp::exceptions::ParameterAlreadyDeclaredException &) {
    RCLCPP_DEBUG(logger_, "%s was previously declared", rvl_max_pixels_param_.c_str());
  }
}

void CompressedDepthSubscriber::internalCallback(
  const sensor_msgs::msg::CompressedImage::ConstSharedPtr & message,
  const Callback & user_cb)
{
  uint64_t max_rvl_pixels = kDefaultMaxRvlPixels;
  if (node_param_interface_ && !rvl_max_pixels_param_.empty()) {
    const int64_t value =
      node_param_interface_->get_parameter(rvl_max_pixels_param_).get_value<int64_t>();
    if (value > 0) {
      max_rvl_pixels = static_cast<uint64_t>(value);
    }
  }

  auto image = decodeCompressedDepthImage(*message, max_rvl_pixels);
  if (image) {
    user_cb(image);
  }
}

}  // namespace compressed_depth_image_transport

PLUGINLIB_EXPORT_CLASS(compressed_depth_image_transport::CompressedDepthSubscriber,
  image_transport::SubscriberPlugin)
