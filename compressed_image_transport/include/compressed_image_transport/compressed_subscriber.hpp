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

#ifndef COMPRESSED_IMAGE_TRANSPORT__COMPRESSED_SUBSCRIBER_HPP_
#define COMPRESSED_IMAGE_TRANSPORT__COMPRESSED_SUBSCRIBER_HPP_

#include <string>
#include <unordered_set>
#include <vector>

#include <rclcpp/node.hpp>
#include <rclcpp/subscription_options.hpp>

#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <image_transport/node_interfaces.hpp>
#include <image_transport/simple_subscriber_plugin.hpp>

#include "compressed_image_transport/compression_common.hpp"

namespace compressed_image_transport
{

/// Subscriber plugin of the compressed transport.
/**
 * Subscribes to the \<base_topic\>/compressed topic and decompresses the images.
 */
class CompressedSubscriber final : public image_transport::SimpleSubscriberPlugin<
    sensor_msgs::msg::CompressedImage>
{
public:
  CompressedSubscriber()
  : logger_(rclcpp::get_logger("CompressedSubscriber"))
  {
  }
  virtual ~CompressedSubscriber() = default;

protected:
  /// Subscribe to the topic and declare the parameters of the transport.
  void subscribeImpl(
    image_transport::RequiredInterfaces node_interfaces,
    const std::string & base_topic,
    const Callback & callback,
    rclcpp::QoS custom_qos,
    rclcpp::SubscriptionOptions options) override;

  /// Decompress a message and call the user callback with the image.
  void internalCallback(
    const sensor_msgs::msg::CompressedImage::ConstSharedPtr & message,
    const Callback & user_cb) override;

  /// Logger of the plugin
  rclcpp::Logger logger_;
  /// Parameters interface of the node that subscribes to the images
  rclcpp::node_interfaces::NodeParametersInterface::SharedPtr node_param_interface_;
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base_interface_;

private:
  std::vector<std::string> parameters_;
  std::unordered_set<std::string> deprecated_parameters_;

  rclcpp::node_interfaces::PreSetParametersCallbackHandle::SharedPtr
    pre_set_parameter_callback_handle_;

  int imdecodeFlagFromConfig();

  void declareParameter(
    const std::string & base_name,
    const ParameterDefinition & definition);

  void preSetParametersCallback(std::vector<rclcpp::Parameter> & parameters);
};
}  // namespace compressed_image_transport

#endif  // COMPRESSED_IMAGE_TRANSPORT__COMPRESSED_SUBSCRIBER_HPP_
