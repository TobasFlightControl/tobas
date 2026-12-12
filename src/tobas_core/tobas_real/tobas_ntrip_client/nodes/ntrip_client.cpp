// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <expected>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>

#include <tobas_constants/path.hpp>
#include <tobas_constants/ros.hpp>
#include <tobas_linux/core.hpp>
#include <tobas_node/node.hpp>
#include <tobas_property_tree/property_tree.hpp>
#include <tobas_real_common/ros_interface.hpp>
#include <tobas_ros2_tools/qos.hpp>
#include <tobas_ros2_tools/util.hpp>

#include <std_srvs/srv/trigger.hpp>

#include <tobas_msgs_adapter/gnss.hpp>
#include <tobas_real_msgs/msg/ntrip_client_params.hpp>
#include <tobas_real_msgs/msg/rtcm_packet.hpp>
#include <tobas_real_msgs/srv/get_ntrip_client_params.hpp>
#include <tobas_real_msgs/srv/set_ntrip_client_params.hpp>

#include "tobas_ntrip_client/nmea_utils.hpp"
#include "tobas_ntrip_client/ntrip_client.hpp"

using namespace std::chrono_literals;
namespace fs = std::filesystem;

namespace tobas::ntrip
{
namespace
{
constexpr char kConfigFileName[] = "ntrip_client.json";
constexpr char kServerHostKey[] = "server_host";
constexpr char kServerPortKey[] = "server_port";
constexpr char kMountPointKey[] = "mount_point";
constexpr char kUserNameKey[] = "user_name";
constexpr char kPasswordKey[] = "password";
}  // namespace

class NtripClientNode : public BaseNode
{
  using self = NtripClientNode;
  using super = BaseNode;
  using Params = tobas_real_msgs::msg::NtripClientParams;
  using GetParams = tobas_real_msgs::srv::GetNtripClientParams;
  using SetParams = tobas_real_msgs::srv::SetNtripClientParams;
  using ClearParams = std_srvs::srv::Trigger;

public:
  explicit NtripClientNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions());

private:
  struct Config
  {
    Params params;
    std::string password;
  };
  std::optional<Config> config_;

  tobas_msgs::Gnss::ConstSharedPtr gnss_;
  std::optional<rclcpp::Time> last_initialize_time_;

  ptree::PropertyTree pt_;

  ros2::PublisherPtr<tobas_real_msgs::msg::RtcmPacket> rtcm_pub_;
  ros2::SubscriberPtr<tobas_msgs::Gnss> gnss_sub_;
  ros2::ServiceServerPtr<GetParams> get_params_ss_;
  ros2::ServiceServerPtr<SetParams> set_params_ss_;
  ros2::ServiceServerPtr<ClearParams> clear_params_ss_;
  ros2::TimerPtr poll_rtcm_packet_timer_, send_cur_pos_timer_;

  // Join the initialization worker before destroying the timers referenced by its callback.
  NtripClient ntrip_client_;

  bool loadConfig();
  std::expected<void, std::string> saveConfig(const Config& _config);

  bool positionAvailable() const;
  void startCommunication();
  void stopCommunication();
  void disconnectCaster();
  void pollRtcmPacket();
  void sendCurrentPosition();
  void onNtripClientInitializationFinished(const std::expected<void, std::string>& _result);

  void gnssCb(const tobas_msgs::Gnss::ConstSharedPtr& _gnss);
  void getParamsCb(const GetParams::Request::ConstSharedPtr&, const GetParams::Response::SharedPtr& _res);
  void setParamsCb(const SetParams::Request::ConstSharedPtr& _req, const SetParams::Response::SharedPtr& _res);
  void clearParamsCb(const ClearParams::Request::ConstSharedPtr&, const ClearParams::Response::SharedPtr& _res);
};

NtripClientNode::NtripClientNode(const rclcpp::NodeOptions& _options)
  : super("ntrip_client", nodeOptions_Default(_options))
{
  const auto cfg_dir = linux::isSuperUser() ? fs::path(kConfigDirRoot) : ros2::expandUser(kConfigDirHome);
  if (const auto result = pt_.initialize((cfg_dir / kConfigFileName)); !result) {
    TOBAS_ERROR("Failed to initialize property tree: ", result.error(), ". This node will not work.");
    return;
  }

  if (!loadConfig()) {
    TOBAS_WARN("NTRIP parameters are not set.");
  }

  rtcm_pub_ =
    createPublisher<tobas_real_msgs::msg::RtcmPacket>(real::topic::kRtcmCorrection, ros2::qos::ReliableStreamQoS());

  gnss_sub_ = createSubscriber<tobas_msgs::Gnss>(topic::kGnss, &self::gnssCb, this);

  get_params_ss_ = createService<GetParams>(real::service::kGetNtripParams, &self::getParamsCb, this);
  set_params_ss_ = createService<SetParams>(real::service::kSetNtripParams, &self::setParamsCb, this);
  clear_params_ss_ = createService<ClearParams>(real::service::kClearNtripParams, &self::clearParamsCb, this);

  poll_rtcm_packet_timer_ = createTimer(20ms, &self::pollRtcmPacket, this, false);
  send_cur_pos_timer_ = createTimer(1s, &self::sendCurrentPosition, this, false);
}

bool NtripClientNode::loadConfig()
{
  Config config;
  if (!pt_.get(kServerHostKey, config.params.server_host)) {
    return false;
  }
  if (!pt_.get(kServerPortKey, config.params.server_port)) {
    return false;
  }
  if (!pt_.get(kMountPointKey, config.params.mount_point)) {
    return false;
  }
  if (!pt_.get(kUserNameKey, config.params.user_name)) {
    return false;
  }
  if (!pt_.get(kPasswordKey, config.password)) {
    return false;
  }

  config_ = std::move(config);
  return true;
}

std::expected<void, std::string> NtripClientNode::saveConfig(const Config& _config)
{
  pt_.set(kServerHostKey, _config.params.server_host);
  pt_.set(kServerPortKey, _config.params.server_port);
  pt_.set(kMountPointKey, _config.params.mount_point);
  pt_.set(kUserNameKey, _config.params.user_name);
  pt_.set(kPasswordKey, _config.password);

  return pt_.save();
}

bool NtripClientNode::positionAvailable() const
{
  return gnss_ && gnss_->fix_type >= tobas_msgs::msg::Gnss::FIX_2D;
}

void NtripClientNode::startCommunication()
{
  poll_rtcm_packet_timer_->reset();
  send_cur_pos_timer_->reset();
}

void NtripClientNode::stopCommunication()
{
  poll_rtcm_packet_timer_->cancel();
  send_cur_pos_timer_->cancel();
}

void NtripClientNode::disconnectCaster()
{
  ntrip_client_.disconnect();
  stopCommunication();
  last_initialize_time_.reset();
}

void NtripClientNode::pollRtcmPacket()
{
  if (ntrip_client_.status() != NtripClient::Status::kConnected) {
    return;
  }

  const auto packets = ntrip_client_.receiveRtcmData();
  if (!packets) {
    TOBAS_ERROR(packets.error());
    stopCommunication();
    return;
  }

  for (const auto& packet : *packets) {
    auto msg = std::make_unique<tobas_real_msgs::msg::RtcmPacket>();
    msg->header.stamp = now();
    msg->data = std::move(packet);
    rtcm_pub_->publish(std::move(msg));
  }
}

void NtripClientNode::sendCurrentPosition()
{
  if (ntrip_client_.status() != NtripClient::Status::kConnected || !positionAvailable()) {
    return;
  }

  const auto gga = nmea::createGgaSentence(*gnss_);
  if (const auto result = ntrip_client_.sendNmeaGga(gga); !result) {
    TOBAS_ERROR(result.error());
    stopCommunication();
  }
}

void NtripClientNode::onNtripClientInitializationFinished(const std::expected<void, std::string>& _result)
{
  if (_result) {
    TOBAS_INFO("Successfully connected to the NTRIP caster.");
    startCommunication();
  }
  else {
    TOBAS_ERROR(_result.error());
  }
}

void NtripClientNode::gnssCb(const tobas_msgs::Gnss::ConstSharedPtr& _gnss)
{
  gnss_ = _gnss;

  // Attempt NTRIP initialization when a GNSS position is available and the client is disconnected and idle.
  if (config_ && ntrip_client_.status() == NtripClient::Status::kDisconnected && positionAvailable()) {
    const auto cur_time = now();
    constexpr auto kInitializationInterval = 5s;
    if (last_initialize_time_ && cur_time - *last_initialize_time_ < kInitializationInterval) {
      return;
    }

    TOBAS_INFO("Connecting to the NTRIP caster...");
    constexpr auto kInitializationTimeout = 5s;
    ntrip_client_.initialize(
      config_->params.server_host,
      config_->params.server_port,
      config_->params.mount_point,
      config_->params.user_name,
      config_->password,
      gnss_->latitude,
      gnss_->longitude,
      kInitializationTimeout,
      std::bind(&self::onNtripClientInitializationFinished, this, std::placeholders::_1));

    last_initialize_time_ = cur_time;
  }
}

void NtripClientNode::getParamsCb(const GetParams::Request::ConstSharedPtr&, const GetParams::Response::SharedPtr& _res)
{
  _res->success = config_.has_value();
  if (_res->success) {
    _res->params = config_->params;
  }
}

void NtripClientNode::setParamsCb(
  const SetParams::Request::ConstSharedPtr& _req,
  const SetParams::Response::SharedPtr& _res)
{
  // Keep the current connection when the requested parameters are already active.
  if (config_ && config_->params == _req->params && config_->password == _req->password) {
    _res->success = true;
    _res->message = "NTRIP parameters already match the requested values.";
    return;
  }

  // Persist the requested parameters before using them for connections.
  Config config{ _req->params, _req->password };
  if (const auto result = saveConfig(config); !result) {
    _res->success = false;
    _res->message = "Failed to save NTRIP parameters: " + result.error();
    return;
  }
  config_ = std::move(config);

  // Close the current connection and allow the next GNSS fix to trigger a new attempt.
  disconnectCaster();

  _res->success = true;
  _res->message.clear();
}

void NtripClientNode::clearParamsCb(
  const ClearParams::Request::ConstSharedPtr&,
  const ClearParams::Response::SharedPtr& _res)
{
  // Remove the caster connection settings and credentials from the property tree.
  auto previous = pt_;
  bool changed = false;
  for (const auto key : { kServerHostKey, kServerPortKey, kMountPointKey, kUserNameKey, kPasswordKey }) {
    changed |= pt_.erase(key);
  }

  // Rewrite the configuration file only when an NTRIP key was removed.
  if (changed) {
    if (const auto result = pt_.save(); !result) {
      pt_ = std::move(previous);
      _res->success = false;
      _res->message = "Failed to clear NTRIP parameters: " + result.error();
      return;
    }
  }

  // Discard the active settings and stop the caster connection until new settings are saved.
  config_.reset();
  disconnectCaster();

  _res->success = true;
  _res->message.clear();
}
}  // namespace tobas::ntrip

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::ntrip::NtripClientNode)
