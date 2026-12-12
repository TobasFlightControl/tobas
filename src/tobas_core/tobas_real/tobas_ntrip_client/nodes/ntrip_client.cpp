// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <chrono>
#include <expected>
#include <filesystem>
#include <future>
#include <memory>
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

constexpr auto kInitializationTimeout = 5s;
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

    bool operator==(const Config&) const = default;
  };

  std::optional<Config> config_;
  NtripClient::InitializationFuture init_result_;
  std::optional<rclcpp::Time> last_init_time_;
  tobas_msgs::Gnss::ConstSharedPtr gnss_;

  ptree::PropertyTree pt_;

  ros2::PublisherPtr<tobas_real_msgs::msg::RtcmPacket> rtcm_pub_;
  ros2::SubscriberPtr<tobas_msgs::Gnss> gnss_sub_;
  ros2::ServiceServerPtr<GetParams> get_params_ss_;
  ros2::ServiceServerPtr<SetParams> set_params_ss_;
  ros2::ServiceServerPtr<ClearParams> clear_params_ss_;
  ros2::TimerPtr connection_timer_, poll_rtcm_packet_timer_, send_cur_pos_timer_;

  NtripClient ntrip_client_;

  bool loadConfig();
  std::expected<void, std::string> saveConfig(const Config& _config);

  NtripClient::InitializationFuture initializeCaster(const Config& _config);
  void finishInitialization(const std::expected<void, std::string>& _result);

  bool positionAvailable() const;
  void startCommunication();
  void stopCommunication();
  void updateConnection();
  void disconnectCaster();
  void pollRtcmPacket();
  void sendCurrentPosition();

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

  connection_timer_ = createTimer(100ms, &self::updateConnection, this);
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
  auto updated = pt_;
  updated.set(kServerHostKey, _config.params.server_host);
  updated.set(kServerPortKey, _config.params.server_port);
  updated.set(kMountPointKey, _config.params.mount_point);
  updated.set(kUserNameKey, _config.params.user_name);
  updated.set(kPasswordKey, _config.password);

  if (auto result = updated.save(); !result) {
    return result;
  }

  pt_ = std::move(updated);
  return {};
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
  init_result_ = {};
  last_init_time_.reset();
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

NtripClient::InitializationFuture NtripClientNode::initializeCaster(const Config& _config)
{
  std::optional<NtripClient::Position> position;
  if (positionAvailable()) {
    position = NtripClient::Position{ gnss_->latitude, gnss_->longitude };
  }

  TOBAS_INFO("Connecting to the NTRIP caster...");
  last_init_time_ = now();
  return ntrip_client_.initialize(
    _config.params.server_host,
    _config.params.server_port,
    _config.params.mount_point,
    _config.params.user_name,
    _config.password,
    position,
    kInitializationTimeout);
}

void NtripClientNode::updateConnection()
{
  // Handle completion in the same callback group as the settings services and RTCM timer.
  if (init_result_.valid()) {
    if (init_result_.wait_for(0s) == std::future_status::ready) {
      finishInitialization(init_result_.get());
    }
    return;
  }

  // Attempt an automatic connection only when settings are saved and the client is disconnected.
  if (!config_ || ntrip_client_.status() != NtripClient::Status::kDisconnected) {
    return;
  }

  // Use elapsed ROS time to space out connection attempts.
  if (last_init_time_ && now() - *last_init_time_ < kInitializationTimeout) {
    return;
  }

  // Start the connection attempt and check its result on a later timer tick.
  init_result_ = initializeCaster(*config_);
}

void NtripClientNode::finishInitialization(const std::expected<void, std::string>& _result)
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
  // Reuse the active connection when the requested settings match.
  const Config config{ _req->params, _req->password };
  if (config == config_ && ntrip_client_.status() == NtripClient::Status::kConnected) {
    _res->success = true;
    _res->message = "NTRIP parameters already match the requested values.";
    return;
  }

  // Close the current connection before testing the requested settings.
  disconnectCaster();
  auto result = initializeCaster(config).get();

  // Save changed settings only after the connection succeeds.
  if (result && config_ != config) {
    if (const auto saved = saveConfig(config); saved) {
      config_ = std::move(config);
    }
    else {
      result = std::unexpected("Failed to save NTRIP parameters: " + saved.error());
      disconnectCaster();
    }
  }

  // Start RTCM reception and GGA updates once the settings have been applied.
  finishInitialization(result);

  // Return connection or save errors to the service caller.
  _res->success = result.has_value();
  if (!result) {
    _res->message = std::move(result.error());
  }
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
