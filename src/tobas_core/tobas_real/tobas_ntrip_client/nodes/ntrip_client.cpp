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
  ros2::TimerPtr check_init_result_timer_, poll_rtcm_packet_timer_, send_cur_pos_timer_;

  NtripClient ntrip_client_;

  bool loadConfig();
  std::expected<void, std::string> saveConfig(const Config& _config);

  NtripClient::InitializationFuture initializeCaster(const Config& _config);
  void checkInitializationResult();

  bool positionAvailable() const;
  void startCommunication();
  void stopCommunication();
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

  check_init_result_timer_ = createTimer(100ms, &self::checkInitializationResult, this, false);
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

NtripClient::InitializationFuture NtripClientNode::initializeCaster(const Config& _config)
{
  std::optional<NtripClient::Position> position;
  if (positionAvailable()) {
    position = NtripClient::Position{ gnss_->latitude, gnss_->longitude };
  }

  TOBAS_INFO("Connecting to the NTRIP caster...");
  return ntrip_client_.initialize(
    _config.params.server_host,
    _config.params.server_port,
    _config.params.mount_point,
    _config.params.user_name,
    _config.password,
    position,
    kInitializationTimeout);
}

void NtripClientNode::checkInitializationResult()
{
  // Stop polling if there is no initialization result to check.
  if (!init_result_.valid()) {
    TOBAS_ERROR("Cannot check the NTRIP initialization result because the future is invalid.");
    check_init_result_timer_->cancel();
    return;
  }

  // Poll the future without blocking the ROS executor.
  if (init_result_.wait_for(0s) == std::future_status::ready) {
    const auto result = init_result_.get();
    if (result) {
      TOBAS_INFO("Successfully connected to the NTRIP caster.");
      startCommunication();
    }
    else {
      TOBAS_ERROR(result.error());
    }

    check_init_result_timer_->cancel();
  }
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

  check_init_result_timer_->cancel();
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

void NtripClientNode::gnssCb(const tobas_msgs::Gnss::ConstSharedPtr& _gnss)
{
  gnss_ = _gnss;

  // Connect when a GNSS fix is available, spacing attempts using ROS time.
  const auto disconnected = ntrip_client_.status() == NtripClient::Status::kDisconnected;
  const auto initializing = init_result_.valid();
  if (config_ && disconnected && !initializing && positionAvailable()) {
    const auto cur_time = now();
    if (!last_init_time_ || cur_time - *last_init_time_ > kInitializationTimeout) {
      init_result_ = initializeCaster(*config_);
      check_init_result_timer_->reset();
      last_init_time_ = cur_time;
    }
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
  // A matching active connection has already verified the requested settings.
  const Config config{ _req->params, _req->password };
  if (config == config_ && ntrip_client_.status() == NtripClient::Status::kConnected) {
    _res->success = true;
    _res->message = "NTRIP parameters already match the requested values.";
    return;
  }

  // Close the current connection before testing the requested settings.
  disconnectCaster();
  auto result = initializeCaster(config).get();  // Wait for result.

  // Close the settings probe before saving so the caster does not wait for GGA.
  const auto validate_only = !positionAvailable();
  if (validate_only) {
    disconnectCaster();
    TOBAS_INFO("NTRIP settings check finished. A 2D GNSS fix is required to start streaming.");
  }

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

  // Start RTCM reception and GGA updates after applying settings if the connection was kept.
  if (result && !validate_only) {
    startCommunication();
  }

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
