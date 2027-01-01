// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <cstdint>
#include <functional>

#include <rclcpp_action/client.hpp>
#include <rclcpp_action/create_client.hpp>

#include <tobas_mission_items/mission.hpp>
#include <tobas_node/node.hpp>
#include <tobas_ros2_tools/qos.hpp>
#include <tobas_std_tools/byte.hpp>

#include <tobas_mission_msgs/action/execute_mission.hpp>
#include <tobas_msgs/msg/arming.hpp>
#include <tobas_msgs/msg/landed_state.hpp>
#include <tobas_msgs/msg/vehicle_health.hpp>
#include <tobas_msgs/srv/set_arm.hpp>
#include <tobas_msgs_adapter/rc_input.hpp>

namespace tobas
{
namespace
{
enum State
{
  kNoFailSafe,
  kReturnToLaunch,
  kLand,
};

const char* stateName(State _state)
{
  switch (_state) {
    case kNoFailSafe:
      return "No fail-safe";
    case kReturnToLaunch:
      return "RTL";
    case kLand:
      return "Land";
    default:
      return "INVALID";
  }
}
}  // namespace

class FailsafeExecutorNode : public BaseNode
{
  using self = FailsafeExecutorNode;
  using super = BaseNode;

  using Action = tobas_mission_msgs::action::ExecuteMission;
  using Client = rclcpp_action::Client<Action>;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Action>;

public:
  explicit FailsafeExecutorNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions());

private:
  State state_ = kNoFailSafe;
  uint64_t request_id_ = 0;

  tobas_msgs::msg::VehicleHealth::ConstSharedPtr health_;
  tobas_msgs::msg::Arming::ConstSharedPtr arming_;
  tobas_msgs::RCInput::ConstSharedPtr rcin_;
  tobas_msgs::msg::LandedState::ConstSharedPtr landed_;

  ros2::SubscriberPtr<tobas_msgs::msg::VehicleHealth> health_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::Arming> arming_sub_;
  ros2::SubscriberPtr<tobas_msgs::RCInput> rcin_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::LandedState> landed_sub_;

  ros2::ServiceClientPtr<tobas_msgs::srv::SetArm> set_arm_sc_;
  ros2::ActionClientPtr<Action> mission_ac_;

  bool isManualControlEnabled() const;
  bool isMissionReady() const;
  bool isLandReady() const;

  void startMission(State _state);
  bool isCurrentRequest(State _state, uint64_t _request_id) const;
  void goalResponseCb(State _state, uint64_t _request_id, const GoalHandle::SharedPtr& _gh);
  void resultCb(State _state, uint64_t _request_id, const GoalHandle::WrappedResult& _res);
  void handleMissionFailure();
  void disarm();

  void vehicleHealthCb(const tobas_msgs::msg::VehicleHealth::ConstSharedPtr& _health);
  void armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming);
  void rcInputCb(const tobas_msgs::RCInput::ConstSharedPtr& _rcin);
  void landedCb(const tobas_msgs::msg::LandedState::ConstSharedPtr& _landed);
};

FailsafeExecutorNode::FailsafeExecutorNode(const rclcpp::NodeOptions& _options)
  : super("failsafe_executor", nodeOptions_Default(_options))
{
  health_sub_ = createSubscriber(topic::kVehicleHealth, &self::vehicleHealthCb, this);
  arming_sub_ = createSubscriber(topic::kArming, &self::armingCb, this);
  rcin_sub_ = createSubscriber(topic::kRcInput, &self::rcInputCb, this);
  landed_sub_ = createSubscriber(topic::kLanded, &self::landedCb, this, ros2::qos::LatchedStateQoS());

  set_arm_sc_ = create_client<tobas_msgs::srv::SetArm>(service::kSetArm);
  mission_ac_ = rclcpp_action::create_client<Action>(this, action::kExecuteMission);
}

bool FailsafeExecutorNode::isManualControlEnabled() const
{
  // Only FAILED overrides the enable switch.
  // When monitoring is disabled (IGNORED), the last valid switch state still applies even if RC updates stop.
  return health_ && health_->radio_link != tobas_msgs::msg::VehicleHealth::FAILED && rcin_ && rcin_->enable;
}

bool FailsafeExecutorNode::isMissionReady() const
{
  const auto armed = arming_ && arming_->data;
  const auto auto_mode = !isManualControlEnabled();
  const auto alt_available = health_ && health_->vertical_position_accuracy == tobas_msgs::msg::VehicleHealth::PASSED;
  return armed && auto_mode && alt_available;
}

bool FailsafeExecutorNode::isLandReady() const
{
  const auto mission_ready = isMissionReady();
  using LS = tobas_msgs::msg::LandedState;
  const auto airborne = landed_ && (landed_->state == LS::AIRBORNE || landed_->state == LS::LANDING_SUSPECT);
  return mission_ready && airborne;
}

void FailsafeExecutorNode::startMission(State _state)
{
  tobas_mission_msgs::msg::MissionItem mission_item;
  switch (_state) {
    case kNoFailSafe:
      return;
    case kReturnToLaunch:
      mission_item.type = mission::kReturnToLaunch;
      mission_item.data = st::toBytes(mission::ReturnToLaunch());
      break;
    case kLand:
      mission_item.type = mission::kLand;
      mission_item.data = st::toBytes(mission::Land());
      break;
  }

  Action::Goal goal;
  goal.mission.items.push_back(mission_item);
  goal.priority.data = tobas_mission_msgs::msg::Priority::DEFENSIVE;

  const auto request_id = ++request_id_;
  Client::SendGoalOptions opts;
  opts.goal_response_callback = std::bind_front(&self::goalResponseCb, this, _state, request_id);
  opts.result_callback = std::bind_front(&self::resultCb, this, _state, request_id);

  mission_ac_->async_send_goal(goal, opts);
  state_ = _state;
}

bool FailsafeExecutorNode::isCurrentRequest(State _state, uint64_t _request_id) const
{
  // A delayed response can belong to an earlier request of the same type.
  return state_ == _state && request_id_ == _request_id;
}

void FailsafeExecutorNode::goalResponseCb(State _state, uint64_t _request_id, const GoalHandle::SharedPtr& _gh)
{
  if (!isCurrentRequest(_state, _request_id)) {
    return;
  }

  if (!_gh) {
    TOBAS_ERROR(stateName(_state), " mission was rejected by the executor.");
    handleMissionFailure();
  }
}

void FailsafeExecutorNode::resultCb(State _state, uint64_t _request_id, const GoalHandle::WrappedResult& _res)
{
  if (!isCurrentRequest(_state, _request_id)) {
    return;
  }

  switch (_res.code) {
    case rclcpp_action::ResultCode::SUCCEEDED: {
      // The arming callback clears the state after disarming.
      return;
    }
    case rclcpp_action::ResultCode::CANCELED: {
      break;
    }
    case rclcpp_action::ResultCode::ABORTED: {
      const auto& error_code = _res.result->error_code.data;
      const auto& error_msg = _res.result->error_message;
      const auto log_abort = [&]
      { TOBAS_ERROR(stateName(_state), " mission was aborted (code ", static_cast<int>(error_code), "): ", error_msg); };
      switch (error_code) {
        case tobas_mission_msgs::msg::ErrorCode::MISSION_SUPERSEDED:
          return;
        case tobas_mission_msgs::msg::ErrorCode::MANUAL_OVERRIDE:
          break;
        case tobas_mission_msgs::msg::ErrorCode::ACCEPTANCE_TIMEOUT:
        case tobas_mission_msgs::msg::ErrorCode::OTHER_ERROR:
          log_abort();
          handleMissionFailure();
          return;
        case tobas_mission_msgs::msg::ErrorCode::NO_ERROR:
        case tobas_mission_msgs::msg::ErrorCode::INVALID_VEHICLE_STATE:
        default:
          log_abort();
          break;
      }
      break;
    }
    case rclcpp_action::ResultCode::UNKNOWN:
    default: {
      TOBAS_ERROR(stateName(_state), " mission returned an unknown result code: ", static_cast<int>(_res.code));
      break;
    }
  }

  state_ = kNoFailSafe;
}

void FailsafeExecutorNode::handleMissionFailure()
{
  if (state_ == kReturnToLaunch && isLandReady()) {
    // FIXME: The interface node can get stuck if action goals are sent in quick succession.
    startMission(kLand);
    return;
  }

  // A failed landing does not confirm ground contact. Re-evaluate on the next health update.
  state_ = kNoFailSafe;
}

void FailsafeExecutorNode::disarm()
{
  const auto req = std::make_shared<tobas_msgs::srv::SetArm::Request>();
  req->arming = false;
  set_arm_sc_->async_send_request(req);
}

void FailsafeExecutorNode::vehicleHealthCb(const tobas_msgs::msg::VehicleHealth::ConstSharedPtr& _health)
{
  using VH = tobas_msgs::msg::VehicleHealth;
  using LS = tobas_msgs::msg::LandedState;

  health_ = _health;

  // Fail-safe does not activate when the vehicle is not armed.
  if (!arming_ || !arming_->data) {
    return;
  }

  const auto voltage_too_low = (_health->battery_voltage == VH::FAILED);
  const auto radio_link_lost = (_health->radio_link == VH::FAILED);
  const auto rotor_link_lost = (_health->rotor_links == VH::FAILED);
  const auto gnss_fix_lost = (_health->gnss_fix == VH::FAILED);
  const auto gnss_fixed = (_health->gnss_fix == VH::PASSED);
  const auto horizontal_position_accurate = (_health->horizontal_position_accuracy == VH::PASSED);

  const auto landed = landed_ && landed_->state == LS::LANDED;
  const auto manual_ctrl_enabled = isManualControlEnabled();
  const auto land_ready = isLandReady();
  const auto rtl_ready = isMissionReady() && gnss_fixed && horizontal_position_accurate;

  switch (state_) {
    case kNoFailSafe: {
      // Update fail-safe state.
      if (voltage_too_low) {
        if (landed) {
          TOBAS_WARN("Battery fail-safe activated: disarming because the vehicle is already landed.");
          disarm();
        }
        else if (land_ready) {
          TOBAS_WARN("Battery fail-safe activated: starting landing.");
          startMission(kLand);
        }
      }
      else if (radio_link_lost) {
        if (landed) {
          TOBAS_WARN("Radio fail-safe activated: disarming because the vehicle is already landed.");
          disarm();
        }
        else if (rtl_ready) {
          TOBAS_WARN("Radio fail-safe activated: starting return to launch.");
          startMission(kReturnToLaunch);
        }
        else if (land_ready) {
          TOBAS_WARN("Radio fail-safe activated: landing in place because horizontal position is inaccurate.");
          startMission(kLand);
        }
      }
      else if (rotor_link_lost) {
        if (landed) {
          TOBAS_WARN("Rotor fail-safe activated: disarming because the vehicle is already landed.");
          disarm();
        }
        else if (rtl_ready) {
          TOBAS_WARN("Rotor fail-safe activated: starting return to launch.");
          startMission(kReturnToLaunch);
        }
        else if (land_ready) {
          TOBAS_WARN("Rotor fail-safe activated: landing in place because horizontal position is inaccurate.");
          startMission(kLand);
        }
      }
      else if (gnss_fix_lost) {
        if (landed) {
          TOBAS_WARN("GNSS fail-safe activated: disarming because the vehicle is already landed.");
          disarm();
        }
        else if (land_ready) {
          TOBAS_WARN("GNSS fail-safe activated: landing in place because GNSS lost its 3D fix.");
          startMission(kLand);
        }
      }

      break;
    }
    case kReturnToLaunch: {
      // Cancel fail-safe when manual control is enabled.
      if (manual_ctrl_enabled) {
        TOBAS_INFO("Fail-safe was canceled because the manual control was enabled.");
        mission_ac_->async_cancel_all_goals();
        state_ = kNoFailSafe;
        break;
      }

      // Update fail-safe state.
      if (voltage_too_low && land_ready) {
        TOBAS_WARN("Battery fail-safe activated during RTL: switching to landing.");
        startMission(kLand);
      }
      else if (gnss_fix_lost && land_ready) {
        TOBAS_WARN("GNSS fail-safe activated during RTL: switching to landing.");
        startMission(kLand);
      }

      break;
    }
    case kLand: {
      // Cancel fail-safe when manual control is enabled.
      if (manual_ctrl_enabled) {
        TOBAS_INFO("Fail-safe was canceled because the manual control was enabled.");
        mission_ac_->async_cancel_all_goals();
        state_ = kNoFailSafe;
        break;
      }

      break;
    }
    default: {
      throw;
    }
  }
}

void FailsafeExecutorNode::armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming)
{
  if (!arming_) {
    arming_ = _arming;
    return;
  }

  if (arming_->data && !_arming->data) {
    // All fail-safe paths converge to disarming, so fail-safe can be considered finished once disarmed.
    switch (state_) {
      case kNoFailSafe:
        break;
      case kReturnToLaunch:
        state_ = kNoFailSafe;
        break;
      case kLand:
        state_ = kNoFailSafe;
        break;
      default:
        throw;
    }
  }

  arming_ = _arming;
}

void FailsafeExecutorNode::rcInputCb(const tobas_msgs::RCInput::ConstSharedPtr& _rcin)
{
  if (_rcin->status == tobas_msgs::msg::RCInput::STATUS_OK) {
    rcin_ = _rcin;
  }
  else if (_rcin->status == tobas_msgs::msg::RCInput::STATUS_FAILSAFE) {
    rcin_.reset();
  }
}

void FailsafeExecutorNode::landedCb(const tobas_msgs::msg::LandedState::ConstSharedPtr& _landed)
{
  landed_ = _landed;
}
}  // namespace tobas

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::FailsafeExecutorNode)
