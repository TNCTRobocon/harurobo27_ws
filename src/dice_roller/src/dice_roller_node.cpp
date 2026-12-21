#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "can_msgs/msg/frame.hpp"
#include "dice_roller/action/execute.hpp"
#include "dice_roller/action/expand.hpp"
#include "dice_roller/axis_direction.hpp"
#include "dice_roller/can_codec.hpp"
#include "dice_roller/gripper_protocol.hpp"
#include "dice_roller/rotation_table.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "weed_pointer/srv/set_dice_faces.hpp"

using namespace std::chrono_literals;

class DiceRollerNode final : public rclcpp::Node
{
public:
  using Expand = dice_roller::action::Expand;
  using Execute = dice_roller::action::Execute;
  using GoalHandleExpand = rclcpp_action::ServerGoalHandle<Expand>;
  using GoalHandleExecute = rclcpp_action::ServerGoalHandle<Execute>;
  using Trigger = std_srvs::srv::Trigger;
  using SetDiceFaces = weed_pointer::srv::SetDiceFaces;
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  DiceRollerNode()
  : Node("dice_roller_node")
  {
    can_rx_topic_ = declare_parameter<std::string>("can_rx_topic", "/can_rx");
    can_tx_topic_ = declare_parameter<std::string>("can_tx_topic", "/can_tx");
    dice_faces_service_name_ = declare_parameter<std::string>(
      "dice_faces_service_name", "/weed_pointer/set_dice_faces");
    expand_action_name_ = declare_parameter<std::string>(
      "expand_action_name", "/dice_roller/expand");
    execute_action_name_ = declare_parameter<std::string>(
      "execute_action_name", "/dice_roller/execute");
    start_service_name_ = declare_parameter<std::string>(
      "start_service_name", "/dice_roller/start");
    end_service_name_ = declare_parameter<std::string>(
      "end_service_name", "/dice_roller/end");

    control_period_ms_ = declare_parameter<int>("control_period_ms", 10);
    command_period_ms_ = declare_parameter<int>("can_command_period_ms", 50);
    feedback_timeout_sec_ = declare_parameter<double>("feedback_timeout_sec", 1.0);
    feedback_stable_time_sec_ = declare_parameter<double>("feedback_stable_time_sec", 0.10);
    rotation_tolerance_deg_ = declare_parameter<double>("rotation_tolerance_deg", 2.0);
    lift_tolerance_mm_ = declare_parameter<double>("lift_position_tolerance_mm", 3.0);
    rotation_timeout_sec_ = declare_parameter<double>("rotation_timeout_sec", 10.0);
    lift_timeout_sec_ = declare_parameter<double>("lift_timeout_sec", 10.0);
    gripper_timeout_sec_ = declare_parameter<double>("gripper_timeout_sec", 5.0);
    gripper_close_command_ = declare_parameter<int>("gripper_close_command", 3);
    gripper_close_wait_sec_ = declare_parameter<double>("gripper_close_wait_sec", 0.0);
    service_call_timeout_sec_ = declare_parameter<double>("service_call_timeout_sec", 3.0);

    rotation_direction_sign_ = declare_parameter<int>("rotation_direction_sign", 1);
    lift_direction_sign_ = declare_parameter<int>("lift_direction_sign", 1);

    expand_angle_deg_ = declare_parameter<double>("expand_angle_deg", 0.0);
    expand_lift_position_mm_ = declare_parameter<double>("expand_lift_position_mm", 0.0);
    execute_lift_position_mm_ = declare_parameter<double>("execute_lift_position_mm", 200.0);
    front_lift_position_mm_ = declare_parameter<double>("front_lift_position_mm", 250.0);
    back_lift_position_mm_ = declare_parameter<double>("back_lift_position_mm", 10.0);

    validate_parameters();

    can_tx_pub_ = create_publisher<can_msgs::msg::Frame>(
      can_tx_topic_, rclcpp::QoS(20).reliable());

    can_rx_sub_ = create_subscription<can_msgs::msg::Frame>(
      can_rx_topic_, rclcpp::QoS(200),
      std::bind(&DiceRollerNode::on_can_frame, this, std::placeholders::_1));

    dice_faces_service_ = create_service<SetDiceFaces>(
      dice_faces_service_name_,
      std::bind(
        &DiceRollerNode::on_set_dice_faces, this,
        std::placeholders::_1, std::placeholders::_2));

    start_client_ = create_client<Trigger>(start_service_name_);
    end_client_ = create_client<Trigger>(end_service_name_);

    expand_action_server_ = rclcpp_action::create_server<Expand>(
      this,
      expand_action_name_,
      std::bind(&DiceRollerNode::handle_expand_goal, this,
        std::placeholders::_1, std::placeholders::_2),
      std::bind(&DiceRollerNode::handle_expand_cancel, this, std::placeholders::_1),
      std::bind(&DiceRollerNode::handle_expand_accepted, this, std::placeholders::_1));

    execute_action_server_ = rclcpp_action::create_server<Execute>(
      this,
      execute_action_name_,
      std::bind(&DiceRollerNode::handle_execute_goal, this,
        std::placeholders::_1, std::placeholders::_2),
      std::bind(&DiceRollerNode::handle_execute_cancel, this, std::placeholders::_1),
      std::bind(&DiceRollerNode::handle_execute_accepted, this, std::placeholders::_1));

    control_timer_ = create_wall_timer(
      std::chrono::milliseconds(control_period_ms_),
      std::bind(&DiceRollerNode::on_control_timer, this));

    RCLCPP_INFO(
      get_logger(),
      "dice_roller ready: RX=%s TX=%s faces_service=%s expand=%s execute=%s start=%s end=%s",
      can_rx_topic_.c_str(), can_tx_topic_.c_str(),
      dice_faces_service_name_.c_str(), expand_action_name_.c_str(),
      execute_action_name_.c_str(), start_service_name_.c_str(), end_service_name_.c_str());
    RCLCPP_INFO(
      get_logger(), "Gripper close CAN command (ID 0x1A2): %d", gripper_close_command_);
    RCLCPP_INFO(
      get_logger(),
      "Waiting for initial valid rotation/lift feedback to capture the relative-coordinate origin.");
  }

private:
  enum class ActionKind
  {
    NONE,
    EXPAND,
    EXECUTE
  };

  enum class Phase : uint8_t
  {
    IDLE = 0U,
    EXPAND_ALL = 1U,
    EXEC_CLOSE_GRIPPER = 2U,
    EXEC_LIFT_100 = 3U,
    EXEC_ROTATE = 4U,
    FRONT_LIFT_250 = 5U,
    FRONT_OPEN_GRIPPER = 6U,
    BACK_START_SERVICE = 7U,
    BACK_OPEN_GRIPPER = 8U,
    BACK_END_SERVICE = 9U,
    CLEANUP_END_SERVICE = 10U,
    BACK_LIFT_10 = 11U,
    NONE_LIFT_0 = 12U,
    NONE_OPEN_GRIPPER = 13U,
    EXEC_GRIPPER_CLOSE_WAIT = 14U
  };

  enum class Actuator
  {
    ROTATION,
    LIFT,
    GRIPPER
  };

  enum class TrackerStatus
  {
    RUNNING,
    COMPLETE,
    FAILED
  };

  enum class TerminalStatus
  {
    NONE,
    SUCCEEDED,
    CANCELED,
    ABORTED
  };

  struct FloatFeedback
  {
    float value{0.0F};
    TimePoint received_at{};
    bool valid{false};
  };

  struct GripperFeedback
  {
    uint8_t value{2U};
    TimePoint received_at{};
    bool valid{false};
  };

  struct CommandTracker
  {
    Actuator actuator{Actuator::ROTATION};
    float target{0.0F};
    TimePoint started_at{};
    TimePoint last_command_at{};
    TimePoint within_tolerance_since{};
    bool active{false};
    bool complete{false};
    bool command_sent{false};
    bool within_tolerance{false};
  };

  void validate_parameters()
  {
    if (!dice_roller::is_valid_axis_direction_sign(rotation_direction_sign_) ||
      !dice_roller::is_valid_axis_direction_sign(lift_direction_sign_))
    {
      throw std::invalid_argument(
        "rotation_direction_sign and lift_direction_sign must each be either 1 or -1");
    }
    if (control_period_ms_ <= 0 || command_period_ms_ <= 0) {
      throw std::invalid_argument("control_period_ms and can_command_period_ms must be > 0");
    }
    if (feedback_timeout_sec_ <= 0.0 || service_call_timeout_sec_ <= 0.0 ||
      rotation_timeout_sec_ <= 0.0 || lift_timeout_sec_ <= 0.0 ||
      gripper_timeout_sec_ <= 0.0)
    {
      throw std::invalid_argument("Timeout parameters must be > 0");
    }
    if (gripper_close_command_ != 1 && gripper_close_command_ != 3) {
      throw std::invalid_argument("gripper_close_command must be either 1 or 3");
    }
    if (!std::isfinite(gripper_close_wait_sec_) || gripper_close_wait_sec_ < 0.0) {
      throw std::invalid_argument("gripper_close_wait_sec must be finite and >= 0");
    }
    if (feedback_stable_time_sec_ < 0.0 ||
      rotation_tolerance_deg_ < 0.0 || lift_tolerance_mm_ < 0.0)
    {
      throw std::invalid_argument("Tolerances and feedback_stable_time_sec must be >= 0");
    }
    const std::array<double, 5> targets{
      expand_angle_deg_, expand_lift_position_mm_,
      execute_lift_position_mm_, front_lift_position_mm_, back_lift_position_mm_};
    if (!std::all_of(targets.begin(), targets.end(), [](const double value) {
        return std::isfinite(value);
      }))
    {
      throw std::invalid_argument("Configured target values must be finite");
    }
    if (can_rx_topic_.empty() || can_tx_topic_.empty() ||
      dice_faces_service_name_.empty() || expand_action_name_.empty() ||
      execute_action_name_.empty() || start_service_name_.empty() ||
      end_service_name_.empty())
    {
      throw std::invalid_argument("Topic, service, and action names must not be empty");
    }
  }

  static double seconds_between(const TimePoint later, const TimePoint earlier)
  {
    return std::chrono::duration<double>(later - earlier).count();
  }

  bool has_active_action() const
  {
    return active_kind_ != ActionKind::NONE;
  }

  bool feedback_is_fresh(const TimePoint now) const
  {
    const auto timeout = std::chrono::duration<double>(feedback_timeout_sec_);
    return rotation_feedback_.valid && lift_feedback_.valid && gripper_feedback_.valid &&
      now - rotation_feedback_.received_at <= timeout &&
      now - lift_feedback_.received_at <= timeout &&
      now - gripper_feedback_.received_at <= timeout;
  }

  void maybe_capture_startup_origin(const TimePoint now)
  {
    if (startup_origin_captured_ || !rotation_feedback_.valid || !lift_feedback_.valid) {
      return;
    }
    const auto timeout = std::chrono::duration<double>(feedback_timeout_sec_);
    if (now - rotation_feedback_.received_at > timeout ||
      now - lift_feedback_.received_at > timeout)
    {
      return;
    }

    // Feedback is stored in logical coordinates, so all relative targets and
    // arrival checks use one consistent axis convention.
    startup_rotation_deg_ = rotation_feedback_.value;
    startup_lift_mm_ = lift_feedback_.value;
    startup_origin_captured_ = true;

    RCLCPP_INFO(
      get_logger(),
      "Captured relative-coordinate origin: rotation=%.3f deg, lift=%.3f mm",
      startup_rotation_deg_, startup_lift_mm_);
  }

  void report_feedback_fault(const std::string & reason)
  {
    RCLCPP_ERROR(get_logger(), "Invalid CAN feedback: %s", reason.c_str());
    if (has_active_action()) {
      request_termination(TerminalStatus::ABORTED, "Feedback abnormality: " + reason);
    }
  }

  void on_can_frame(const can_msgs::msg::Frame::SharedPtr frame)
  {
    if (!frame) {
      report_feedback_fault("null CAN frame");
      return;
    }

    const bool known_id =
      frame->id == 0x2A0U || frame->id == 0x2A1U || frame->id == 0x2A2U;

    if (frame->is_error) {
      if (has_active_action()) {
        report_feedback_fault("CAN error frame received");
      }
      return;
    }
    if (!known_id) {
      return;
    }
    if (frame->is_extended || frame->is_rtr) {
      report_feedback_fault("feedback must use standard data frames");
      return;
    }

    const auto now = Clock::now();

    if (frame->id == 0x2A0U) {
      if (frame->dlc != 4U) {
        report_feedback_fault("CAN ID 0x2A0 must have DLC=4");
        return;
      }
      const float value = dice_roller::decode_float32_le(frame->data);
      if (!std::isfinite(value)) {
        report_feedback_fault("CAN ID 0x2A0 contains a non-finite angle");
        return;
      }
      rotation_feedback_.value = dice_roller::raw_axis_to_logical(
        value, rotation_direction_sign_);
      rotation_feedback_.received_at = now;
      rotation_feedback_.valid = true;
    } else if (frame->id == 0x2A1U) {
      if (frame->dlc != 4U) {
        report_feedback_fault("CAN ID 0x2A1 must have DLC=4");
        return;
      }
      const float value = dice_roller::decode_float32_le(frame->data);
      if (!std::isfinite(value)) {
        report_feedback_fault("CAN ID 0x2A1 contains a non-finite lift position");
        return;
      }
      lift_feedback_.value = dice_roller::raw_axis_to_logical(
        value, lift_direction_sign_);
      lift_feedback_.received_at = now;
      lift_feedback_.valid = true;
    } else if (frame->id == 0x2A2U) {
      if (frame->dlc != 1U ||
        !dice_roller::is_valid_gripper_feedback_state(frame->data[0])) {
        report_feedback_fault("CAN ID 0x2A2 must have DLC=1 and state in [0,2]");
        return;
      }
      gripper_feedback_.value = frame->data[0];
      gripper_feedback_.received_at = now;
      gripper_feedback_.valid = true;
    }

    maybe_capture_startup_origin(now);
  }

  void on_set_dice_faces(
    const std::shared_ptr<SetDiceFaces::Request> request,
    std::shared_ptr<SetDiceFaces::Response> response)
  {
    if (!request || !response) {
      return;
    }
    if (has_active_action()) {
      response->success = false;
      response->message = "Cannot update dice faces while an action is active";
      return;
    }
    if (request->left_face < 1U || request->left_face > 6U ||
      request->right_face < 1U || request->right_face > 6U)
    {
      response->success = false;
      response->message = "Both dice faces must be in the range 1..6";
      return;
    }

    const auto plan = dice_roller::find_rotation_plan(
      request->right_face, request->left_face);
    if (!plan.has_value()) {
      response->success = false;
      response->message = "The selected left/right face combination has no rotation plan";
      return;
    }

    left_face_ = request->left_face;
    right_face_ = request->right_face;
    dice_faces_received_ = true;
    response->success = true;
    response->message = "Dice face pair stored";
    RCLCPP_INFO(
      get_logger(), "Stored dice faces: right=%u left=%u",
      static_cast<unsigned int>(right_face_),
      static_cast<unsigned int>(left_face_));
  }

  bool common_goal_checks(std::string & reason) const
  {
    if (has_active_action()) {
      reason = "Another dice_roller action is already active";
      return false;
    }
    if (!startup_origin_captured_) {
      reason = "Waiting for valid startup rotation and lift feedback";
      return false;
    }
    if (!feedback_is_fresh(Clock::now())) {
      reason = "Rotation, lift, and gripper feedback must all be fresh before starting";
      return false;
    }
    if (can_tx_pub_->get_subscription_count() == 0U) {
      reason = "No subscriber is connected to " + can_tx_topic_;
      return false;
    }
    return true;
  }

  rclcpp_action::GoalResponse handle_expand_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const Expand::Goal>)
  {
    std::string reason;
    if (!common_goal_checks(reason)) {
      RCLCPP_WARN(get_logger(), "Rejecting expand goal: %s", reason.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::GoalResponse handle_execute_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const Execute::Goal>)
  {
    std::string reason;
    if (!common_goal_checks(reason)) {
      RCLCPP_WARN(get_logger(), "Rejecting execute goal: %s", reason.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (!expanded_ready_) {
      RCLCPP_WARN(get_logger(), "Rejecting execute goal: expand has not completed");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (!dice_faces_received_) {
      RCLCPP_WARN(get_logger(), "Rejecting execute goal: no dice face pair has been received");
      return rclcpp_action::GoalResponse::REJECT;
    }

    pending_rotation_plan_ = dice_roller::find_rotation_plan(right_face_, left_face_);
    if (!pending_rotation_plan_.has_value()) {
      RCLCPP_WARN(get_logger(), "Rejecting execute goal: unsupported dice face pair");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_expand_cancel(
    const std::shared_ptr<GoalHandleExpand>)
  {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  rclcpp_action::CancelResponse handle_execute_cancel(
    const std::shared_ptr<GoalHandleExecute>)
  {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_expand_accepted(const std::shared_ptr<GoalHandleExpand> goal_handle)
  {
    active_expand_goal_ = goal_handle;
    active_execute_goal_.reset();
    active_kind_ = ActionKind::EXPAND;
    begin_action();
  }

  void handle_execute_accepted(const std::shared_ptr<GoalHandleExecute> goal_handle)
  {
    active_execute_goal_ = goal_handle;
    active_expand_goal_.reset();
    active_kind_ = ActionKind::EXECUTE;
    current_rotation_plan_ = pending_rotation_plan_;
    expanded_ready_ = false;  // An execute attempt consumes the expand-ready state.
    begin_action();
  }

  void begin_action()
  {
    terminal_status_ = TerminalStatus::NONE;
    terminal_message_.clear();
    cleanup_message_.clear();
    phase_detail_.clear();

    start_request_sent_ = false;
    start_response_received_ = false;
    start_response_success_ = false;
    start_response_message_.clear();

    end_attempt_started_ = false;
    end_request_sent_ = false;
    end_response_received_ = false;
    end_response_success_ = false;
    end_attempt_finished_ = false;
    end_response_message_.clear();

    current_tracker_ = CommandTracker{};
    for (auto & tracker : expand_trackers_) {
      tracker = CommandTracker{};
    }

    const auto now = Clock::now();
    if (active_kind_ == ActionKind::EXPAND) {
      expanded_ready_ = false;
      phase_ = Phase::EXPAND_ALL;
      phase_started_at_ = now;
      phase_detail_ = "Sending the three expand commands";
      start_tracker(
        expand_trackers_[0], Actuator::ROTATION,
        startup_rotation_deg_ + static_cast<float>(expand_angle_deg_),
        now);
      start_tracker(
        expand_trackers_[1], Actuator::LIFT,
        startup_lift_mm_ + static_cast<float>(expand_lift_position_mm_),
        now);
      start_tracker(
        expand_trackers_[2], Actuator::GRIPPER, 0.0F,
        now);
      RCLCPP_INFO(get_logger(), "Expand action started");
    } else if (active_kind_ == ActionKind::EXECUTE) {
      RCLCPP_INFO(
        get_logger(), "Execute action started: right=%u left=%u",
        static_cast<unsigned int>(right_face_),
        static_cast<unsigned int>(left_face_));
      start_current_tracker(
        Phase::EXEC_CLOSE_GRIPPER, Actuator::GRIPPER, 1.0F,
        gripper_timeout_sec_, "Closing the gripper");
    }
  }

  void start_tracker(
    CommandTracker & tracker,
    const Actuator actuator,
    const float target,
    const TimePoint now)
  {
    tracker = CommandTracker{};
    tracker.actuator = actuator;
    tracker.target = target;
    tracker.started_at = now;
    tracker.active = true;
    tracker.complete = false;
  }

  void start_current_tracker(
    const Phase phase,
    const Actuator actuator,
    const float target,
    const double timeout_sec,
    const std::string & detail)
  {
    const auto now = Clock::now();
    phase_ = phase;
    phase_started_at_ = now;
    phase_detail_ = detail;
    current_tracker_ = CommandTracker{};
    current_tracker_.actuator = actuator;
    current_tracker_.target = target;
    current_tracker_.started_at = now;
    current_tracker_.active = true;
    current_tracker_timeout_sec_ = timeout_sec;
  }

  bool publish_float_command(const uint32_t can_id, const float value)
  {
    if (!std::isfinite(value)) {
      request_termination(TerminalStatus::ABORTED, "Refusing to send a non-finite target");
      return false;
    }
    if (can_tx_pub_->get_subscription_count() == 0U) {
      request_termination(TerminalStatus::ABORTED, "CAN TX subscriber disappeared");
      return false;
    }

    can_msgs::msg::Frame frame;
    frame.header.stamp = now();
    frame.header.frame_id = "dice_roller";
    frame.id = can_id;
    frame.is_rtr = false;
    frame.is_extended = false;
    frame.is_error = false;
    frame.dlc = 4U;
    frame.data = dice_roller::encode_float32_le(value);
    can_tx_pub_->publish(frame);
    return true;
  }

  bool publish_gripper_command(const uint8_t value)
  {
    if (!dice_roller::is_valid_gripper_command(
        value, static_cast<uint8_t>(gripper_close_command_)))
    {
      request_termination(TerminalStatus::ABORTED, "Refusing to send an invalid gripper command");
      return false;
    }
    if (can_tx_pub_->get_subscription_count() == 0U) {
      request_termination(TerminalStatus::ABORTED, "CAN TX subscriber disappeared");
      return false;
    }

    can_msgs::msg::Frame frame;
    frame.header.stamp = now();
    frame.header.frame_id = "dice_roller";
    frame.id = 0x1A2U;
    frame.is_rtr = false;
    frame.is_extended = false;
    frame.is_error = false;
    frame.dlc = 1U;
    frame.data.fill(0U);
    frame.data[0] = value;
    can_tx_pub_->publish(frame);
    return true;
  }

  bool send_tracker_command(CommandTracker & tracker)
  {
    switch (tracker.actuator) {
      case Actuator::ROTATION:
        return publish_float_command(
          0x1A0U,
          dice_roller::logical_axis_to_raw(tracker.target, rotation_direction_sign_));
      case Actuator::LIFT:
        return publish_float_command(
          0x1A1U,
          dice_roller::logical_axis_to_raw(tracker.target, lift_direction_sign_));
      case Actuator::GRIPPER: {
        uint8_t command = 0U;
        if (!dice_roller::gripper_command_for_feedback_target(
            static_cast<uint8_t>(tracker.target),
            static_cast<uint8_t>(gripper_close_command_), command))
        {
          request_termination(
            TerminalStatus::ABORTED,
            "Refusing to send a gripper command for an invalid feedback target");
          return false;
        }
        return publish_gripper_command(command);
      }
    }
    return false;
  }

  bool tracker_in_tolerance(const CommandTracker & tracker, const TimePoint now) const
  {
    switch (tracker.actuator) {
      case Actuator::ROTATION:
        return rotation_feedback_.valid &&
          seconds_between(now, rotation_feedback_.received_at) <= feedback_timeout_sec_ &&
          dice_roller::is_within_axis_tolerance(
            rotation_feedback_.value, tracker.target, rotation_tolerance_deg_);
      case Actuator::LIFT:
        return lift_feedback_.valid &&
          seconds_between(now, lift_feedback_.received_at) <= feedback_timeout_sec_ &&
          dice_roller::is_within_axis_tolerance(
            lift_feedback_.value, tracker.target, lift_tolerance_mm_);
      case Actuator::GRIPPER:
        return gripper_feedback_.valid &&
          seconds_between(now, gripper_feedback_.received_at) <= feedback_timeout_sec_ &&
          gripper_feedback_.value == static_cast<uint8_t>(tracker.target);
    }
    return false;
  }

  TrackerStatus tick_tracker(
    CommandTracker & tracker,
    const double timeout_sec,
    const TimePoint now,
    std::string & error)
  {
    if (tracker.complete) {
      return TrackerStatus::COMPLETE;
    }
    if (!tracker.active) {
      error = "Internal error: inactive command tracker";
      return TrackerStatus::FAILED;
    }
    if (seconds_between(now, tracker.started_at) > timeout_sec) {
      error = std::string(actuator_name(tracker.actuator)) + " action timed out";
      return TrackerStatus::FAILED;
    }

    const auto command_period = std::chrono::milliseconds(command_period_ms_);
    if (!tracker.command_sent || now - tracker.last_command_at >= command_period) {
      if (!send_tracker_command(tracker)) {
        error = "Failed to publish " + std::string(actuator_name(tracker.actuator)) +
          " CAN command";
        return TrackerStatus::FAILED;
      }
      tracker.command_sent = true;
      tracker.last_command_at = now;
    }

    if (tracker_in_tolerance(tracker, now)) {
      if (!tracker.within_tolerance) {
        tracker.within_tolerance = true;
        tracker.within_tolerance_since = now;
      }
      if (seconds_between(now, tracker.within_tolerance_since) >= feedback_stable_time_sec_) {
        tracker.complete = true;
        tracker.active = false;
        RCLCPP_INFO(
          get_logger(), "%s reached target %.3f",
          actuator_name(tracker.actuator), tracker.target);
        return TrackerStatus::COMPLETE;
      }
    } else {
      tracker.within_tolerance = false;
    }
    return TrackerStatus::RUNNING;
  }

  static const char * actuator_name(const Actuator actuator)
  {
    switch (actuator) {
      case Actuator::ROTATION:
        return "rotation";
      case Actuator::LIFT:
        return "lift";
      case Actuator::GRIPPER:
        return "gripper";
    }
    return "unknown actuator";
  }

  void on_control_timer()
  {
    if (!has_active_action()) {
      return;
    }

    if (terminal_status_ != TerminalStatus::NONE) {
      tick_terminal_cleanup();
      publish_action_feedback();
      return;
    }

    if ((active_expand_goal_ && active_expand_goal_->is_canceling()) ||
      (active_execute_goal_ && active_execute_goal_->is_canceling()))
    {
      request_termination(TerminalStatus::CANCELED, "Action canceled by client");
      tick_terminal_cleanup();
      return;
    }

    const auto now = Clock::now();
    if (!feedback_is_fresh(now)) {
      request_termination(
        TerminalStatus::ABORTED,
        "Feedback timeout: all three feedback streams must remain fresh");
      tick_terminal_cleanup();
      return;
    }

    switch (phase_) {
      case Phase::EXPAND_ALL:
        tick_expand_all(now);
        break;
      case Phase::EXEC_CLOSE_GRIPPER:
      case Phase::EXEC_LIFT_100:
      case Phase::EXEC_ROTATE:
      case Phase::FRONT_LIFT_250:
      case Phase::FRONT_OPEN_GRIPPER:
      case Phase::BACK_LIFT_10:
      case Phase::BACK_OPEN_GRIPPER:
      case Phase::NONE_LIFT_0:
      case Phase::NONE_OPEN_GRIPPER:
        tick_execute_tracker(now);
        break;
      case Phase::EXEC_GRIPPER_CLOSE_WAIT:
        tick_gripper_close_wait(now);
        break;
      case Phase::BACK_START_SERVICE:
        tick_start_service(now);
        break;
      case Phase::BACK_END_SERVICE:
        tick_end_service(now, false);
        break;
      case Phase::CLEANUP_END_SERVICE:
        tick_terminal_cleanup();
        break;
      case Phase::IDLE:
      default:
        request_termination(TerminalStatus::ABORTED, "Internal error: invalid action phase");
        tick_terminal_cleanup();
        break;
    }

    publish_action_feedback();
  }

  void tick_expand_all(const TimePoint now)
  {
    bool all_complete = true;
    const std::array<double, 3> timeouts{
      rotation_timeout_sec_, lift_timeout_sec_, gripper_timeout_sec_};
    for (std::size_t index = 0; index < expand_trackers_.size(); ++index) {
      std::string error;
      const auto status = tick_tracker(expand_trackers_[index], timeouts[index], now, error);
      if (status == TrackerStatus::FAILED) {
        request_termination(TerminalStatus::ABORTED, error);
        return;
      }
      if (status != TrackerStatus::COMPLETE) {
        all_complete = false;
      }
    }
    if (all_complete) {
      finish_success("Expand completed: rotation, lift, and gripper feedback confirmed");
    }
  }

  void tick_execute_tracker(const TimePoint now)
  {
    std::string error;
    const auto status = tick_tracker(
      current_tracker_, current_tracker_timeout_sec_, now, error);
    if (status == TrackerStatus::FAILED) {
      request_termination(TerminalStatus::ABORTED, error);
      return;
    }
    if (status != TrackerStatus::COMPLETE) {
      return;
    }

    switch (phase_) {
      case Phase::EXEC_CLOSE_GRIPPER:
        // Start the configurable delay only after the closed-state feedback
        // has satisfied the tracker's stable-time requirement.
        phase_ = Phase::EXEC_GRIPPER_CLOSE_WAIT;
        phase_started_at_ = Clock::now();
        phase_detail_ = "Waiting after stable gripper-closed feedback";
        RCLCPP_INFO(
          get_logger(),
          "Gripper closed feedback stable; waiting %.3f sec before lift movement",
          gripper_close_wait_sec_);
        break;

      case Phase::EXEC_LIFT_100:
        if (!current_rotation_plan_.has_value()) {
          request_termination(TerminalStatus::ABORTED, "Internal error: rotation plan missing");
          return;
        }
        start_current_tracker(
          Phase::EXEC_ROTATE, Actuator::ROTATION,
          startup_rotation_deg_ + current_rotation_plan_->angle_delta_deg,
          rotation_timeout_sec_, "Rotating relative to the startup angle");
        break;

      case Phase::EXEC_ROTATE:
        after_rotation();
        break;

      case Phase::FRONT_LIFT_250:
        start_current_tracker(
          Phase::FRONT_OPEN_GRIPPER, Actuator::GRIPPER, 0.0F,
          gripper_timeout_sec_, "Opening the gripper after front-side lift");
        break;

      case Phase::FRONT_OPEN_GRIPPER:
        finish_success("Execute completed: front-side operation confirmed");
        break;

      case Phase::NONE_LIFT_0:
        start_current_tracker(
          Phase::NONE_OPEN_GRIPPER, Actuator::GRIPPER, 0.0F,
          gripper_timeout_sec_, "Opening the gripper after returning the lift to startup position");
        break;

      case Phase::NONE_OPEN_GRIPPER:
        finish_success("Execute completed: no-extra-operation lift and gripper sequence confirmed");
        break;

      case Phase::BACK_LIFT_10:
        phase_ = Phase::BACK_START_SERVICE;
        phase_started_at_ = Clock::now();
        phase_detail_ = "Waiting for the external start service after back lift reached target";
        RCLCPP_INFO(get_logger(), "Back lift target reached; requesting start service");
        break;

      case Phase::BACK_OPEN_GRIPPER:
        begin_end_service();
        phase_ = Phase::BACK_END_SERVICE;
        phase_detail_ = "Sending the end service after opening the gripper";
        break;

      default:
        request_termination(TerminalStatus::ABORTED, "Internal error: unexpected tracker phase");
        break;
    }
  }

  void tick_gripper_close_wait(const TimePoint now)
  {
    if (seconds_between(now, phase_started_at_) < gripper_close_wait_sec_) {
      return;
    }

    RCLCPP_INFO(get_logger(), "Gripper close wait completed; starting lift movement");
    start_current_tracker(
      Phase::EXEC_LIFT_100, Actuator::LIFT,
      startup_lift_mm_ + static_cast<float>(execute_lift_position_mm_),
      lift_timeout_sec_, "Moving lift to startup position + execute_lift_position_mm");
  }

  void after_rotation()
  {
    if (!current_rotation_plan_.has_value()) {
      request_termination(TerminalStatus::ABORTED, "Internal error: rotation plan missing");
      return;
    }

    switch (current_rotation_plan_->extra_operation) {
      case dice_roller::ExtraOperation::NONE:
        start_current_tracker(
          Phase::NONE_LIFT_0, Actuator::LIFT,
          startup_lift_mm_ + 0.0F,
          lift_timeout_sec_, "Moving lift to startup position (0 mm offset)");
        RCLCPP_INFO(
          get_logger(), "No-extra-operation sequence: moving lift to startup position (0 mm offset)");
        break;

      case dice_roller::ExtraOperation::FRONT:
        start_current_tracker(
          Phase::FRONT_LIFT_250, Actuator::LIFT,
          startup_lift_mm_ + static_cast<float>(front_lift_position_mm_),
          lift_timeout_sec_, "Moving lift to startup position + front_lift_position_mm");
        break;

      case dice_roller::ExtraOperation::BACK:
        start_current_tracker(
          Phase::BACK_LIFT_10, Actuator::LIFT,
          startup_lift_mm_ + static_cast<float>(back_lift_position_mm_),
          lift_timeout_sec_, "Moving lift to startup position + back_lift_position_mm");
        RCLCPP_INFO(
          get_logger(), "Back-side sequence: moving lift to startup position + %.3f mm",
          back_lift_position_mm_);
        break;
    }
  }

  void tick_start_service(const TimePoint now)
  {
    if (!start_request_sent_) {
      if (start_client_->service_is_ready()) {
        start_request_sent_ = true;
        start_request_time_ = now;
        auto request = std::make_shared<Trigger::Request>();
        try {
          start_client_->async_send_request(
            request,
            [this](rclcpp::Client<Trigger>::SharedFuture future) {
              try {
                const auto response = future.get();
                start_response_success_ = response->success;
                start_response_message_ = response->message;
              } catch (const std::exception & error) {
                start_response_success_ = false;
                start_response_message_ = error.what();
              }
              start_response_received_ = true;
            });
        } catch (const std::exception & error) {
          start_response_received_ = true;
          start_response_success_ = false;
          start_response_message_ = error.what();
        }
      } else if (seconds_between(now, phase_started_at_) > service_call_timeout_sec_) {
        request_termination(
          TerminalStatus::ABORTED, "Start service unavailable: " + start_service_name_);
      }
      return;
    }

    if (start_response_received_) {
      if (!start_response_success_) {
        request_termination(
          TerminalStatus::ABORTED,
          "Start service failed: " + start_response_message_);
        return;
      }
      RCLCPP_INFO(get_logger(), "Start service completed: %s", start_response_message_.c_str());
      start_current_tracker(
        Phase::BACK_OPEN_GRIPPER, Actuator::GRIPPER, 0.0F,
        gripper_timeout_sec_, "Opening the gripper while the external mechanism is running");
      return;
    }

    if (seconds_between(now, start_request_time_) > service_call_timeout_sec_) {
      request_termination(TerminalStatus::ABORTED, "Start service response timed out");
    }
  }

  void begin_end_service()
  {
    if (end_attempt_started_) {
      return;
    }
    end_attempt_started_ = true;
    end_attempt_started_at_ = Clock::now();
    end_request_sent_ = false;
    end_response_received_ = false;
    end_response_success_ = false;
    end_attempt_finished_ = false;
    end_response_message_.clear();
  }

  void tick_end_service(const TimePoint now, const bool cleanup_mode)
  {
    if (!end_attempt_started_) {
      begin_end_service();
    }

    if (!end_request_sent_ && !end_response_received_) {
      if (end_client_->service_is_ready()) {
        end_request_sent_ = true;
        end_request_time_ = now;
        auto request = std::make_shared<Trigger::Request>();
        try {
          end_client_->async_send_request(
            request,
            [this](rclcpp::Client<Trigger>::SharedFuture future) {
              try {
                const auto response = future.get();
                end_response_success_ = response->success;
                end_response_message_ = response->message;
              } catch (const std::exception & error) {
                end_response_success_ = false;
                end_response_message_ = error.what();
              }
              end_response_received_ = true;
            });
        } catch (const std::exception & error) {
          end_response_received_ = true;
          end_response_success_ = false;
          end_response_message_ = error.what();
        }
      } else if (seconds_between(now, end_attempt_started_at_) > service_call_timeout_sec_) {
        end_response_received_ = true;
        end_response_success_ = false;
        end_response_message_ = "End service unavailable: " + end_service_name_;
      }
    } else if (end_request_sent_ && !end_response_received_ &&
      seconds_between(now, end_request_time_) > service_call_timeout_sec_)
    {
      end_response_received_ = true;
      end_response_success_ = false;
      end_response_message_ = "End service response timed out";
    }

    if (!end_response_received_) {
      return;
    }

    end_attempt_finished_ = true;
    if (!end_response_success_) {
      if (cleanup_message_.empty()) {
        cleanup_message_ = "End service could not be confirmed: " + end_response_message_;
      }
    } else {
      RCLCPP_INFO(get_logger(), "End service completed: %s", end_response_message_.c_str());
    }

    if (cleanup_mode || terminal_status_ != TerminalStatus::NONE) {
      finish_terminal();
      return;
    }

    if (end_response_success_) {
      finish_success("Execute completed: back-side operation and end service confirmed");
    } else {
      request_termination(
        TerminalStatus::ABORTED,
        "End service failed: " + end_response_message_);
    }
  }

  void request_termination(const TerminalStatus status, const std::string & message)
  {
    if (!has_active_action() || terminal_status_ != TerminalStatus::NONE) {
      return;
    }

    terminal_status_ = status;
    terminal_message_ = message;
    current_tracker_.active = false;
    for (auto & tracker : expand_trackers_) {
      tracker.active = false;
    }

    RCLCPP_WARN(get_logger(), "Stopping action progression: %s", message.c_str());

    if (start_request_sent_) {
      phase_ = Phase::CLEANUP_END_SERVICE;
      phase_started_at_ = Clock::now();
      phase_detail_ = "Attempting end service because the start service was requested";
    } else {
      finish_terminal();
    }
  }

  void tick_terminal_cleanup()
  {
    if (terminal_status_ == TerminalStatus::NONE) {
      return;
    }

    const auto now = Clock::now();
    if (start_request_sent_ && !start_response_received_ &&
      seconds_between(now, start_request_time_) <= service_call_timeout_sec_)
    {
      return;
    }

    if (!end_attempt_started_) {
      begin_end_service();
    }
    if (!end_attempt_finished_) {
      tick_end_service(now, true);
      return;
    }
    finish_terminal();
  }

  void finish_success(const std::string & message)
  {
    if (!has_active_action()) {
      return;
    }

    if (active_kind_ == ActionKind::EXPAND) {
      expanded_ready_ = true;
    } else if (active_kind_ == ActionKind::EXECUTE) {
      expanded_ready_ = false;
    }

    auto result_message = message;
    if (!cleanup_message_.empty()) {
      result_message += ". " + cleanup_message_;
    }

    if (active_kind_ == ActionKind::EXPAND && active_expand_goal_) {
      auto result = std::make_shared<Expand::Result>();
      result->success = true;
      result->message = result_message;
      active_expand_goal_->succeed(result);
    } else if (active_kind_ == ActionKind::EXECUTE && active_execute_goal_) {
      auto result = std::make_shared<Execute::Result>();
      result->success = true;
      result->message = result_message;
      active_execute_goal_->succeed(result);
    }

    RCLCPP_INFO(get_logger(), "%s", result_message.c_str());
    clear_active_action();
  }

  void finish_terminal()
  {
    if (!has_active_action() || terminal_status_ == TerminalStatus::NONE) {
      return;
    }

    std::string result_message = terminal_message_;
    if (!cleanup_message_.empty()) {
      result_message += ". " + cleanup_message_;
    }

    expanded_ready_ = false;
    if (active_kind_ == ActionKind::EXPAND && active_expand_goal_) {
      auto result = std::make_shared<Expand::Result>();
      result->success = false;
      result->message = result_message;
      if (terminal_status_ == TerminalStatus::CANCELED) {
        active_expand_goal_->canceled(result);
      } else {
        active_expand_goal_->abort(result);
      }
    } else if (active_kind_ == ActionKind::EXECUTE && active_execute_goal_) {
      auto result = std::make_shared<Execute::Result>();
      result->success = false;
      result->message = result_message;
      if (terminal_status_ == TerminalStatus::CANCELED) {
        active_execute_goal_->canceled(result);
      } else {
        active_execute_goal_->abort(result);
      }
    }

    RCLCPP_WARN(get_logger(), "Action terminated: %s", result_message.c_str());
    clear_active_action();
  }

  void clear_active_action()
  {
    active_expand_goal_.reset();
    active_execute_goal_.reset();
    active_kind_ = ActionKind::NONE;
    phase_ = Phase::IDLE;
    terminal_status_ = TerminalStatus::NONE;
    current_tracker_ = CommandTracker{};
    for (auto & tracker : expand_trackers_) {
      tracker = CommandTracker{};
    }
    current_rotation_plan_.reset();
  }

  const char * phase_name() const
  {
    switch (phase_) {
      case Phase::EXPAND_ALL: return "expand";
      case Phase::EXEC_CLOSE_GRIPPER: return "close_gripper";
      case Phase::EXEC_GRIPPER_CLOSE_WAIT: return "gripper_close_wait";
      case Phase::EXEC_LIFT_100: return "lift";
      case Phase::EXEC_ROTATE: return "rotate";
      case Phase::FRONT_LIFT_250: return "front_lift";
      case Phase::FRONT_OPEN_GRIPPER: return "front_open_gripper";
      case Phase::BACK_LIFT_10: return "back_lift";
      case Phase::NONE_LIFT_0: return "none_lift_0";
      case Phase::NONE_OPEN_GRIPPER: return "none_open_gripper";
      case Phase::BACK_START_SERVICE: return "back_start_service";
      case Phase::BACK_OPEN_GRIPPER: return "back_open_gripper";
      case Phase::BACK_END_SERVICE: return "back_end_service";
      case Phase::CLEANUP_END_SERVICE: return "cleanup_end_service";
      case Phase::IDLE:
      default: return "idle";
    }
  }

  float action_progress() const
  {
    if (terminal_status_ != TerminalStatus::NONE) {
      return 0.95F;
    }
    if (active_kind_ == ActionKind::EXPAND) {
      const auto completed = std::count_if(
        expand_trackers_.begin(), expand_trackers_.end(),
        [](const CommandTracker & tracker) {return tracker.complete;});
      return static_cast<float>(completed) / 3.0F;
    }

    switch (phase_) {
      case Phase::EXEC_CLOSE_GRIPPER: return 0.10F;
      case Phase::EXEC_GRIPPER_CLOSE_WAIT: return 0.15F;
      case Phase::EXEC_LIFT_100: return 0.25F;
      case Phase::EXEC_ROTATE: return 0.45F;
      case Phase::BACK_LIFT_10: return 0.55F;
      case Phase::NONE_LIFT_0: return 0.70F;
      case Phase::NONE_OPEN_GRIPPER: return 0.90F;
      case Phase::BACK_START_SERVICE: return 0.65F;
      case Phase::BACK_OPEN_GRIPPER: return 0.75F;
      case Phase::BACK_END_SERVICE: return 0.90F;
      case Phase::FRONT_LIFT_250: return 0.75F;
      case Phase::FRONT_OPEN_GRIPPER: return 0.90F;
      case Phase::CLEANUP_END_SERVICE: return 0.95F;
      case Phase::EXPAND_ALL:
      case Phase::IDLE:
      default:
        return 0.0F;
    }
  }

  void publish_action_feedback()
  {
    const std::string detail = phase_detail_.empty() ? phase_name() : phase_detail_;
    const float progress = action_progress();
    if (active_kind_ == ActionKind::EXPAND && active_expand_goal_) {
      auto feedback = std::make_shared<Expand::Feedback>();
      feedback->phase = static_cast<uint8_t>(phase_);
      feedback->progress = progress;
      feedback->detail = detail;
      active_expand_goal_->publish_feedback(feedback);
    } else if (active_kind_ == ActionKind::EXECUTE && active_execute_goal_) {
      auto feedback = std::make_shared<Execute::Feedback>();
      feedback->phase = static_cast<uint8_t>(phase_);
      feedback->progress = progress;
      feedback->detail = detail;
      active_execute_goal_->publish_feedback(feedback);
    }
  }

  std::string can_rx_topic_;
  std::string can_tx_topic_;
  std::string dice_faces_service_name_;
  std::string expand_action_name_;
  std::string execute_action_name_;
  std::string start_service_name_;
  std::string end_service_name_;

  int control_period_ms_{10};
  int command_period_ms_{50};
  double feedback_timeout_sec_{1.0};
  double feedback_stable_time_sec_{0.10};
  double rotation_tolerance_deg_{2.0};
  double lift_tolerance_mm_{3.0};
  double rotation_timeout_sec_{10.0};
  double lift_timeout_sec_{10.0};
  double gripper_timeout_sec_{5.0};
  int gripper_close_command_{3};
  double gripper_close_wait_sec_{0.0};
  double service_call_timeout_sec_{3.0};

  int rotation_direction_sign_{1};
  int lift_direction_sign_{1};

  double expand_angle_deg_{0.0};
  double expand_lift_position_mm_{0.0};
  double execute_lift_position_mm_{200.0};
  double front_lift_position_mm_{250.0};
  double back_lift_position_mm_{10.0};

  FloatFeedback rotation_feedback_;
  FloatFeedback lift_feedback_;
  GripperFeedback gripper_feedback_;
  bool startup_origin_captured_{false};
  float startup_rotation_deg_{0.0F};
  float startup_lift_mm_{0.0F};

  uint8_t left_face_{0U};
  uint8_t right_face_{0U};
  bool dice_faces_received_{false};
  bool expanded_ready_{false};
  std::optional<dice_roller::RotationPlan> pending_rotation_plan_;
  std::optional<dice_roller::RotationPlan> current_rotation_plan_;

  ActionKind active_kind_{ActionKind::NONE};
  Phase phase_{Phase::IDLE};
  TerminalStatus terminal_status_{TerminalStatus::NONE};
  std::string terminal_message_;
  std::string cleanup_message_;
  std::string phase_detail_;
  TimePoint phase_started_at_{};
  CommandTracker current_tracker_;
  double current_tracker_timeout_sec_{10.0};
  std::array<CommandTracker, 3> expand_trackers_{};

  bool start_request_sent_{false};
  bool start_response_received_{false};
  bool start_response_success_{false};
  std::string start_response_message_;
  TimePoint start_request_time_{};

  bool end_attempt_started_{false};
  bool end_request_sent_{false};
  bool end_response_received_{false};
  bool end_response_success_{false};
  bool end_attempt_finished_{false};
  std::string end_response_message_;
  TimePoint end_attempt_started_at_{};
  TimePoint end_request_time_{};

  rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_tx_pub_;
  rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can_rx_sub_;
  rclcpp::Service<SetDiceFaces>::SharedPtr dice_faces_service_;
  rclcpp::Client<Trigger>::SharedPtr start_client_;
  rclcpp::Client<Trigger>::SharedPtr end_client_;
  rclcpp_action::Server<Expand>::SharedPtr expand_action_server_;
  rclcpp_action::Server<Execute>::SharedPtr execute_action_server_;
  std::shared_ptr<GoalHandleExpand> active_expand_goal_;
  std::shared_ptr<GoalHandleExecute> active_execute_goal_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<DiceRollerNode>();
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("dice_roller"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
