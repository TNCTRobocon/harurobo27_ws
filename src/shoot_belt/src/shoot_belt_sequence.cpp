#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#include "shoot_belt/msg/shoot_belt_command.hpp"
#include "shoot_belt/command_ramp.hpp"
#include "shoot_belt/distance_current_model.hpp"
#include "shoot_belt/operation_state.hpp"
#include "shoot_belt/origin_return.hpp"
#include "shoot_belt/srv/manual_current.hpp"
#include "shoot_belt/srv/target_distance.hpp"
#include "shoot_belt/srv/distance_model_correction.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "sequence_interfaces/action/sequence.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int8.hpp"

using namespace std::chrono_literals;

class ShootBeltController final : public rclcpp::Node
{
public:
  using Action = sequence_interfaces::action::Sequence;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  ShootBeltController()
  : Node("shoot_belt_sequence")
  {
    shoot_current_a_ = declare_parameter<double>("shoot_current_a", 0.0);
    shoot_current_ramp_enabled_ =
      declare_parameter<bool>("shoot_current_ramp_enabled", true);
    shoot_current_initial_a_ = declare_parameter<double>("shoot_current_initial_a", 5.0);
    shoot_current_ramp_rate_a_per_sec_ =
      declare_parameter<double>("shoot_current_ramp_rate_a_per_sec", 70.0);
    min_shoot_current_a_ = declare_parameter<double>("min_shoot_current_a", 0.1);
    max_shoot_current_a_ = declare_parameter<double>("max_shoot_current_a", 80.0);
    max_acceleration_distance_mm_ = declare_parameter<double>("max_acceleration_distance_mm", 585.0);
    // Used only by the bounded brake-command repetition on interrupt/error paths.
    brake_wait_sec_ = declare_parameter<double>("brake_wait_sec", 0.3);
    brake_velocity_threshold_rad_s_ =
      declare_parameter<double>("brake_velocity_threshold_rad_s", 0.2);
    brake_velocity_stable_time_sec_ =
      declare_parameter<double>("brake_velocity_stable_time_sec", 0.1);
    brake_timeout_sec_ = declare_parameter<double>("brake_timeout_sec", 3.0);
    velocity_feedback_timeout_sec_ =
      declare_parameter<double>("velocity_feedback_timeout_sec", 0.2);
    control_period_ms_ = declare_parameter<int>("control_period_ms", 10);
    feedback_timeout_sec_ = declare_parameter<double>("feedback_timeout_sec", 0.2);
    startup_feedback_timeout_sec_ =
      declare_parameter<double>("startup_feedback_timeout_sec", 1.0);
    mode_confirmation_timeout_sec_ =
      declare_parameter<double>("mode_confirmation_timeout_sec", 0.5);
    acceleration_timeout_sec_ = declare_parameter<double>("acceleration_timeout_sec", 1.5);
    position_tolerance_mm_ = declare_parameter<double>("position_tolerance_mm", 1.415);
    position_stable_time_sec_ = declare_parameter<double>("position_stable_time_sec", 0.1);
    // Accept the legacy parameter so older YAML files remain loadable. The
    // position-hold phase after origin reset has been removed, so it is unused.
    declare_parameter<double>("position_return_timeout_sec", 5.0);
    origin_return_interval_mm_ = declare_parameter<double>("origin_return_interval_mm", 1125.0);
    origin_search_start_offset_mm_ =
      declare_parameter<double>("origin_search_start_offset_mm", 10.0);
    origin_return_velocity_ramp_enabled_ =
      declare_parameter<bool>("origin_return_velocity_ramp_enabled", false);
    origin_return_velocity_rad_s_ =
      declare_parameter<double>("origin_return_velocity_rad_s", 15.0);
    origin_return_initial_velocity_rad_s_ =
      declare_parameter<double>("origin_return_initial_velocity_rad_s", 5.0);
    origin_return_velocity_ramp_rate_rad_s2_ =
      declare_parameter<double>("origin_return_velocity_ramp_rate_rad_s2", 30.0);
    origin_return_slow_zone_width_mm_ =
      declare_parameter<double>("origin_return_slow_zone_width_mm", 0.0);
    origin_return_slow_velocity_rad_s_ =
      declare_parameter<double>("origin_return_slow_velocity_rad_s", 5.0);
    origin_return_position_stable_time_sec_ =
      declare_parameter<double>("origin_return_position_stable_time_sec", 0.1);
    origin_return_position_tolerance_mm_ =
      declare_parameter<double>("origin_return_position_tolerance_mm", 3.0);
    origin_return_detection_method_ =
      declare_parameter<std::string>("origin_return_detection_method", "position");
    origin_return_current_threshold_a_ =
      declare_parameter<double>("origin_return_current_threshold_a", 7.0);
    origin_return_current_stable_time_sec_ =
      declare_parameter<double>("origin_return_current_stable_time_sec", 0.1);
    current_feedback_timeout_sec_ =
      declare_parameter<double>("current_feedback_timeout_sec", 3.0);
    origin_reverse_motion_threshold_mm_ =
      declare_parameter<double>("origin_reverse_motion_threshold_mm", 0.1);
    origin_approach_timeout_sec_ =
      declare_parameter<double>("origin_approach_timeout_sec", 15.0);
    origin_return_timeout_sec_ =
      declare_parameter<double>("origin_return_timeout_sec", 15.0);
    origin_reset_timeout_sec_ = declare_parameter<double>("origin_reset_timeout_sec", 15.0);
    origin_reset_retry_interval_sec_ =
      declare_parameter<double>("origin_reset_retry_interval_sec", 0.1);

    command_topic_ = declare_parameter<std::string>(
      "command_topic", "/shoot_belt/can_tx_command");
    feedback_position_topic_ = declare_parameter<std::string>(
      "feedback_position_topic", "/shoot_belt/feedback/position");
    feedback_velocity_topic_ = declare_parameter<std::string>(
      "feedback_velocity_topic", "/shoot_belt/feedback/velocity");
    feedback_current_topic_ = declare_parameter<std::string>(
      "feedback_current_topic", "/shoot_belt/feedback/current");
    feedback_mode_topic_ = declare_parameter<std::string>(
      "feedback_mode_topic", "/shoot_belt/feedback/control_mode");
    feedback_fault_topic_ = declare_parameter<std::string>(
      "feedback_fault_topic", "/shoot_belt/feedback/fault");
    stop_topic_ = declare_parameter<std::string>("stop_topic", "/shoot_belt/stop");
    emergency_stop_topic_ = declare_parameter<std::string>(
      "emergency_stop_topic", "/shoot_belt/emergency_stop");
    action_name_ = declare_parameter<std::string>("action_name", "/shoot_belt/execute");
    timing_event_topic_ = declare_parameter<std::string>(
      "timing_event_topic", "/shoot_belt/timing_event");
    action_current_setpoint_topic_ = declare_parameter<std::string>(
      "action_current_setpoint_topic", "/shoot_belt/action_current_setpoint");
    manual_current_service_name_ = declare_parameter<std::string>(
      "manual_current_service_name", "/shoot_belt/manual_current");
    reset_origin_service_name_ = declare_parameter<std::string>(
      "reset_origin_service_name", "/shoot_belt/reset_origin");
    manual_current_state_topic_ = declare_parameter<std::string>(
      "manual_current_state_topic", "/shoot_belt/manual_current_state");
    manual_current_offset_topic_ = declare_parameter<std::string>(
      "manual_current_offset_topic", "/shoot_belt/manual_current_offset");
    operation_state_topic_ = declare_parameter<std::string>(
      "operation_state_topic", "/shoot_belt/operation_state");
    manual_fixed_bucket_current_a_ =
      declare_parameter<double>("manual_fixed_bucket_current_a", 1.0);
    manual_bucket_1_current_a_ =
      declare_parameter<double>("manual_bucket_1_current_a", 1.5);
    manual_bucket_2_current_a_ =
      declare_parameter<double>("manual_bucket_2_current_a", 0.5);
    manual_bucket_3_current_a_ =
      declare_parameter<double>("manual_bucket_3_current_a", 1.0);
    manual_move_current_a_ =
      declare_parameter<double>("manual_move_current_a", 1.0);
    manual_current_step_a_ = declare_parameter<double>("manual_current_step_a", 1.0);
    manual_min_current_a_ = declare_parameter<double>("manual_min_current_a", 0.1);
    manual_max_current_a_ = declare_parameter<double>("manual_max_current_a", 10.0);

    target_distance_m_ = declare_parameter<double>("target_distance_m", 3.0);
    target_distance_min_m_ = declare_parameter<double>("target_distance_min_m", 1.0);
    target_distance_max_m_ = declare_parameter<double>("target_distance_max_m", 8.0);
    target_distance_step_m_ = declare_parameter<double>("target_distance_step_m", 0.05);
    target_distance_service_name_ = declare_parameter<std::string>(
      "target_distance_service_name", "/shoot_belt/target_distance");
    target_distance_state_topic_ = declare_parameter<std::string>(
      "target_distance_state_topic", "/shoot_belt/target_distance_state");
    distance_model_correction_step_m_ = declare_parameter<double>(
      "distance_model_correction_step_m", 0.01);
    distance_model_correction_service_name_ = declare_parameter<std::string>(
      "distance_model_correction_service_name",
      "/shoot_belt/distance_model_correction");
    distance_model_correction_state_topic_ = declare_parameter<std::string>(
      "distance_model_correction_state_topic",
      "/shoot_belt/distance_model_correction_state");
    distance_model_summary_csv_ = declare_parameter<std::string>(
      "distance_model_summary_csv", "~/.ros/shoot_belt_measurement/summary.csv");
    distance_model_experiment_date_ = declare_parameter<std::string>(
      "distance_model_experiment_date", "2026-12-14");
    distance_model_interpolation_method_ = declare_parameter<std::string>(
      "distance_model_interpolation_method", "pchip");
    distance_model_outlier_threshold_m_ = declare_parameter<double>(
      "distance_model_outlier_threshold_m", 0.30);
    distance_model_min_samples_per_current_ = declare_parameter<int>(
      "distance_model_min_samples_per_current", 3);
    distance_model_half_amp_filter_enabled_ = declare_parameter<bool>(
      "distance_model_half_amp_filter_enabled", false);

    validateParameters();
    loadDistanceCurrentModel();
    control_period_ = std::chrono::milliseconds(control_period_ms_);

    command_pub_ = create_publisher<shoot_belt::msg::ShootBeltCommand>(command_topic_, 20);
    timing_event_pub_ = create_publisher<std_msgs::msg::String>(
      timing_event_topic_, rclcpp::QoS(100));
    action_current_setpoint_pub_ = create_publisher<std_msgs::msg::String>(
      action_current_setpoint_topic_, rclcpp::QoS(10));
    manual_current_state_pub_ = create_publisher<std_msgs::msg::Float32>(
      manual_current_state_topic_, rclcpp::QoS(1).transient_local());
    manual_current_offset_pub_ = create_publisher<std_msgs::msg::Float32>(
      manual_current_offset_topic_, rclcpp::QoS(1).transient_local());
    operation_state_pub_ = create_publisher<std_msgs::msg::UInt8>(
      operation_state_topic_, rclcpp::QoS(1).transient_local());
    target_distance_state_pub_ = create_publisher<std_msgs::msg::Float64>(
      target_distance_state_topic_, rclcpp::QoS(1).transient_local());
    distance_model_correction_state_pub_ = create_publisher<std_msgs::msg::Float64>(
      distance_model_correction_state_topic_, rclcpp::QoS(1).transient_local());
    operation_state_timer_ = create_wall_timer(
      100ms, std::bind(&ShootBeltController::updateOperationState, this));

    // Feedback and safety callbacks must be able to run while the manual-current
    // service waits for mode confirmation.
    feedback_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    safety_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    origin_reset_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions feedback_options;
    feedback_options.callback_group = feedback_callback_group_;
    rclcpp::SubscriptionOptions safety_options;
    safety_options.callback_group = safety_callback_group_;

    position_sub_ = create_subscription<std_msgs::msg::Float32>(
      feedback_position_topic_, rclcpp::QoS(100),
      std::bind(&ShootBeltController::onPositionFeedback, this, std::placeholders::_1),
      feedback_options);
    velocity_sub_ = create_subscription<std_msgs::msg::Float32>(
      feedback_velocity_topic_, rclcpp::QoS(100),
      std::bind(&ShootBeltController::onVelocityFeedback, this, std::placeholders::_1),
      feedback_options);
    current_sub_ = create_subscription<std_msgs::msg::Float32>(
      feedback_current_topic_, rclcpp::QoS(100),
      std::bind(&ShootBeltController::onCurrentFeedback, this, std::placeholders::_1),
      feedback_options);
    mode_sub_ = create_subscription<std_msgs::msg::UInt8>(
      feedback_mode_topic_, rclcpp::QoS(100),
      std::bind(&ShootBeltController::onModeFeedback, this, std::placeholders::_1),
      feedback_options);
    fault_sub_ = create_subscription<std_msgs::msg::String>(
      feedback_fault_topic_, rclcpp::QoS(10),
      std::bind(&ShootBeltController::onFeedbackFault, this, std::placeholders::_1),
      feedback_options);
    stop_sub_ = create_subscription<std_msgs::msg::Empty>(
      stop_topic_, rclcpp::QoS(10),
      std::bind(&ShootBeltController::onStopRequest, this, std::placeholders::_1),
      safety_options);
    emergency_stop_sub_ = create_subscription<std_msgs::msg::Bool>(
      emergency_stop_topic_, rclcpp::QoS(10),
      std::bind(&ShootBeltController::onEmergencyStop, this, std::placeholders::_1),
      safety_options);

    manual_current_service_ = create_service<shoot_belt::srv::ManualCurrent>(
      manual_current_service_name_,
      std::bind(&ShootBeltController::handleManualCurrent, this,
        std::placeholders::_1, std::placeholders::_2));
    target_distance_service_ = create_service<shoot_belt::srv::TargetDistance>(
      target_distance_service_name_,
      std::bind(&ShootBeltController::handleTargetDistance, this,
        std::placeholders::_1, std::placeholders::_2));
    distance_model_correction_service_ =
      create_service<shoot_belt::srv::DistanceModelCorrection>(
      distance_model_correction_service_name_,
      std::bind(&ShootBeltController::handleDistanceModelCorrection, this,
        std::placeholders::_1, std::placeholders::_2));
    reset_origin_service_ = create_service<std_srvs::srv::Trigger>(
      reset_origin_service_name_,
      std::bind(&ShootBeltController::handleResetOrigin, this,
        std::placeholders::_1, std::placeholders::_2),
      rclcpp::ServicesQoS(), origin_reset_callback_group_);
    publishManualCurrentState();
    publishTargetDistanceState();
    publishDistanceModelCorrectionState();

    action_server_ = rclcpp_action::create_server<Action>(
      this,
      action_name_,
      std::bind(&ShootBeltController::handleGoal, this,
        std::placeholders::_1, std::placeholders::_2),
      std::bind(&ShootBeltController::handleCancel, this, std::placeholders::_1),
      std::bind(&ShootBeltController::handleAccepted, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "Ready: action=%s, stop=%s, estop=%s, "
      "reset_origin_service=%s, command_topic=%s. "
      "shoot_current=%.3f A (ramp=%s, initial=%.3f A, rate=%.3f A/s), "
      "origin_velocity=%.3f rad/s (ramp=%s, initial=%.3f rad/s, rate=%.3f rad/s^2), "
      "reverse_slow_zone=%.3f mm at %.3f rad/s",
      action_name_.c_str(), stop_topic_.c_str(), emergency_stop_topic_.c_str(),
      reset_origin_service_name_.c_str(), command_topic_.c_str(),
      shoot_current_a_, shoot_current_ramp_enabled_ ? "enabled" : "disabled",
      shoot_current_initial_a_, shoot_current_ramp_rate_a_per_sec_,
      origin_return_velocity_rad_s_,
      origin_return_velocity_ramp_enabled_ ? "enabled" : "disabled",
      origin_return_initial_velocity_rad_s_, origin_return_velocity_ramp_rate_rad_s2_,
      origin_return_slow_zone_width_mm_, origin_return_slow_velocity_rad_s_);
    if (shoot_current_a_ < min_shoot_current_a_ ||
      shoot_current_a_ > max_shoot_current_a_)
    {
      RCLCPP_WARN(
        get_logger(),
        "Action goals will be rejected until shoot_current_a is set within [%.3f, %.3f] A",
        min_shoot_current_a_, max_shoot_current_a_);
    }

    shutdown_callback_handle_ =
      get_node_base_interface()->get_context()->add_pre_shutdown_callback(
      [this]() {
        shutdown_requested_.store(true);
        RCLCPP_WARN(
          get_logger(), "ROS shutdown requested; publishing brake mode and 0 A");
        publishMode(3U);
        publishCurrent(0.0F);
      });

    RCLCPP_WARN(
      get_logger(),
      "Startup interlock active: automatic coordinate reset will run in BRAKE mode; "
      "Action goals remain disabled until manual RESET succeeds");
    // This command is repeated by updateOperationState() while RESET_REQUIRED.
    publishMode(3U);
    publishCurrent(0.0F);

    // Reserve origin initialization before the executor starts servicing requests.
    // The startup reset only changes the coordinate origin; it never performs
    // velocity-based return and never transitions the controller to READY.
    origin_initialization_active_.store(true);
    startup_initialization_timer_ = create_wall_timer(
      100ms,
      [this]() {
        startup_initialization_timer_->cancel();
        try {
          startup_initialization_thread_ = std::thread(
            [this]() {initializeStartupOrigin();});
        } catch (const std::exception & e) {
          origin_initialization_active_.store(false);
          publishMode(3U);
          publishCurrent(0.0F);
          RCLCPP_ERROR(
            get_logger(), "Failed to start startup origin-reset worker: %s", e.what());
        }
      });
  }

  ~ShootBeltController() override
  {
    shutdown_requested_.store(true);
    if (startup_initialization_timer_) {
      startup_initialization_timer_->cancel();
    }
    if (rclcpp::ok()) {
      get_node_base_interface()->get_context()->remove_pre_shutdown_callback(
        shutdown_callback_handle_);
      commandBrakeImmediately();
    }
    if (startup_initialization_thread_.joinable()) {
      startup_initialization_thread_.join();
    }
    if (worker_thread_.joinable()) {
      worker_thread_.join();
    }
  }

private:
  using OperationState = shoot_belt::OperationState;

  enum class Interrupt
  {
    NONE,
    STOP_TOPIC,
    EMERGENCY_STOP,
    ACTION_CANCEL,
    FEEDBACK_MALFORMED,
    FEEDBACK_TIMEOUT,
    MODE_TIMEOUT,
    MODE_MISMATCH,
    ACCELERATION_TIMEOUT,
    POSITION_RETURN_TIMEOUT,
    ORIGIN_APPROACH_TIMEOUT,
    ORIGIN_RETURN_TIMEOUT,
    ORIGIN_RESET_TIMEOUT,
    BRAKE_TIMEOUT,
    SHUTDOWN,
    INTERNAL_ERROR
  };

  struct FeedbackSnapshot
  {
    bool have_position{false};
    bool have_velocity{false};
    bool have_mode{false};
    float position{0.0F};
    float velocity_rad_s{0.0F};
    uint8_t mode{0};
    TimePoint position_time{};
    TimePoint velocity_time{};
    TimePoint mode_time{};
  };

  void publishTimingEvent(
    const rclcpp_action::GoalUUID & goal_id,
    const std::string & event_name,
    const TimePoint & event_time = Clock::now())
  {
    std_msgs::msg::String message;
    const auto timestamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      event_time.time_since_epoch()).count();
    message.data = rclcpp_action::to_string(goal_id) + "|" + event_name + "|" +
      std::to_string(timestamp_ns);
    timing_event_pub_->publish(message);
  }

  void publishTimingEvent(
    const std::shared_ptr<GoalHandle> & goal_handle,
    const std::string & event_name)
  {
    if (goal_handle) {
      publishTimingEvent(goal_handle->get_goal_id(), event_name);
    }
  }

  void publishActionCurrentSetpoint(
    const rclcpp_action::GoalUUID & goal_id,
    double current_setpoint_a)
  {
    std_msgs::msg::String message;
    message.data = rclcpp_action::to_string(goal_id) + "|" +
      std::to_string(current_setpoint_a);
    action_current_setpoint_pub_->publish(message);
  }

  static std::string expandHomeDirectory(const std::string & path)
  {
    if (path.empty() || path[0] != '~' ||
      (path.size() > 1 && path[1] != '/'))
    {
      return path;
    }
    const char * home = std::getenv("HOME");
    if (home == nullptr || home[0] == '\0') {
      return path;
    }
    return std::string(home) + path.substr(1);
  }

  void loadDistanceCurrentModel()
  {
    const std::string csv_path = expandHomeDirectory(distance_model_summary_csv_);
    std::string error;
    distance_model_available_ = distance_model_.load(
      csv_path,
      distance_model_experiment_date_,
      distance_model_outlier_threshold_m_,
      static_cast<std::size_t>(distance_model_min_samples_per_current_),
      distance_model_interpolation_method_,
      distance_model_half_amp_filter_enabled_,
      error);

    RCLCPP_INFO(
      get_logger(),
      "========== Distance calibration: date=%s, method=%s, outlier threshold=%.3f m, "
      "0.5 A current filter=%s (tolerance=%.6f A) ==========",
      distance_model_experiment_date_.c_str(),
      distance_model_interpolation_method_.c_str(),
      distance_model_outlier_threshold_m_,
      distance_model_half_amp_filter_enabled_ ? "enabled" : "disabled",
      shoot_belt::DistanceCurrentModel::currentGridToleranceA());
    RCLCPP_INFO(
      get_logger(), "Current[A] | Mean distance[m] | Samples | Rejected | Model status");

    std::size_t total_retained = 0;
    std::size_t total_outliers = 0;
    for (const auto & entry : distance_model_.entries()) {
      total_retained += entry.sample_count;
      total_outliers += entry.excluded_outlier_count;
      if (std::isfinite(entry.mean_distance_m)) {
        RCLCPP_INFO(
          get_logger(), "%10.3f | %16.4f | %7zu | %8zu | %s",
          entry.current_a, entry.mean_distance_m, entry.sample_count,
          entry.excluded_outlier_count, entry.status.c_str());
      } else {
        RCLCPP_INFO(
          get_logger(), "%10.3f | %16s | %7zu | %8zu | %s",
          entry.current_a, "N/A", entry.sample_count,
          entry.excluded_outlier_count, entry.status.c_str());
      }
    }

    RCLCPP_INFO(
      get_logger(),
      "Date records=%zu, valid positive samples=%zu, current-grid excluded=%zu, "
      "selected samples=%zu, retained=%zu, outliers=%zu, invalid/empty=%zu",
      distance_model_.dateRecordCount(),
      distance_model_.validMeasurementCount(),
      distance_model_.currentGridExcludedCount(),
      distance_model_.selectedMeasurementCount(),
      total_retained,
      total_outliers,
      distance_model_.invalidRecordCount());

    if (!distance_model_available_) {
      shoot_current_setpoint_valid_ = false;
      distance_current_mode_ = false;
      RCLCPP_ERROR(
        get_logger(),
        "Distance calibration model is unavailable: %s. "
        "Select a fixed manual current before sending an Action.",
        error.c_str());
      RCLCPP_ERROR(
        get_logger(), "Usable command-current interval: NONE (no valid interpolation model)");
      return;
    }

    RCLCPP_INFO(
      get_logger(),
      "Usable command-current interval: %.3f to %.3f A "
      "(%zu calibration points; distance %.4f to %.4f m)",
      distance_model_.minCurrentA(),
      distance_model_.maxCurrentA(),
      distance_model_.modelPointCount(),
      distance_model_.minDistanceM(),
      distance_model_.maxDistanceM());

    double base_current_a = 0.0;
    if (!distance_model_.currentForDistance(target_distance_m_, base_current_a)) {
      shoot_current_setpoint_valid_ = false;
      distance_current_mode_ = false;
      RCLCPP_WARN(
        get_logger(),
        "Initial target distance %.3f m is outside the calibrated range "
        "[%.4f, %.4f] m. Set a target distance inside the calibrated range "
        "or select a fixed manual current.",
        target_distance_m_,
        distance_model_.minDistanceM(),
        distance_model_.maxDistanceM());
      return;
    }

    model_current_a_ = base_current_a;
    manual_current_offset_a_ = 0.0;
    shoot_current_a_ = std::clamp(
      model_current_a_, manual_min_current_a_, manual_max_current_a_);
    distance_current_mode_ = true;
    shoot_current_setpoint_valid_ = true;
    RCLCPP_INFO(
      get_logger(),
      "Initial target %.3f m -> model current %.3f A (manual offset %.3f A, final %.3f A)",
      target_distance_m_, model_current_a_, manual_current_offset_a_, shoot_current_a_);
  }

  void validateParameters()
  {
    const auto finite = [](double value) {return std::isfinite(value);};
    if (!finite(min_shoot_current_a_) || !finite(max_shoot_current_a_) ||
      min_shoot_current_a_ < 0.0 || max_shoot_current_a_ <= min_shoot_current_a_)
    {
      throw std::invalid_argument("Invalid min_shoot_current_a / max_shoot_current_a");
    }
    if (shoot_current_ramp_enabled_ &&
      (!finite(shoot_current_initial_a_) || shoot_current_initial_a_ < 0.0 ||
      shoot_current_initial_a_ > max_shoot_current_a_ ||
      !finite(shoot_current_ramp_rate_a_per_sec_) ||
      shoot_current_ramp_rate_a_per_sec_ <= 0.0))
    {
      throw std::invalid_argument(
        "Invalid shoot-current ramp settings: initial current must be non-negative and ramp rate positive");
    }
    if (!finite(shoot_current_a_) || !finite(max_acceleration_distance_mm_) ||
      max_acceleration_distance_mm_ <= 0.0 ||
      !finite(origin_return_interval_mm_) || origin_return_interval_mm_ <= 0.0 ||
      !finite(origin_search_start_offset_mm_) || origin_search_start_offset_mm_ < 0.0 ||
      origin_search_start_offset_mm_ >= max_acceleration_distance_mm_ ||
      max_acceleration_distance_mm_ >= origin_return_interval_mm_)
    {
      throw std::invalid_argument(
        "Invalid origin search distances: start offset must be >= 0 and smaller than "
        "max_acceleration_distance_mm, which must be smaller than origin_return_interval_mm");
    }
    if (!finite(origin_return_velocity_rad_s_) || origin_return_velocity_rad_s_ <= 0.0 ||
      !finite(origin_return_initial_velocity_rad_s_) ||
      origin_return_initial_velocity_rad_s_ <= 0.0 ||
      (origin_return_velocity_ramp_enabled_ &&
      origin_return_initial_velocity_rad_s_ > origin_return_velocity_rad_s_) ||
      !finite(origin_return_velocity_ramp_rate_rad_s2_) ||
      (origin_return_velocity_ramp_enabled_ &&
      origin_return_velocity_ramp_rate_rad_s2_ <= 0.0) ||
      (!origin_return_velocity_ramp_enabled_ &&
      origin_return_velocity_ramp_rate_rad_s2_ < 0.0) ||
      !finite(origin_return_slow_zone_width_mm_) ||
      origin_return_slow_zone_width_mm_ < 0.0 ||
      origin_return_slow_zone_width_mm_ >= origin_return_interval_mm_ ||
      !finite(origin_return_slow_velocity_rad_s_) ||
      origin_return_slow_velocity_rad_s_ <= 0.0 ||
      (origin_return_slow_zone_width_mm_ > 0.0 &&
      origin_return_slow_velocity_rad_s_ > origin_return_velocity_rad_s_) ||
      !finite(origin_return_position_stable_time_sec_) ||
      origin_return_position_stable_time_sec_ < 0.0 ||
      !finite(origin_return_position_tolerance_mm_) ||
      origin_return_position_tolerance_mm_ <= 0.0 ||
      !finite(origin_reverse_motion_threshold_mm_) ||
      origin_reverse_motion_threshold_mm_ <= 0.0)
    {
      throw std::invalid_argument(
        "Origin-return velocity, slow-zone, and position-stability parameters are invalid");
    }
    if ((origin_return_detection_method_ != "position" &&
      origin_return_detection_method_ != "current" &&
      origin_return_detection_method_ != "position_and_current") ||
      !finite(origin_return_current_threshold_a_) ||
      origin_return_current_threshold_a_ <= 0.0 ||
      !finite(origin_return_current_stable_time_sec_) ||
      origin_return_current_stable_time_sec_ < 0.0 ||
      !finite(current_feedback_timeout_sec_) ||
      current_feedback_timeout_sec_ <= origin_return_current_stable_time_sec_)
    {
      throw std::invalid_argument(
        "Invalid origin-return detection settings: method must be position/current/"
        "position_and_current, current threshold must be positive and stable time "
        "must be non-negative, "
        "and current feedback "
        "timeout must exceed the stable time");
    }
    if (!finite(manual_fixed_bucket_current_a_) ||
      !finite(manual_bucket_1_current_a_) || !finite(manual_bucket_2_current_a_) ||
      !finite(manual_bucket_3_current_a_) || !finite(manual_move_current_a_) ||
      !finite(manual_current_step_a_) ||
      !finite(manual_min_current_a_) || !finite(manual_max_current_a_) ||
      manual_current_step_a_ <= 0.0 || manual_min_current_a_ < min_shoot_current_a_ ||
      manual_max_current_a_ <= manual_min_current_a_ ||
      manual_max_current_a_ > max_shoot_current_a_ ||
      manual_fixed_bucket_current_a_ < manual_min_current_a_ ||
      manual_fixed_bucket_current_a_ > manual_max_current_a_ ||
      manual_bucket_1_current_a_ < manual_min_current_a_ ||
      manual_bucket_1_current_a_ > manual_max_current_a_ ||
      manual_bucket_2_current_a_ < manual_min_current_a_ ||
      manual_bucket_2_current_a_ > manual_max_current_a_ ||
      manual_bucket_3_current_a_ < manual_min_current_a_ ||
      manual_bucket_3_current_a_ > manual_max_current_a_ ||
      manual_move_current_a_ < manual_min_current_a_ ||
      manual_move_current_a_ > manual_max_current_a_)
    {
      throw std::invalid_argument(
        "Invalid manual-current settings: check fixed value, step, and bounds");
    }
    if (!finite(target_distance_m_) || !finite(target_distance_min_m_) ||
      !finite(target_distance_max_m_) || !finite(target_distance_step_m_) ||
      !finite(distance_model_correction_step_m_) ||
      distance_model_correction_step_m_ <= 0.0 ||
      target_distance_min_m_ < 0.0 ||
      target_distance_max_m_ <= target_distance_min_m_ ||
      target_distance_step_m_ <= 0.0 ||
      target_distance_m_ < target_distance_min_m_ ||
      target_distance_m_ > target_distance_max_m_)
    {
      throw std::invalid_argument(
        "Invalid target-distance settings: check initial value, positive step, and bounds");
    }
    if (!finite(distance_model_outlier_threshold_m_) ||
      distance_model_outlier_threshold_m_ < 0.0 ||
      distance_model_min_samples_per_current_ < 2)
    {
      throw std::invalid_argument(
        "Distance-model outlier threshold must be >= 0 and minimum samples must be >= 2");
    }
    if (!finite(brake_wait_sec_) || brake_wait_sec_ < 0.0 ||
      control_period_ms_ <= 0 ||
      !finite(feedback_timeout_sec_) || feedback_timeout_sec_ <= 0.0 ||
      !finite(startup_feedback_timeout_sec_) || startup_feedback_timeout_sec_ <= 0.0 ||
      !finite(mode_confirmation_timeout_sec_) || mode_confirmation_timeout_sec_ <= 0.0 ||
      !finite(acceleration_timeout_sec_) || acceleration_timeout_sec_ <= 0.0 ||
      !finite(position_tolerance_mm_) || position_tolerance_mm_ <= 0.0 ||
      !finite(position_stable_time_sec_) || position_stable_time_sec_ < 0.0 ||
      !finite(origin_approach_timeout_sec_) || origin_approach_timeout_sec_ <= 0.0 ||
      !finite(origin_return_timeout_sec_) || origin_return_timeout_sec_ <= 0.0 ||
      !finite(origin_reset_timeout_sec_) || origin_reset_timeout_sec_ <= 0.0 ||
      !finite(origin_reset_retry_interval_sec_) || origin_reset_retry_interval_sec_ <= 0.0 ||
      !finite(brake_velocity_threshold_rad_s_) || brake_velocity_threshold_rad_s_ < 0.0 ||
      !finite(brake_velocity_stable_time_sec_) || brake_velocity_stable_time_sec_ < 0.0 ||
      !finite(brake_timeout_sec_) || brake_timeout_sec_ <= 0.0 ||
      !finite(velocity_feedback_timeout_sec_) || velocity_feedback_timeout_sec_ <= 0.0)
    {
      throw std::invalid_argument("One or more time/position parameters are outside valid ranges");
    }
  }

  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & goal_id,
    std::shared_ptr<const Action::Goal> goal)
  {
    publishTimingEvent(goal_id, "server_goal_callback_received");
    if (goal->operation != Action::Goal::OPERATION_FULL_CYCLE) {
      RCLCPP_WARN(
        get_logger(), "Rejecting Action: operation must be OPERATION_FULL_CYCLE (1), got %u",
        static_cast<unsigned>(goal->operation));
      return rclcpp_action::GoalResponse::REJECT;
    }

    const auto feedback = getFeedbackSnapshot();
    bool accepted = false;
    bool request_brake = false;
    double accepted_current_setpoint_a = 0.0;
    double accepted_target_distance_m = 0.0;
    {
      // This mutex serializes Goal acceptance with RESET and all safety-state
      // transitions. Only READY can atomically become RUNNING.
      std::lock_guard<std::mutex> lock(goal_mutex_);
      if (!shoot_belt::canAcceptAction(operation_state_)) {
        RCLCPP_WARN(
          get_logger(), "Rejecting Action: operation state is %u (READY=2 required)",
          static_cast<unsigned>(operation_state_));
      } else if (
        !initialization_complete_.load() || origin_initialization_active_.load() ||
        startup_abort_requested_.load() || shutdown_requested_.load() ||
        emergency_stop_active_.load() || emergency_stop_event_.load() ||
        feedback_fault_.load() || stop_requested_.load() || cancel_requested_.load() ||
        !feedbackIsFresh(feedback) || feedback.mode != shoot_belt::kReadyControlMode)
      {
        operation_state_ = OperationState::ERROR;
        request_brake = true;
        RCLCPP_ERROR(
          get_logger(),
          "Rejecting Action: initialization, safety input, position/mode feedback, "
          "or position-control hold mode is not ready");
      } else if (active_.load()) {
        operation_state_ = OperationState::ERROR;
        request_brake = true;
        RCLCPP_WARN(get_logger(), "Rejecting Action: another Action is already running");
      } else if (!shoot_current_setpoint_valid_) {
        RCLCPP_WARN(
          get_logger(),
          "Rejecting Action: no valid shot-current setpoint. Select a target distance "
          "inside the calibrated range or choose a fixed manual current.");
      } else if (
        !std::isfinite(shoot_current_a_) ||
        shoot_current_a_ < min_shoot_current_a_ ||
        shoot_current_a_ > max_shoot_current_a_)
      {
        operation_state_ = OperationState::ERROR;
        request_brake = true;
        RCLCPP_ERROR(
          get_logger(),
          "Rejecting Action: shoot_current_a %.3f A is outside [%.3f, %.3f] A",
          shoot_current_a_, min_shoot_current_a_, max_shoot_current_a_);
      } else {
        // Freeze the setpoint for this Action. GUI changes made afterward are
        // retained for the next shot and do not alter this one.
        active_shoot_current_a_ = shoot_current_a_;
        accepted_current_setpoint_a = active_shoot_current_a_;
        // Freeze the selected target distance alongside the current setpoint.
        // A later GUI change applies only to the next Action.
        active_target_distance_m_ = target_distance_m_;
        accepted_target_distance_m = active_target_distance_m_;
        active_.store(true);
        operation_state_ = OperationState::RUNNING;
        accepted = true;
      }
    }

    if (request_brake) {
      publishMode(3U);
      publishCurrent(0.0F);
    }
    if (!accepted) {
      return rclcpp_action::GoalResponse::REJECT;
    }

    std_msgs::msg::UInt8 operation_state_message;
    operation_state_message.data =
      static_cast<uint8_t>(OperationState::RUNNING);
    operation_state_pub_->publish(operation_state_message);
    publishActionCurrentSetpoint(goal_id, accepted_current_setpoint_a);
    RCLCPP_INFO(
      get_logger(),
      "Action accepted with setpoints: current=%.3f A, target_distance=%.3f m",
      accepted_current_setpoint_a, accepted_target_distance_m);
    publishTimingEvent(goal_id, "server_goal_accept_decision");
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void publishManualCurrentState()
  {
    std_msgs::msg::Float32 state;
    state.data = static_cast<float>(shoot_current_a_);
    manual_current_state_pub_->publish(state);

    std_msgs::msg::Float32 offset_state;
    offset_state.data = static_cast<float>(manual_current_offset_a_);
    manual_current_offset_pub_->publish(offset_state);
  }

  void publishTargetDistanceState()
  {
    double distance_m = 0.0;
    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      distance_m = target_distance_m_;
    }
    std_msgs::msg::Float64 state;
    state.data = distance_m;
    target_distance_state_pub_->publish(state);
  }

  void publishDistanceModelCorrectionState()
  {
    double correction_m = 0.0;
    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      correction_m = distance_model_correction_m_;
    }
    std_msgs::msg::Float64 state;
    state.data = correction_m;
    distance_model_correction_state_pub_->publish(state);
  }

  void publishCurrentDisplayState()
  {
    double current_a = 0.0;
    double offset_a = 0.0;
    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      current_a = shoot_current_a_;
      offset_a = manual_current_offset_a_;
    }
    std_msgs::msg::Float32 current_state;
    current_state.data = static_cast<float>(current_a);
    manual_current_state_pub_->publish(current_state);
    std_msgs::msg::Float32 offset_state;
    offset_state.data = static_cast<float>(offset_a);
    manual_current_offset_pub_->publish(offset_state);
  }

  void handleTargetDistance(
    const std::shared_ptr<shoot_belt::srv::TargetDistance::Request> request,
    std::shared_ptr<shoot_belt::srv::TargetDistance::Response> response)
  {
    response->success = false;
    double updated_distance_m = 0.0;
    double updated_base_current_a = 0.0;
    double updated_current_a = 0.0;
    double updated_offset_a = 0.0;
    {
      // The distance/current pair is committed atomically with respect to Action
      // acceptance, so an Action can never snapshot a mixed setpoint.
      std::lock_guard<std::mutex> lock(goal_mutex_);
      response->distance_m = target_distance_m_;
      if (!distance_model_available_) {
        response->message = "Distance calibration model is unavailable";
        return;
      }

      const double effective_min_m = std::max(
        target_distance_min_m_, distance_model_.minDistanceM());
      const double effective_max_m = std::min(
        target_distance_max_m_, distance_model_.maxDistanceM());
      if (effective_min_m > effective_max_m) {
        response->message = "Configured target range does not overlap the calibrated distance range";
        return;
      }

      switch (request->operation) {
        case shoot_belt::srv::TargetDistance::Request::SET:
          if (!std::isfinite(request->distance_m)) {
            response->message = "Target distance must be finite";
            return;
          }
          if (request->distance_m < effective_min_m ||
            request->distance_m > effective_max_m)
          {
            response->message = "Target distance is outside the calibrated range [" +
              std::to_string(effective_min_m) + ", " +
              std::to_string(effective_max_m) + "] m";
            return;
          }
          updated_distance_m = request->distance_m;
          break;
        case shoot_belt::srv::TargetDistance::Request::INCREASE:
          updated_distance_m = std::clamp(
            target_distance_m_ + target_distance_step_m_,
            effective_min_m, effective_max_m);
          break;
        case shoot_belt::srv::TargetDistance::Request::DECREASE:
          updated_distance_m = std::clamp(
            target_distance_m_ - target_distance_step_m_,
            effective_min_m, effective_max_m);
          break;
        default:
          response->message = "Unknown target-distance operation";
          return;
      }

      if (!distance_model_.currentForDistance(updated_distance_m, updated_base_current_a)) {
        response->message = "Could not calculate current for the requested distance";
        return;
      }

      model_current_a_ = updated_base_current_a;
      updated_current_a = std::clamp(
        model_current_a_ + manual_current_offset_a_,
        manual_min_current_a_, manual_max_current_a_);
      shoot_current_a_ = updated_current_a;
      updated_offset_a = manual_current_offset_a_;
      distance_current_mode_ = true;
      shoot_current_setpoint_valid_ = true;
      target_distance_m_ = updated_distance_m;
      response->success = true;
      response->distance_m = target_distance_m_;
      response->message = "Target distance and calculated current updated";
    }

    publishTargetDistanceState();
    std_msgs::msg::Float32 current_state;
    current_state.data = static_cast<float>(updated_current_a);
    manual_current_state_pub_->publish(current_state);
    RCLCPP_INFO(
      get_logger(),
      "Target distance %.3f m -> model current %.3f A + offset %.3f A = %.3f A",
      updated_distance_m, updated_base_current_a,
      updated_offset_a, updated_current_a);
  }

  void handleDistanceModelCorrection(
    const std::shared_ptr<shoot_belt::srv::DistanceModelCorrection::Request> request,
    std::shared_ptr<shoot_belt::srv::DistanceModelCorrection::Response> response)
  {
    response->success = false;
    bool publish_current = false;
    bool distance_mode_active = false;
    double updated_current_a = 0.0;
    double applied_delta_m = 0.0;

    {
      // Serialize model changes with target-distance requests and Action
      // acceptance. An accepted Action retains its already-frozen setpoint.
      std::lock_guard<std::mutex> lock(goal_mutex_);
      response->correction_m = distance_model_correction_m_;
      response->target_distance_m = target_distance_m_;
      response->current_a = shoot_current_a_;

      if (!distance_model_available_ || !distance_model_.ready()) {
        response->message = "Distance calibration model is unavailable";
        return;
      }

      switch (request->operation) {
        case shoot_belt::srv::DistanceModelCorrection::Request::INCREASE:
          applied_delta_m = distance_model_correction_step_m_;
          break;
        case shoot_belt::srv::DistanceModelCorrection::Request::DECREASE:
          applied_delta_m = -distance_model_correction_step_m_;
          break;
        default:
          response->message = "Unknown distance-model correction operation";
          return;
      }

      const double new_total_correction_m =
        distance_model_correction_m_ + applied_delta_m;
      if (!std::isfinite(new_total_correction_m)) {
        response->message = "Accumulated distance correction is not finite";
        return;
      }

      // Work on a copy so a rejected correction cannot partially modify the
      // active model or current setpoint.
      auto updated_model = distance_model_;
      std::string model_error;
      if (!updated_model.shiftMeanDistances(applied_delta_m, model_error)) {
        response->message = "Could not apply distance correction: " + model_error;
        return;
      }

      const double effective_min_m = std::max(
        target_distance_min_m_, updated_model.minDistanceM());
      const double effective_max_m = std::min(
        target_distance_max_m_, updated_model.maxDistanceM());
      if (effective_min_m > effective_max_m ||
        (distance_current_mode_ &&
        (target_distance_m_ < effective_min_m ||
        target_distance_m_ > effective_max_m)))
      {
        response->message =
          "Correction rejected: current target distance would be outside "
          "the configured/calibrated range [" +
          std::to_string(effective_min_m) + ", " +
          std::to_string(effective_max_m) + "] m";
        return;
      }

      double updated_base_current_a = model_current_a_;
      if (distance_current_mode_ &&
        !updated_model.currentForDistance(target_distance_m_, updated_base_current_a))
      {
        response->message =
          "Correction rejected: could not recalculate current at the current target distance";
        return;
      }

      // Commit the model and total offset together. A fixed-current override
      // remains untouched; the corrected model is used when distance mode is
      // selected again.
      distance_model_ = std::move(updated_model);
      distance_model_correction_m_ = new_total_correction_m;
      if (distance_current_mode_) {
        model_current_a_ = updated_base_current_a;
        shoot_current_a_ = std::clamp(
          model_current_a_ + manual_current_offset_a_,
          manual_min_current_a_, manual_max_current_a_);
        publish_current = true;
      }

      updated_current_a = shoot_current_a_;
      distance_mode_active = distance_current_mode_;
      response->success = true;
      response->correction_m = distance_model_correction_m_;
      response->target_distance_m = target_distance_m_;
      response->current_a = shoot_current_a_;
      response->message =
        "All calibration mean distances shifted in memory; source CSV unchanged";
    }

    if (publish_current) {
      std_msgs::msg::Float32 current_state;
      current_state.data = static_cast<float>(updated_current_a);
      manual_current_state_pub_->publish(current_state);
    }
    if (response->success) {
      publishDistanceModelCorrectionState();
    }
    RCLCPP_INFO(
      get_logger(),
      "Distance model correction applied: delta=%+.4f m, total=%+.4f m, "
      "target=%.3f m, current=%.3f A, distance_mode=%s",
      applied_delta_m, response->correction_m, response->target_distance_m,
      response->current_a, distance_mode_active ? "true" : "false");
  }

  void updateOperationState()
  {
    const auto feedback = getFeedbackSnapshot();
    std_msgs::msg::UInt8 message;
    bool enforce_brake = false;

    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      if (operation_state_ == OperationState::READY) {
        const bool current_is_valid = std::isfinite(shoot_current_a_) &&
          shoot_current_a_ >= min_shoot_current_a_ &&
          shoot_current_a_ <= max_shoot_current_a_;
        const bool runtime_is_safe =
          initialization_complete_.load() &&
          !active_.load() &&
          !emergency_stop_active_.load() &&
          !emergency_stop_event_.load() &&
          !feedback_fault_.load() &&
          !origin_initialization_active_.load() &&
          !startup_abort_requested_.load() &&
          !stop_requested_.load() &&
          !cancel_requested_.load() &&
          !shutdown_requested_.load() &&
          current_is_valid &&
          feedbackIsFresh(feedback) &&
          feedback.mode == shoot_belt::kReadyControlMode;

        // Losing READY is latched. No feedback recovery can restore READY;
        // only an explicit successful RESET can do that.
        if (!runtime_is_safe) {
          operation_state_ = OperationState::ERROR;
        }
      }

      enforce_brake =
        operation_state_ == OperationState::RESET_REQUIRED ||
        operation_state_ == OperationState::ERROR ||
        operation_state_ == OperationState::CANCELLED ||
        operation_state_ == OperationState::RESET_FAILED;

      message.data = static_cast<uint8_t>(operation_state_);
    }

    // Maintain the safe output while idle in every non-operational state.
    // RESETTING is excluded because initializeOrigin() owns its command order.
    if (enforce_brake) {
      publishMode(3U);
      publishCurrent(0.0F);
    }
    operation_state_pub_->publish(message);
    // Periodically refresh transient GUI state so late/reconnecting GUI
    // subscribers do not remain on their placeholder values.
    publishCurrentDisplayState();
    publishDistanceModelCorrectionState();
  }

  void handleManualCurrent(
    const std::shared_ptr<shoot_belt::srv::ManualCurrent::Request> request,
    std::shared_ptr<shoot_belt::srv::ManualCurrent::Response> response)
  {
    // This service changes only the stored shot-current setpoint. It deliberately
    // does not publish current or mode commands, and does not require motor
    // feedback: a settings change must not itself move the mechanism.
    std::lock_guard<std::mutex> manual_lock(manual_current_mutex_);
    std::lock_guard<std::mutex> goal_lock(goal_mutex_);

    response->success = false;
    response->current_a = static_cast<float>(shoot_current_a_);

    double target_current_a = shoot_current_a_;
    bool fixed_current_override = false;
    switch (request->operation) {
      case shoot_belt::srv::ManualCurrent::Request::SET_FIXED_BUCKET:
        // Keep the legacy operation ID and its configured value compatible.
        target_current_a = manual_fixed_bucket_current_a_;
        fixed_current_override = true;
        break;
      case shoot_belt::srv::ManualCurrent::Request::SET_FIXED_BUCKET_1:
        target_current_a = manual_bucket_1_current_a_;
        fixed_current_override = true;
        break;
      case shoot_belt::srv::ManualCurrent::Request::SET_FIXED_BUCKET_2:
        target_current_a = manual_bucket_2_current_a_;
        fixed_current_override = true;
        break;
      case shoot_belt::srv::ManualCurrent::Request::SET_FIXED_BUCKET_3:
        target_current_a = manual_bucket_3_current_a_;
        fixed_current_override = true;
        break;
      case shoot_belt::srv::ManualCurrent::Request::SET_MOVE:
        target_current_a = manual_move_current_a_;
        fixed_current_override = true;
        break;
      case shoot_belt::srv::ManualCurrent::Request::INCREASE:
      case shoot_belt::srv::ManualCurrent::Request::DECREASE:
      {
        const double delta =
          request->operation == shoot_belt::srv::ManualCurrent::Request::INCREASE ?
          manual_current_step_a_ : -manual_current_step_a_;
        if (distance_current_mode_) {
          const double min_offset = manual_min_current_a_ - model_current_a_;
          const double max_offset = manual_max_current_a_ - model_current_a_;
          manual_current_offset_a_ = std::clamp(
            manual_current_offset_a_ + delta, min_offset, max_offset);
          target_current_a = model_current_a_ + manual_current_offset_a_;
        } else {
          target_current_a += delta;
        }
        break;
      }
      default:
        response->message = "Unknown shot-current setting operation";
        RCLCPP_WARN(get_logger(), "%s", response->message.c_str());
        return;
    }

    if (fixed_current_override) {
      // Fixed presets are absolute manual overrides; distance mode is re-entered
      // only when the operator changes the target distance again.
      distance_current_mode_ = false;
      manual_current_offset_a_ = 0.0;
    }

    target_current_a = std::clamp(
      target_current_a, manual_min_current_a_, manual_max_current_a_);
    shoot_current_a_ = target_current_a;
    shoot_current_setpoint_valid_ = true;

    publishManualCurrentState();
    response->success = true;
    response->current_a = static_cast<float>(shoot_current_a_);
    response->message =
      "Shot-current setpoint updated; no motor command was sent";
    RCLCPP_INFO(
      get_logger(),
      "Shot-current setpoint updated to %.3f A (distance mode=%s, offset=%.3f A; setting only)",
      shoot_current_a_, distance_current_mode_ ? "true" : "false",
      manual_current_offset_a_);
  }

  void handleResetOrigin(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    response->success = false;
    bool reset_accepted = false;

    {
      // Reserve RESETTING under the same mutex used by Action acceptance.
      // This rejects duplicate RESETs and prevents Action/RESET races.
      std::lock_guard<std::mutex> lock(goal_mutex_);
      if (shutdown_requested_.load() || !rclcpp::ok()) {
        response->message = "Controller is shutting down";
      } else if (operation_state_ == OperationState::RESETTING) {
        response->message = "Origin initialization is already in progress";
      } else if (origin_initialization_active_.load()) {
        response->message = "Startup origin reset is still in progress";
      } else if (active_.load()) {
        response->message = "Cannot reset origin while an Action is active";
      } else if (emergency_stop_active_.load()) {
        response->message = "Cannot reset origin while emergency stop is active";
      } else if (!shoot_belt::canStartOriginReset(operation_state_)) {
        response->message =
          "RESET is accepted only in RESET_REQUIRED, CANCELLED, ERROR, or RESET_FAILED state";
      } else {
        operation_state_ = OperationState::RESETTING;
        origin_initialization_active_.store(true);
        initialization_complete_.store(false);
        startup_abort_requested_.store(false);
        stop_requested_.store(false);
        cancel_requested_.store(false);
        emergency_stop_event_.store(false);

        // A latched feedback error can be retried after operator intervention.
        // Any continuing fault callback will latch it again and abort RESET.
        feedback_fault_.store(false);
        {
          std::lock_guard<std::mutex> fault_lock(fault_mutex_);
          feedback_fault_text_.clear();
        }
        reset_accepted = true;
      }
    }

    if (!reset_accepted) {
      RCLCPP_WARN(get_logger(), "Origin reset rejected: %s", response->message.c_str());
      return;
    }

    std_msgs::msg::UInt8 resetting_message;
    resetting_message.data = static_cast<uint8_t>(OperationState::RESETTING);
    operation_state_pub_->publish(resetting_message);

    RCLCPP_WARN(get_logger(), "Manual origin initialization requested");
    std::string failure_reason;
    const bool initialized = initializeOrigin(failure_reason);
    const auto final_feedback = getFeedbackSnapshot();

    bool ready = false;
    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      const bool final_safety_check =
        !shutdown_requested_.load() &&
        !emergency_stop_active_.load() &&
        !emergency_stop_event_.load() &&
        !feedback_fault_.load() &&
        !startup_abort_requested_.load() &&
        !stop_requested_.load() &&
        !cancel_requested_.load() &&
        feedbackIsFresh(final_feedback) &&
        final_feedback.mode == shoot_belt::kReadyControlMode &&
        std::abs(static_cast<double>(final_feedback.position)) <= position_tolerance_mm_;

      ready = initialized && final_safety_check;
      origin_initialization_active_.store(false);
      initialization_complete_.store(ready);
      operation_state_ = ready ?
        OperationState::READY : OperationState::RESET_FAILED;
    }

    response->success = ready;
    if (ready) {
      response->message =
        "Origin initialization completed; position mode is holding 0 mm";
    } else {
      if (initialized && failure_reason.empty()) {
        failure_reason =
          "Safety condition changed before READY could be committed";
      }
      response->message = "Origin initialization failed: " + failure_reason;
      if (rclcpp::ok()) {
        publishMode(3U);
        publishCurrent(0.0F);
      }
    }

    std_msgs::msg::UInt8 final_state_message;
    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      final_state_message.data = static_cast<uint8_t>(operation_state_);
    }
    if (rclcpp::ok()) {
      operation_state_pub_->publish(final_state_message);
    }

    if (response->success) {
      RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
    }
  }

  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandle>)
  {
    // Latch cancellation before publishing. publishCommand() then rejects any
    // racing position/non-zero-current command from the worker thread.
    cancel_requested_.store(true);
    publishMode(3U);
    publishCurrent(0.0F);
    RCLCPP_WARN(get_logger(), "Action cancel received; brake command published immediately");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handleAccepted(const std::shared_ptr<GoalHandle> goal_handle)
  {
    publishTimingEvent(goal_handle, "server_goal_accepted_callback");
    std::lock_guard<std::mutex> lock(worker_mutex_);
    if (worker_thread_.joinable()) {
      publishTimingEvent(goal_handle, "server_previous_worker_join_begin");
      worker_thread_.join();
    }
    publishTimingEvent(goal_handle, "server_worker_ready_for_dispatch");
    worker_thread_ = std::thread(
      [this, goal_handle]() {execute(goal_handle);});
  }

  void onStopRequest(const std_msgs::msg::Empty::SharedPtr)
  {
    bool action_was_active = false;
    bool ready_state_cancelled = false;
    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      action_was_active = active_.load();
      stop_requested_.store(true);

      if (origin_initialization_active_.load() ||
        operation_state_ == OperationState::RESETTING ||
        !initialization_complete_.load())
      {
        startup_abort_requested_.store(true);
      }

      if (!action_was_active && operation_state_ == OperationState::READY) {
        operation_state_ = OperationState::CANCELLED;
        ready_state_cancelled = true;
      }
    }

    if (action_was_active) {
      RCLCPP_ERROR(get_logger(), "Dedicated stop request received during Action");
    } else if (ready_state_cancelled) {
      RCLCPP_WARN(
        get_logger(), "Stop request while READY: latching CANCELLED and commanding brake");
    } else {
      RCLCPP_WARN(
        get_logger(),
        "Stop request while idle/startup: preserving current interlock state and commanding brake");
    }

    // stop_requested_ is latched before these writes, so racing control-loop
    // iterations cannot publish a new position or non-zero-current command.
    publishMode(3U);
    publishCurrent(0.0F);
  }

  void onEmergencyStop(const std_msgs::msg::Bool::SharedPtr msg)
  {
    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      emergency_stop_active_.store(msg->data);
      if (msg->data) {
        // Latch every assertion, including a short pulse while idle. Clearing
        // the input does not clear this event; a successful manual RESET does.
        emergency_stop_event_.store(true);
        if (origin_initialization_active_.load() ||
          operation_state_ == OperationState::RESETTING)
        {
          startup_abort_requested_.store(true);
        } else if (!active_.load() && operation_state_ == OperationState::READY) {
          operation_state_ = OperationState::ERROR;
        }
      }
    }

    if (msg->data) {
      RCLCPP_FATAL(get_logger(), "Emergency-stop input asserted; commanding brake now");
      publishMode(3U);
      publishCurrent(0.0F);
    } else {
      RCLCPP_INFO(
        get_logger(),
        "Emergency-stop input cleared; latched stop remains until a successful RESET");
    }
  }

  void markFeedbackFault(const std::string & description)
  {
    {
      // Keep lock order goal_mutex_ -> fault_mutex_, matching RESET handling.
      std::lock_guard<std::mutex> lock(goal_mutex_);
      feedback_fault_.store(true);
      if (operation_state_ == OperationState::READY) {
        operation_state_ = OperationState::ERROR;
      }
      {
        std::lock_guard<std::mutex> fault_lock(fault_mutex_);
        feedback_fault_text_ = description;
      }
    }

    // Feedback faults are safety relevant even while idle in READY.
    publishMode(3U);
    publishCurrent(0.0F);
  }

  void onPositionFeedback(const std_msgs::msg::Float32::SharedPtr msg)
  {
    if (!std::isfinite(msg->data)) {
      markFeedbackFault("Decoded position feedback is non-finite");
      return;
    }
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    feedback_.position = msg->data;
    feedback_.have_position = true;
    feedback_.position_time = Clock::now();
  }

  void onVelocityFeedback(const std_msgs::msg::Float32::SharedPtr msg)
  {
    if (!std::isfinite(msg->data)) {
      markFeedbackFault("Decoded velocity feedback is non-finite");
      return;
    }
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    feedback_.velocity_rad_s = msg->data;
    feedback_.have_velocity = true;
    feedback_.velocity_time = Clock::now();
  }

  void onCurrentFeedback(const std_msgs::msg::Float32::SharedPtr msg)
  {
    if (!std::isfinite(msg->data)) {
      markFeedbackFault("Decoded current feedback is non-finite");
      return;
    }
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    const auto sample_time = Clock::now();
    current_feedback_samples_.emplace_back(
      sample_time, static_cast<double>(msg->data));

    // Retain enough history to detect missing updates and evaluate every
    // sample during the configured continuous-threshold interval.
    const auto retention = std::chrono::duration<double>(current_feedback_timeout_sec_);
    while (current_feedback_samples_.size() > 1U &&
      (sample_time - current_feedback_samples_.front().first) > retention)
    {
      current_feedback_samples_.pop_front();
    }
  }

  void onModeFeedback(const std_msgs::msg::UInt8::SharedPtr msg)
  {
    if (msg->data > 3U) {
      markFeedbackFault("Decoded control-mode feedback is outside [0,3]");
      return;
    }
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    feedback_.mode = msg->data;
    feedback_.have_mode = true;
    feedback_.mode_time = Clock::now();
  }

  void onFeedbackFault(const std_msgs::msg::String::SharedPtr msg)
  {
    if (!msg->data.empty()) {
      markFeedbackFault(msg->data);
    }
  }

  FeedbackSnapshot getFeedbackSnapshot()
  {
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    return feedback_;
  }

  std::vector<std::pair<TimePoint, double>> getCurrentFeedbackSamplesAfter(
    const TimePoint & after)
  {
    std::vector<std::pair<TimePoint, double>> samples;
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    while (!current_feedback_samples_.empty() &&
      current_feedback_samples_.front().first <= after)
    {
      current_feedback_samples_.pop_front();
    }
    for (const auto & sample : current_feedback_samples_) {
      samples.push_back(sample);
    }
    return samples;
  }

  bool feedbackIsFresh(const FeedbackSnapshot & f) const
  {
    if (!f.have_position || !f.have_mode) {
      return false;
    }
    const auto now = Clock::now();
    const auto limit = std::chrono::duration<double>(feedback_timeout_sec_);
    return (now - f.position_time) <= limit && (now - f.mode_time) <= limit;
  }

  Interrupt detectInterrupt(const std::shared_ptr<GoalHandle> & goal_handle)
  {
    if (shutdown_requested_.load() || !rclcpp::ok()) {
      return Interrupt::SHUTDOWN;
    }
    if (emergency_stop_event_.load() || emergency_stop_active_.load()) {
      return Interrupt::EMERGENCY_STOP;
    }
    if (goal_handle->is_canceling() || cancel_requested_.load()) {
      return Interrupt::ACTION_CANCEL;
    }
    if (stop_requested_.load()) {
      return Interrupt::STOP_TOPIC;
    }
    if (feedback_fault_.load()) {
      return Interrupt::FEEDBACK_MALFORMED;
    }
    if (!feedbackIsFresh(getFeedbackSnapshot())) {
      return Interrupt::FEEDBACK_TIMEOUT;
    }
    return Interrupt::NONE;
  }

  bool publishCommand(uint8_t command_type, float value)
  {
    std::lock_guard<std::mutex> command_lock(command_publish_mutex_);
    const bool stop_latched =
      stop_requested_.load() || cancel_requested_.load() ||
      emergency_stop_event_.load() || emergency_stop_active_.load() ||
      startup_abort_requested_.load() || feedback_fault_.load() ||
      shutdown_requested_.load();
    if (stop_latched) {
      const bool safe_zero_current =
        command_type == shoot_belt::msg::ShootBeltCommand::COMMAND_CURRENT &&
        std::abs(value) <= 1.0e-6F;
      const bool brake_mode =
        command_type == shoot_belt::msg::ShootBeltCommand::COMMAND_MODE &&
        std::abs(value - 3.0F) <= 1.0e-6F;
      // Once a stop/fault is latched, block position commands, nonzero current,
      // and any mode other than brake. This prevents a racing control-loop
      // iteration from overwriting the stop command.
      if (!safe_zero_current && !brake_mode) {
        return false;
      }
    }

    shoot_belt::msg::ShootBeltCommand command;
    command.command_type = command_type;
    command.value = value;
    command_pub_->publish(command);
    return true;
  }

  bool publishCurrent(float ampere)
  {
    return publishCommand(shoot_belt::msg::ShootBeltCommand::COMMAND_CURRENT, ampere);
  }

  bool publishVelocity(float velocity_rad_s)
  {
    return publishCommand(
      shoot_belt::msg::ShootBeltCommand::COMMAND_VELOCITY, velocity_rad_s);
  }

  bool publishPosition(float position_mm)
  {
    return publishCommand(
      shoot_belt::msg::ShootBeltCommand::COMMAND_POSITION, position_mm);
  }

  bool publishMode(uint8_t mode)
  {
    return publishCommand(shoot_belt::msg::ShootBeltCommand::COMMAND_MODE, static_cast<float>(mode));
  }

  bool publishOriginReset()
  {
    return publishCommand(
      shoot_belt::msg::ShootBeltCommand::COMMAND_ORIGIN_RESET, 1.0F);
  }

  void sendActionFeedback(
    const std::shared_ptr<GoalHandle> & goal_handle,
    uint8_t phase, float progress, const std::string & detail)
  {
    auto feedback = std::make_shared<Action::Feedback>();
    feedback->phase = phase;
    feedback->progress = std::clamp(progress, 0.0F, 1.0F);
    feedback->active_actuator = "belt_motor";
    feedback->detail = detail;
    goal_handle->publish_feedback(feedback);
  }

  bool waitForInitialFeedback(
    const std::shared_ptr<GoalHandle> & goal_handle, Interrupt & reason)
  {
    const auto deadline = Clock::now() +
      std::chrono::duration<double>(startup_feedback_timeout_sec_);
    while (rclcpp::ok() && Clock::now() < deadline) {
      if (shutdown_requested_.load()) {
        reason = Interrupt::SHUTDOWN;
        return false;
      }
      if (emergency_stop_event_.load() || emergency_stop_active_.load()) {
        reason = Interrupt::EMERGENCY_STOP;
        return false;
      }
      if (goal_handle->is_canceling() || cancel_requested_.load()) {
        reason = Interrupt::ACTION_CANCEL;
        return false;
      }
      if (stop_requested_.load()) {
        reason = Interrupt::STOP_TOPIC;
        return false;
      }
      if (feedback_fault_.load()) {
        reason = Interrupt::FEEDBACK_MALFORMED;
        return false;
      }
      if (feedbackIsFresh(getFeedbackSnapshot())) {
        reason = Interrupt::NONE;
        return true;
      }
      sendActionFeedback(goal_handle, 1U, 0.0F, "Waiting for fresh 0x220/0x230 feedback");
      std::this_thread::sleep_for(control_period_);
    }
    reason = rclcpp::ok() ? Interrupt::FEEDBACK_TIMEOUT : Interrupt::SHUTDOWN;
    return false;
  }

  bool commandModeAndWait(
    uint8_t target_mode,
    const std::shared_ptr<GoalHandle> & goal_handle,
    uint8_t phase,
    Interrupt & reason)
  {
    const auto deadline = Clock::now() +
      std::chrono::duration<double>(mode_confirmation_timeout_sec_);
    bool timing_event_published = false;
    while (rclcpp::ok() && Clock::now() < deadline) {
      reason = detectInterrupt(goal_handle);
      if (reason != Interrupt::NONE) {
        return false;
      }
      const bool mode_command_published = publishMode(target_mode);
      if (target_mode == 0U && !timing_event_published && mode_command_published) {
        publishTimingEvent(goal_handle, "server_current_mode_command_published");
        timing_event_published = true;
      }
      const auto feedback = getFeedbackSnapshot();
      if (feedback.have_mode && feedback.mode == target_mode &&
        (Clock::now() - feedback.mode_time) <=
        std::chrono::duration<double>(feedback_timeout_sec_))
      {
        reason = Interrupt::NONE;
        return true;
      }
      sendActionFeedback(
        goal_handle, phase, 0.1F,
        "Waiting for control-mode feedback " + std::to_string(target_mode));
      std::this_thread::sleep_for(control_period_);
    }
    reason = rclcpp::ok() ? Interrupt::MODE_TIMEOUT : Interrupt::SHUTDOWN;
    return false;
  }

  bool waitWithSafetyChecks(
    double duration_sec,
    uint8_t phase,
    const std::shared_ptr<GoalHandle> & goal_handle,
    Interrupt & reason,
    bool repeat_brake_mode = false,
    int expected_mode = -1)
  {
    const auto deadline = Clock::now() + std::chrono::duration<double>(duration_sec);
    while (rclcpp::ok() && Clock::now() < deadline) {
      reason = detectInterrupt(goal_handle);
      if (reason != Interrupt::NONE) {
        return false;
      }
      if (expected_mode >= 0 && getFeedbackSnapshot().mode !=
        static_cast<uint8_t>(expected_mode))
      {
        reason = Interrupt::MODE_MISMATCH;
        return false;
      }
      if (repeat_brake_mode) {
        publishMode(3U);
      }
      sendActionFeedback(goal_handle, phase, 0.75F, "Brake wait");
      std::this_thread::sleep_for(control_period_);
    }
    if (!rclcpp::ok()) {
      reason = Interrupt::SHUTDOWN;
      return false;
    }
    reason = Interrupt::NONE;
    return true;
  }

  void commandBrakeImmediately()
  {
    // ROS shutdown is handled by the registered pre-shutdown callback. Avoid
    // publishing through an invalid context from a worker/destructor afterward.
    if (!rclcpp::ok()) {
      return;
    }
    // Brake mode first; clear the current setpoint immediately afterward.
    publishMode(3U);
    publishCurrent(0.0F);
    const auto deadline = Clock::now() + std::chrono::duration<double>(brake_wait_sec_);
    while (rclcpp::ok() && Clock::now() < deadline) {
      publishMode(3U);
      publishCurrent(0.0F);
      std::this_thread::sleep_for(control_period_);
    }
  }

  bool startupCanContinue(Interrupt & reason)
  {
    if (shutdown_requested_.load() || !rclcpp::ok()) {
      reason = Interrupt::SHUTDOWN;
      return false;
    }
    if (emergency_stop_active_.load() || emergency_stop_event_.load()) {
      reason = Interrupt::EMERGENCY_STOP;
      return false;
    }
    if (startup_abort_requested_.load()) {
      reason = Interrupt::STOP_TOPIC;
      return false;
    }
    if (feedback_fault_.load()) {
      reason = Interrupt::FEEDBACK_MALFORMED;
      return false;
    }
    reason = Interrupt::NONE;
    return true;
  }

  bool startupCommandModeAndWait(
    uint8_t target_mode,
    Interrupt & reason)
  {
    const auto deadline = Clock::now() +
      std::chrono::duration<double>(mode_confirmation_timeout_sec_);
    while (rclcpp::ok() && Clock::now() < deadline) {
      if (!startupCanContinue(reason)) {
        return false;
      }
      publishMode(target_mode);
      const auto feedback = getFeedbackSnapshot();
      if (feedbackIsFresh(feedback) && feedback.mode == target_mode) {
        reason = Interrupt::NONE;
        return true;
      }
      std::this_thread::sleep_for(control_period_);
    }
    reason = rclcpp::ok() ? Interrupt::MODE_TIMEOUT : Interrupt::SHUTDOWN;
    return false;
  }

  bool waitForOriginResetFeedback(
    const std::shared_ptr<GoalHandle> & goal_handle,
    TimePoint reset_request_time,
    Interrupt & reason)
  {
    const auto deadline = Clock::now() +
      std::chrono::duration<double>(origin_reset_timeout_sec_);
    const auto retry_interval =
      std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(origin_reset_retry_interval_sec_));
    auto next_reset_request_time = reset_request_time + retry_interval;
    TimePoint last_position_time{};
    TimePoint stable_start{};
    bool inside_tolerance = false;
    unsigned int retry_count = 0U;

    while (rclcpp::ok() && Clock::now() < deadline) {
      if (goal_handle) {
        reason = detectInterrupt(goal_handle);
        if (reason != Interrupt::NONE) {
          return false;
        }
      } else if (!startupCanContinue(reason)) {
        return false;
      }

      const auto feedback = getFeedbackSnapshot();
      if (feedbackIsFresh(feedback)) {
        if (feedback.mode != 3U) {
          reason = Interrupt::MODE_MISMATCH;
          return false;
        }

        // Only feedback newer than the latest reset request can confirm it.
        // Stability is evaluated only when a new position sample arrives.
        if (feedback.position_time > reset_request_time &&
          feedback.position_time != last_position_time)
        {
          last_position_time = feedback.position_time;
          const double error_mm = std::abs(static_cast<double>(feedback.position));
          if (error_mm <= position_tolerance_mm_) {
            if (!inside_tolerance) {
              stable_start = Clock::now();
              inside_tolerance = true;
            } else if (Clock::now() - stable_start >=
              std::chrono::duration<double>(position_stable_time_sec_))
            {
              RCLCPP_INFO(
                get_logger(),
                "Origin reset confirmed near 0 mm after %u retries",
                retry_count);
              reason = Interrupt::NONE;
              return true;
            }
          } else {
            inside_tolerance = false;
          }
        }
      } else {
        // Without fresh position feedback, zero cannot be confirmed. Resume
        // periodic origin-reset requests until fresh feedback is available.
        inside_tolerance = false;
      }

      const auto now = Clock::now();
      if (!inside_tolerance && now >= next_reset_request_time) {
        reset_request_time = now;
        if (!publishOriginReset()) {
          reason = Interrupt::INTERNAL_ERROR;
          return false;
        }
        ++retry_count;
        next_reset_request_time = reset_request_time + retry_interval;
      }

      if (goal_handle) {
        sendActionFeedback(
          goal_handle, 6U, 0.94F,
          "Waiting for fresh position feedback near 0 mm after origin reset; retries=" +
          std::to_string(retry_count));
      }
      std::this_thread::sleep_for(control_period_);
    }

    reason = rclcpp::ok() ? Interrupt::ORIGIN_RESET_TIMEOUT : Interrupt::SHUTDOWN;
    return false;
  }

  bool waitForBrakeVelocity(
    const std::shared_ptr<GoalHandle> & goal_handle,
    uint8_t phase,
    Interrupt & reason)
  {
    const auto deadline = Clock::now() +
      std::chrono::duration<double>(brake_timeout_sec_);
    TimePoint last_velocity_time{};
    TimePoint stable_start{};
    bool inside_threshold = false;

    while (rclcpp::ok() && Clock::now() < deadline) {
      if (goal_handle) {
        reason = detectInterrupt(goal_handle);
        if (reason != Interrupt::NONE) {
          return false;
        }
      } else if (!startupCanContinue(reason)) {
        return false;
      }

      const auto feedback = getFeedbackSnapshot();
      if (!feedbackIsFresh(feedback)) {
        reason = Interrupt::FEEDBACK_TIMEOUT;
        return false;
      }
      if (feedback.mode != 3U) {
        reason = Interrupt::MODE_MISMATCH;
        return false;
      }

      const auto now = Clock::now();
      if (feedback.have_velocity) {
        if ((now - feedback.velocity_time) >
          std::chrono::duration<double>(velocity_feedback_timeout_sec_))
        {
          reason = Interrupt::FEEDBACK_TIMEOUT;
          return false;
        }

        // Evaluate the stability window only when a new velocity sample arrives.
        // A frozen near-zero value cannot satisfy the stop condition.
        if (feedback.velocity_time != last_velocity_time) {
          last_velocity_time = feedback.velocity_time;
          if (std::abs(static_cast<double>(feedback.velocity_rad_s)) <=
            brake_velocity_threshold_rad_s_)
          {
            if (!inside_threshold) {
              stable_start = now;
              inside_threshold = true;
            } else if ((now - stable_start) >=
              std::chrono::duration<double>(brake_velocity_stable_time_sec_))
            {
              reason = Interrupt::NONE;
              RCLCPP_INFO(
                get_logger(),
                "Brake complete: velocity %.4f rad/s remained within +/-%.4f rad/s",
                feedback.velocity_rad_s, brake_velocity_threshold_rad_s_);
              return true;
            }
          } else {
            inside_threshold = false;
          }
        }
      }

      publishCurrent(0.0F);
      publishMode(3U);
      if (goal_handle) {
        const std::string velocity_detail = feedback.have_velocity ?
          ("Braking: velocity=" + std::to_string(feedback.velocity_rad_s) + " rad/s") :
          "Braking: waiting for first velocity feedback";
        sendActionFeedback(goal_handle, phase, 0.72F, velocity_detail);
      }
      std::this_thread::sleep_for(control_period_);
    }

    reason = rclcpp::ok() ? Interrupt::BRAKE_TIMEOUT : Interrupt::SHUTDOWN;
    return false;
  }

  bool checkOriginReturnSafety(
    const std::shared_ptr<GoalHandle> & goal_handle,
    Interrupt & reason)
  {
    if (goal_handle) {
      reason = detectInterrupt(goal_handle);
      return reason == Interrupt::NONE;
    }
    return startupCanContinue(reason);
  }

  bool waitForPositionHold(
    const std::shared_ptr<GoalHandle> & goal_handle,
    TimePoint position_mode_request_time,
    uint8_t phase,
    Interrupt & reason)
  {
    const auto deadline = Clock::now() +
      std::chrono::duration<double>(origin_reset_timeout_sec_);

    while (rclcpp::ok() && Clock::now() < deadline) {
      if (!checkOriginReturnSafety(goal_handle, reason)) {
        return false;
      }

      const auto feedback = getFeedbackSnapshot();
      if (!feedbackIsFresh(feedback)) {
        reason = Interrupt::FEEDBACK_TIMEOUT;
        return false;
      }
      if (feedback.mode != shoot_belt::kPositionControlMode) {
        reason = Interrupt::MODE_MISMATCH;
        return false;
      }
      if (!publishPosition(0.0F)) {
        reason = Interrupt::INTERNAL_ERROR;
        return false;
      }

      // Keep the zero target refreshed until a post-switch position sample
      // confirms that the mechanism is holding near the requested position.
      // Require a position sample received after requesting position mode.
      // This avoids treating the pre-switch 0 mm feedback as proof of active hold.
      if (feedback.position_time > position_mode_request_time &&
        std::abs(static_cast<double>(feedback.position)) <= position_tolerance_mm_)
      {
        RCLCPP_INFO(
          get_logger(),
          "Position hold confirmed at %.3f mm in position-control mode",
          static_cast<double>(feedback.position));
        reason = Interrupt::NONE;
        return true;
      }

      if (goal_handle) {
        sendActionFeedback(
          goal_handle, phase, 0.98F,
          "Waiting for fresh position feedback near 0 mm in position-control mode");
      }
      std::this_thread::sleep_for(control_period_);
    }

    reason = rclcpp::ok() ? Interrupt::ORIGIN_RESET_TIMEOUT : Interrupt::SHUTDOWN;
    return false;
  }

  void publishOriginReturnFeedback(
    const std::shared_ptr<GoalHandle> & goal_handle,
    uint8_t phase,
    float progress,
    const std::string & detail)
  {
    if (goal_handle) {
      sendActionFeedback(goal_handle, phase, progress, detail);
    }
  }

  bool commandVelocityModeAndWait(
    float target_velocity_rad_s,
    const std::shared_ptr<GoalHandle> & goal_handle,
    uint8_t phase,
    Interrupt & reason)
  {
    const auto deadline = Clock::now() +
      std::chrono::duration<double>(mode_confirmation_timeout_sec_);

    while (rclcpp::ok() && Clock::now() < deadline) {
      if (!checkOriginReturnSafety(goal_handle, reason)) {
        return false;
      }

      if (!publishVelocity(target_velocity_rad_s) || !publishMode(1U)) {
        reason = Interrupt::INTERNAL_ERROR;
        return false;
      }

      const auto feedback = getFeedbackSnapshot();
      if (!feedbackIsFresh(feedback)) {
        reason = Interrupt::FEEDBACK_TIMEOUT;
        return false;
      }
      if (feedback.mode == 1U) {
        reason = Interrupt::NONE;
        return true;
      }

      publishOriginReturnFeedback(
        goal_handle, phase, 0.82F,
        "Waiting for velocity-control mode feedback");
      std::this_thread::sleep_for(control_period_);
    }

    reason = rclcpp::ok() ? Interrupt::MODE_TIMEOUT : Interrupt::SHUTDOWN;
    return false;
  }

  bool performOriginReturnAndReset(
    const std::shared_ptr<GoalHandle> & goal_handle,
    uint8_t phase,
    Interrupt & reason)
  {
    auto feedback = getFeedbackSnapshot();
    if (!feedbackIsFresh(feedback)) {
      reason = Interrupt::FEEDBACK_TIMEOUT;
      return false;
    }

    shoot_belt::OriginReturnWindow window;
    try {
      window = shoot_belt::selectOriginReturnWindow(
        static_cast<double>(feedback.position),
        origin_return_interval_mm_,
        origin_search_start_offset_mm_,
        max_acceleration_distance_mm_);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Cannot select origin-return window: %s", e.what());
      reason = Interrupt::INTERNAL_ERROR;
      return false;
    }

    const auto in_window = [&window](double position_mm) {
        return position_mm >= window.lower_mm && position_mm <= window.upper_mm;
      };
    const bool already_in_window = in_window(static_cast<double>(feedback.position));
    const float forward_velocity = static_cast<float>(origin_return_velocity_rad_s_);
    const float reverse_velocity = -forward_velocity;
    const float initial_velocity_magnitude = static_cast<float>(
      origin_return_velocity_ramp_enabled_ ?
      std::min(origin_return_initial_velocity_rad_s_, origin_return_velocity_rad_s_) :
      origin_return_velocity_rad_s_);
    const bool initially_in_slow_zone = shoot_belt::isInOriginReturnSlowZone(
      static_cast<double>(feedback.position), origin_return_interval_mm_,
      origin_return_slow_zone_width_mm_);
    const float initial_reverse_velocity_magnitude = initially_in_slow_zone ?
      std::min(initial_velocity_magnitude,
        static_cast<float>(origin_return_slow_velocity_rad_s_)) :
      initial_velocity_magnitude;
    const auto approach_deadline = Clock::now() +
      std::chrono::duration<double>(origin_approach_timeout_sec_);

    RCLCPP_INFO(
      get_logger(),
      "Origin-return window selected: current=%.3f mm, window=[%.3f, %.3f] mm, "
      "interval=%.3f mm, start_offset=%.3f mm, end_offset=%.3f mm",
      feedback.position, window.lower_mm, window.upper_mm,
      origin_return_interval_mm_, origin_search_start_offset_mm_,
      max_acceleration_distance_mm_);

    // Start at low speed when ramping is enabled; otherwise preserve the
    // legacy immediate full-speed command. The loops below follow this setting.
    const float initial_velocity = already_in_window ?
      -initial_reverse_velocity_magnitude : initial_velocity_magnitude;
    if (!commandVelocityModeAndWait(initial_velocity, goal_handle, phase, reason)) {
      return false;
    }

    float commanded_velocity = initial_velocity;
    TimePoint last_velocity_command_time = Clock::now();
    const auto publishRampedVelocity = [&](float target_velocity) {
        const auto now = Clock::now();
        if (origin_return_velocity_ramp_enabled_) {
          const double elapsed_sec =
            std::chrono::duration<double>(now - last_velocity_command_time).count();
          commanded_velocity = static_cast<float>(shoot_belt::rampTowards(
              commanded_velocity, target_velocity,
              origin_return_velocity_ramp_rate_rad_s2_, elapsed_sec));
        } else {
          // Legacy behavior: apply the full signed target immediately.
          commanded_velocity = target_velocity;
        }
        last_velocity_command_time = now;
        return publishVelocity(commanded_velocity);
      };

    bool window_reached = already_in_window;
    while (!window_reached && rclcpp::ok()) {
      if (!checkOriginReturnSafety(goal_handle, reason)) {
        return false;
      }
      if (Clock::now() >= approach_deadline) {
        reason = Interrupt::ORIGIN_APPROACH_TIMEOUT;
        return false;
      }

      feedback = getFeedbackSnapshot();
      if (!feedbackIsFresh(feedback)) {
        reason = Interrupt::FEEDBACK_TIMEOUT;
        return false;
      }
      if (feedback.mode != 1U) {
        reason = Interrupt::MODE_MISMATCH;
        return false;
      }

      const double position_mm = static_cast<double>(feedback.position);
      if (position_mm > window.upper_mm) {
        try {
          window = shoot_belt::selectOriginReturnWindow(
            position_mm, origin_return_interval_mm_, origin_search_start_offset_mm_,
            max_acceleration_distance_mm_);
        } catch (const std::exception & e) {
          RCLCPP_ERROR(get_logger(), "Cannot advance origin-return window: %s", e.what());
          reason = Interrupt::INTERNAL_ERROR;
          return false;
        }
        RCLCPP_INFO(
          get_logger(),
          "Forward motion passed a window; selecting next window [%.3f, %.3f] mm",
          window.lower_mm, window.upper_mm);
      }

      window_reached = in_window(position_mm);
      if (!window_reached) {
        if (!publishRampedVelocity(forward_velocity)) {
          reason = Interrupt::INTERNAL_ERROR;
          return false;
        }
        publishOriginReturnFeedback(
          goal_handle, phase, 0.84F,
          "Ramping forward velocity to +" + std::to_string(forward_velocity) +
          " rad/s; commanded=" + std::to_string(commanded_velocity) +
          " rad/s; target window=[" + std::to_string(window.lower_mm) +
          ", " + std::to_string(window.upper_mm) + "] mm");
        std::this_thread::sleep_for(control_period_);
      }
    }

    if (!rclcpp::ok()) {
      reason = Interrupt::SHUTDOWN;
      return false;
    }

    // Start the reverse-position stability window only after observing actual
    // reverse movement; this prevents the command/actuator response delay from
    // being mistaken for a stationary condition.
    feedback = getFeedbackSnapshot();
    if (!feedbackIsFresh(feedback) || feedback.mode != 1U) {
      reason = feedbackIsFresh(feedback) ?
        Interrupt::MODE_MISMATCH : Interrupt::FEEDBACK_TIMEOUT;
      return false;
    }
    const double reverse_start_position_mm = static_cast<double>(feedback.position);
    TimePoint last_position_time = feedback.position_time;
    last_velocity_command_time = Clock::now();

    const auto return_deadline = Clock::now() +
      std::chrono::duration<double>(origin_return_timeout_sec_);
    const auto position_stable_duration =
      std::chrono::duration<double>(origin_return_position_stable_time_sec_);
    const auto current_stable_duration =
      std::chrono::duration<double>(origin_return_current_stable_time_sec_);
    const auto current_feedback_timeout =
      std::chrono::duration<double>(current_feedback_timeout_sec_);
    std::deque<std::pair<TimePoint, double>> recent_positions;
    shoot_belt::CurrentThresholdDetector<TimePoint, std::chrono::duration<double>>
    current_threshold_detector;
    shoot_belt::PositionAndCurrentDetector<TimePoint, std::chrono::duration<double>>
    position_and_current_detector;
    bool reverse_motion_detected = false;
    bool origin_reached = false;
    TimePoint current_monitor_start_time{};
    TimePoint last_current_time{};

    while (rclcpp::ok() && Clock::now() < return_deadline) {
      if (!checkOriginReturnSafety(goal_handle, reason)) {
        return false;
      }

      feedback = getFeedbackSnapshot();
      if (!feedbackIsFresh(feedback)) {
        reason = Interrupt::FEEDBACK_TIMEOUT;
        return false;
      }
      if (feedback.mode != 1U) {
        reason = Interrupt::MODE_MISMATCH;
        return false;
      }

      const bool new_position_sample = feedback.position_time != last_position_time;
      if (new_position_sample) {
        last_position_time = feedback.position_time;
        const double position_mm = static_cast<double>(feedback.position);

        if (position_mm <=
          reverse_start_position_mm - origin_reverse_motion_threshold_mm_)
        {
          if (!reverse_motion_detected) {
            // Start either detection method only after actual reverse movement.
            // Current samples received before this point are deliberately ignored.
            reverse_motion_detected = true;
            recent_positions.clear();
            current_threshold_detector.reset();
            position_and_current_detector.reset();
            current_monitor_start_time = Clock::now();
            last_current_time = current_monitor_start_time;
          }
        }
      }

      if (reverse_motion_detected) {
        if (origin_return_detection_method_ == "position") {
          if (new_position_sample) {
            recent_positions.emplace_back(
              feedback.position_time, static_cast<double>(feedback.position));

            double position_range_mm = std::numeric_limits<double>::infinity();
            if (shoot_belt::hasStablePositionWindow(
                recent_positions, feedback.position_time, position_stable_duration,
                origin_return_position_tolerance_mm_, position_range_mm))
            {
              origin_reached = true;
              RCLCPP_INFO(
                get_logger(),
                "Origin return stopped by position feedback: range %.3f mm over %.3f s "
                "(tolerance %.3f mm)",
                position_range_mm, origin_return_position_stable_time_sec_,
                origin_return_position_tolerance_mm_);
              break;
            }
          }
        } else if (origin_return_detection_method_ == "current") {
          const auto current_samples =
            getCurrentFeedbackSamplesAfter(last_current_time);
          for (const auto & sample : current_samples) {
            if ((sample.first - last_current_time) > current_feedback_timeout) {
              RCLCPP_ERROR(
                get_logger(),
                "Current feedback gap exceeded %.3f s during origin detection",
                current_feedback_timeout_sec_);
              reason = Interrupt::FEEDBACK_TIMEOUT;
              return false;
            }

            last_current_time = sample.first;
            if (current_threshold_detector.update(
                sample.first, sample.second,
                origin_return_current_threshold_a_, current_stable_duration))
            {
              origin_reached = true;
              RCLCPP_INFO(
                get_logger(),
                "Origin return stopped by current feedback: current=%.3f A "
                "(absolute=%.3f A, threshold=%.3f A, stable=%.3f s)",
                sample.second, std::abs(sample.second),
                origin_return_current_threshold_a_,
                origin_return_current_stable_time_sec_);
              break;
            }
          }

          if (origin_reached) {
            break;
          }

          const auto now = Clock::now();
          if ((now - last_current_time) > current_feedback_timeout) {
            RCLCPP_ERROR(
              get_logger(),
              "Current feedback timed out during origin detection (age %.3f s)",
              std::chrono::duration<double>(now - last_current_time).count());
            reason = Interrupt::FEEDBACK_TIMEOUT;
            return false;
          }
        } else {
          // Combined mode: keep the latest position-stability and current-
          // threshold conditions independently updated. Either condition
          // becoming false clears the combined detection state.
          if (new_position_sample) {
            position_and_current_detector.updatePosition(
              feedback.position_time, static_cast<double>(feedback.position),
              position_stable_duration, origin_return_position_tolerance_mm_);
          }

          const auto current_samples =
            getCurrentFeedbackSamplesAfter(last_current_time);
          for (const auto & sample : current_samples) {
            if ((sample.first - last_current_time) > current_feedback_timeout) {
              RCLCPP_ERROR(
                get_logger(),
                "Current feedback gap exceeded %.3f s during combined origin detection",
                current_feedback_timeout_sec_);
              reason = Interrupt::FEEDBACK_TIMEOUT;
              return false;
            }

            last_current_time = sample.first;
            position_and_current_detector.updateCurrent(
              sample.first, sample.second,
              origin_return_current_threshold_a_, current_stable_duration);
          }

          const auto now = Clock::now();
          if ((now - last_current_time) > current_feedback_timeout) {
            RCLCPP_ERROR(
              get_logger(),
              "Current feedback timed out during combined origin detection (age %.3f s)",
              std::chrono::duration<double>(now - last_current_time).count());
            reason = Interrupt::FEEDBACK_TIMEOUT;
            return false;
          }

          if (position_and_current_detector.isDetected()) {
            origin_reached = true;
            RCLCPP_INFO(
              get_logger(),
              "Origin return stopped by combined position/current feedback: "
              "position range=%.3f mm (tolerance=%.3f mm, stable=%.3f s), "
              "absolute current >= %.3f A (stable=%.3f s)",
              position_and_current_detector.positionRangeMm(),
              origin_return_position_tolerance_mm_,
              origin_return_position_stable_time_sec_,
              origin_return_current_threshold_a_,
              origin_return_current_stable_time_sec_);
            break;
          }
        }
      }

      const bool in_slow_zone = shoot_belt::isInOriginReturnSlowZone(
        static_cast<double>(feedback.position), origin_return_interval_mm_,
        origin_return_slow_zone_width_mm_);
      const float reverse_target_velocity = in_slow_zone ?
        -static_cast<float>(origin_return_slow_velocity_rad_s_) : reverse_velocity;
      if (!publishRampedVelocity(reverse_target_velocity)) {
        reason = Interrupt::INTERNAL_ERROR;
        return false;
      }
      const std::string current_wait_text =
        "waiting for |current| >= " +
        std::to_string(origin_return_current_threshold_a_) + " A continuously for " +
        std::to_string(origin_return_current_stable_time_sec_) + " s";
      const std::string detection_wait_text =
        origin_return_detection_method_ == "current" ? current_wait_text :
        (origin_return_detection_method_ == "position_and_current" ?
        ("waiting for position stability AND " + current_wait_text) :
        "waiting for position stability");
      publishOriginReturnFeedback(
        goal_handle, static_cast<uint8_t>(phase + 1U), 0.90F,
        "Reverse velocity target=" + std::to_string(reverse_target_velocity) +
        " rad/s; commanded=" + std::to_string(commanded_velocity) +
        " rad/s; slow_zone=" + (in_slow_zone ? "yes" : "no") +
        "; " + detection_wait_text);
      std::this_thread::sleep_for(control_period_);
    }

    if (!origin_reached) {
      reason = rclcpp::ok() ? Interrupt::ORIGIN_RETURN_TIMEOUT : Interrupt::SHUTDOWN;
      return false;
    }

    // Stop velocity motion, verify brake mode and the existing 0x210 velocity
    // feedback, then reset the coordinate origin while remaining in brake mode.
    if (!publishVelocity(0.0F) || !publishCurrent(0.0F)) {
      reason = Interrupt::INTERNAL_ERROR;
      return false;
    }

    const bool brake_mode_confirmed = goal_handle ?
      commandModeAndWait(3U, goal_handle,
        static_cast<uint8_t>(phase + 2U), reason) :
      startupCommandModeAndWait(3U, reason);
    if (!brake_mode_confirmed) {
      return false;
    }
    if (!waitForBrakeVelocity(
        goal_handle, static_cast<uint8_t>(phase + 2U), reason))
    {
      return false;
    }

    const auto reset_request_time = Clock::now();
    if (!publishOriginReset()) {
      reason = Interrupt::INTERNAL_ERROR;
      return false;
    }
    if (!waitForOriginResetFeedback(goal_handle, reset_request_time, reason)) {
      return false;
    }

    // The origin reset is confirmed while BRAKE mode is active. Preload the
    // 0 mm target before enabling position control, then verify both the mode
    // feedback and a fresh post-switch position sample near the target.
    if (!publishCurrent(0.0F) || !publishPosition(0.0F)) {
      reason = Interrupt::INTERNAL_ERROR;
      return false;
    }
    const auto position_mode_request_time = Clock::now();
    const bool position_mode_confirmed = goal_handle ?
      commandModeAndWait(shoot_belt::kPositionControlMode, goal_handle,
        static_cast<uint8_t>(phase + 3U), reason) :
      startupCommandModeAndWait(shoot_belt::kPositionControlMode, reason);
    if (!position_mode_confirmed) {
      return false;
    }
    if (!waitForPositionHold(
        goal_handle, position_mode_request_time,
        static_cast<uint8_t>(phase + 4U), reason))
    {
      return false;
    }
    if (!checkOriginReturnSafety(goal_handle, reason)) {
      return false;
    }

    reason = Interrupt::NONE;
    return true;
  }

  void initializeStartupOrigin()
  {
    Interrupt reason = Interrupt::NONE;
    try {
      // Wait for fresh position/mode feedback before issuing the coordinate reset.
      const auto feedback_deadline = Clock::now() +
        std::chrono::duration<double>(startup_feedback_timeout_sec_);
      while (rclcpp::ok() && Clock::now() < feedback_deadline) {
        if (!startupCanContinue(reason)) {
          throw reason;
        }
        if (feedbackIsFresh(getFeedbackSnapshot())) {
          break;
        }
        std::this_thread::sleep_for(control_period_);
      }
      if (!feedbackIsFresh(getFeedbackSnapshot())) {
        reason = rclcpp::ok() ? Interrupt::FEEDBACK_TIMEOUT : Interrupt::SHUTDOWN;
        throw reason;
      }

      // Keep the motor in BRAKE mode and clear the current setpoint.
      if (!publishMode(3U) || !publishCurrent(0.0F)) {
        reason = Interrupt::INTERNAL_ERROR;
        throw reason;
      }
      if (!startupCommandModeAndWait(3U, reason)) {
        throw reason;
      }

      // CAN ID 0x140 only resets the position coordinate to 0 mm.
      // No velocity command, position target, or position-control mode is issued.
      const auto reset_request_time = Clock::now();
      if (!publishOriginReset()) {
        reason = Interrupt::INTERNAL_ERROR;
        throw reason;
      }
      if (!waitForOriginResetFeedback(nullptr, reset_request_time, reason)) {
        throw reason;
      }

      RCLCPP_INFO(
        get_logger(),
        "Startup coordinate reset confirmed at 0 mm; staying in RESET_REQUIRED "
        "with BRAKE mode and 0 A until manual RESET");
    } catch (Interrupt caught) {
      reason = caught;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Startup origin-reset exception: %s", e.what());
      reason = Interrupt::INTERNAL_ERROR;
    } catch (...) {
      RCLCPP_ERROR(get_logger(), "Unknown startup origin-reset exception");
      reason = Interrupt::INTERNAL_ERROR;
    }

    // Regardless of success/failure, startup remains interlocked in RESET_REQUIRED.
    // updateOperationState() continues repeating BRAKE mode and 0 A.
    if (rclcpp::ok()) {
      publishMode(3U);
      publishCurrent(0.0F);
    }
    origin_initialization_active_.store(false);

    if (reason != Interrupt::NONE) {
      RCLCPP_ERROR(
        get_logger(),
        "Startup coordinate reset did not complete: %s. "
        "Controller remains in RESET_REQUIRED; manual RESET is required.",
        interruptText(reason).c_str());
    }
  }

  bool initializeOrigin(std::string & failure_reason)
  {
    Interrupt reason = Interrupt::NONE;
    try {
      const auto feedback_deadline = Clock::now() +
        std::chrono::duration<double>(startup_feedback_timeout_sec_);
      while (rclcpp::ok() && Clock::now() < feedback_deadline) {
        if (!startupCanContinue(reason)) {
          throw reason;
        }
        if (feedbackIsFresh(getFeedbackSnapshot())) {
          break;
        }
        std::this_thread::sleep_for(control_period_);
      }
      if (!feedbackIsFresh(getFeedbackSnapshot())) {
        reason = rclcpp::ok() ? Interrupt::FEEDBACK_TIMEOUT : Interrupt::SHUTDOWN;
        throw reason;
      }

      RCLCPP_INFO(get_logger(), "Origin initialization: commanding brake mode before origin reset");
      publishCurrent(0.0F);
      if (!startupCommandModeAndWait(3U, reason)) {
        throw reason;
      }

      if (!waitForBrakeVelocity(nullptr, 1U, reason)) {
        throw reason;
      }

      if (!performOriginReturnAndReset(nullptr, 5U, reason)) {
        throw reason;
      }

      initialization_complete_.store(true);
      RCLCPP_INFO(
        get_logger(),
        "Origin initialization complete after velocity-based return; position mode is holding 0 mm");
      failure_reason.clear();
      return true;
    } catch (Interrupt caught) {
      reason = caught;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Origin initialization exception: %s", e.what());
      reason = Interrupt::INTERNAL_ERROR;
    } catch (...) {
      RCLCPP_ERROR(get_logger(), "Unknown origin initialization exception");
      reason = Interrupt::INTERNAL_ERROR;
    }

    if (rclcpp::ok()) {
      publishMode(3U);
      publishCurrent(0.0F);
    }
    failure_reason = interruptText(reason);
    RCLCPP_ERROR(
      get_logger(),
      "Origin initialization failed: %s. Actions remain disabled until initialization succeeds.",
      failure_reason.c_str());
    return false;
  }

  void execute(const std::shared_ptr<GoalHandle> goal_handle)
  {
    publishTimingEvent(goal_handle, "server_execute_started");
    auto result = std::make_shared<Action::Result>();
    Interrupt reason = Interrupt::NONE;
    bool action_succeeded = false;
    float start_position = 0.0F;
    const double current_for_this_action = active_shoot_current_a_;
    try {
      sendActionFeedback(goal_handle, 1U, 0.0F, "Checking feedback and capturing start position");
      if (!waitForInitialFeedback(goal_handle, reason)) {
        throw reason;
      }
      publishTimingEvent(goal_handle, "server_initial_feedback_ready");

      start_position = getFeedbackSnapshot().position;

      // Ensure no stale non-zero current setpoint is active before entering current mode.
      publishCurrent(0.0F);
      sendActionFeedback(goal_handle, 2U, 0.05F, "Requesting current-control mode");
      if (!commandModeAndWait(0U, goal_handle, 2U, reason)) {
        throw reason;
      }
      publishTimingEvent(goal_handle, "server_current_mode_feedback_confirmed");

      sendActionFeedback(
        goal_handle, 3U, 0.1F, shoot_current_ramp_enabled_ ?
        "Ramped-current acceleration started" : "Direct-current acceleration started");
      const auto acceleration_start = Clock::now();
      bool first_nonzero_current_event_published = false;
      bool acceleration_complete = false;
      float commanded_current_a = static_cast<float>(shoot_current_ramp_enabled_ ?
        std::min(shoot_current_initial_a_, current_for_this_action) :
        current_for_this_action);
      if (!publishCurrent(commanded_current_a)) {
        throw Interrupt::INTERNAL_ERROR;
      }
      if (commanded_current_a > 0.0F) {
        publishTimingEvent(goal_handle, "server_first_nonzero_current_published");
        first_nonzero_current_event_published = true;
      }
      TimePoint last_current_command_time = Clock::now();
      while (rclcpp::ok()) {
        reason = detectInterrupt(goal_handle);
        if (reason != Interrupt::NONE) {
          throw reason;
        }
        if (Clock::now() - acceleration_start >=
          std::chrono::duration<double>(acceleration_timeout_sec_))
        {
          throw Interrupt::ACCELERATION_TIMEOUT;
        }

        const auto feedback = getFeedbackSnapshot();
        if (feedback.mode != 0U) {
          throw Interrupt::MODE_MISMATCH;
        }
        const double moved_mm = std::abs(
          static_cast<double>(feedback.position) - static_cast<double>(start_position));
        if (moved_mm >= max_acceleration_distance_mm_) {
          acceleration_complete = true;
          break;
        }

        const auto current_update_time = Clock::now();
        const double current_elapsed_sec =
          std::chrono::duration<double>(current_update_time - last_current_command_time).count();
        if (shoot_current_ramp_enabled_) {
          commanded_current_a = static_cast<float>(shoot_belt::rampTowards(
              commanded_current_a, current_for_this_action,
              shoot_current_ramp_rate_a_per_sec_, current_elapsed_sec));
        }
        last_current_command_time = current_update_time;
        if (!publishCurrent(commanded_current_a)) {
          throw Interrupt::INTERNAL_ERROR;
        }
        if (!first_nonzero_current_event_published && commanded_current_a > 0.0F) {
          publishTimingEvent(goal_handle, "server_first_nonzero_current_published");
          first_nonzero_current_event_published = true;
        }
        const float progress = static_cast<float>(
          std::min(0.65, 0.1 + 0.55 * moved_mm / max_acceleration_distance_mm_));
        sendActionFeedback(
          goal_handle, 3U, progress,
          "Accelerating: delta position=" + std::to_string(moved_mm) + " mm");
        std::this_thread::sleep_for(control_period_);
      }
      if (!acceleration_complete) {
        throw Interrupt::SHUTDOWN;
      }

      // Normal path: zero current, then transition to brake mode.
      publishCurrent(0.0F);
      sendActionFeedback(goal_handle, 4U, 0.68F, "Switching to brake mode");
      if (!commandModeAndWait(3U, goal_handle, 4U, reason)) {
        throw reason;
      }
      if (!waitForBrakeVelocity(goal_handle, 4U, reason)) {
        throw reason;
      }

      if (!performOriginReturnAndReset(goal_handle, 5U, reason)) {
        throw reason;
      }

      reason = detectInterrupt(goal_handle);
      if (reason != Interrupt::NONE) {
        throw reason;
      }
      result->success = true;
      result->final_state = 5U;
      result->error_code = 0U;
      result->failed_actuator.clear();
      result->reason =
        "Completed; velocity-based origin return stopped, origin reset to 0 mm, "
        "and position control is holding 0 mm";
      goal_handle->succeed(result);
      publishTimingEvent(goal_handle, "server_result_transition_completed");
      action_succeeded = true;
      RCLCPP_INFO(
        get_logger(),
        "Action completed; origin reset to 0 mm and position control is holding 0 mm");
    } catch (Interrupt caught) {
      reason = caught;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Unexpected exception in Action: %s", e.what());
      reason = Interrupt::INTERNAL_ERROR;
    } catch (...) {
      RCLCPP_ERROR(get_logger(), "Unknown exception in Action");
      reason = Interrupt::INTERNAL_ERROR;
    }

    if (reason != Interrupt::NONE) {
      RCLCPP_ERROR(
        get_logger(), "Stopping Action: %s; switching to brake mode without position return",
        interruptText(reason).c_str());
      if (rclcpp::ok()) {
        commandBrakeImmediately();
      }

      result->success = false;
      result->final_state = (reason == Interrupt::STOP_TOPIC) ? 6U :
        ((reason == Interrupt::ACTION_CANCEL) ? 8U : 7U);
      result->error_code = errorCode(reason);
      result->failed_actuator = "belt_motor";
      result->reason = interruptText(reason);

      if (rclcpp::ok()) {
        if (reason == Interrupt::ACTION_CANCEL && goal_handle->is_canceling()) {
          goal_handle->canceled(result);
        } else {
          goal_handle->abort(result);
        }
        publishTimingEvent(goal_handle, "server_result_transition_completed");
      }
    }

    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      // Decide the terminal state before clearing active_. A stop/cancel/fault
      // arriving just before this lock must not be erased and followed by READY.
      operation_state_ = shoot_belt::actionTerminalState(
        emergency_stop_active_.load() || emergency_stop_event_.load() ||
        feedback_fault_.load(),
        reason == Interrupt::STOP_TOPIC || reason == Interrupt::ACTION_CANCEL ||
        stop_requested_.load() || cancel_requested_.load(),
        action_succeeded);
      active_.store(false);
    }
  }

  static uint16_t errorCode(Interrupt reason)
  {
    switch (reason) {
      case Interrupt::STOP_TOPIC: return 1U;
      case Interrupt::ACTION_CANCEL: return 2U;
      case Interrupt::FEEDBACK_MALFORMED: return 3U;
      case Interrupt::FEEDBACK_TIMEOUT: return 4U;
      case Interrupt::MODE_TIMEOUT: return 5U;
      case Interrupt::ACCELERATION_TIMEOUT: return 6U;
      case Interrupt::POSITION_RETURN_TIMEOUT: return 7U;
      case Interrupt::ORIGIN_RESET_TIMEOUT: return 12U;
      case Interrupt::ORIGIN_APPROACH_TIMEOUT: return 14U;
      case Interrupt::ORIGIN_RETURN_TIMEOUT: return 15U;
      case Interrupt::BRAKE_TIMEOUT: return 13U;
      case Interrupt::SHUTDOWN: return 8U;
      case Interrupt::INTERNAL_ERROR: return 9U;
      case Interrupt::EMERGENCY_STOP: return 10U;
      case Interrupt::MODE_MISMATCH: return 11U;
      case Interrupt::NONE: return 0U;
    }
    return 9U;
  }

  static std::string interruptText(Interrupt reason)
  {
    switch (reason) {
      case Interrupt::STOP_TOPIC: return "Dedicated stop topic received";
      case Interrupt::EMERGENCY_STOP: return "Emergency-stop input asserted";
      case Interrupt::ACTION_CANCEL: return "Action cancellation requested";
      case Interrupt::FEEDBACK_MALFORMED: return "Malformed or non-finite CAN feedback";
      case Interrupt::FEEDBACK_TIMEOUT: return "CAN position/control-mode/velocity/current feedback timed out";
      case Interrupt::MODE_TIMEOUT: return "Control-mode confirmation timed out";
      case Interrupt::MODE_MISMATCH: return "Unexpected control-mode feedback during active phase";
      case Interrupt::ACCELERATION_TIMEOUT: return "Maximum acceleration distance was not reached in time";
      case Interrupt::POSITION_RETURN_TIMEOUT: return "Position target / origin hold timed out";
      case Interrupt::ORIGIN_APPROACH_TIMEOUT: return "Positive-velocity approach did not reach an origin-return window before timeout";
      case Interrupt::ORIGIN_RETURN_TIMEOUT: return "Reverse-velocity return did not reach the configured origin-detection condition before timeout";
      case Interrupt::ORIGIN_RESET_TIMEOUT: return "Origin reset was not confirmed by fresh 0 mm position feedback";
      case Interrupt::BRAKE_TIMEOUT: return "Motor velocity did not reach the stop threshold before brake timeout";
      case Interrupt::SHUTDOWN: return "ROS shutdown requested";
      case Interrupt::INTERNAL_ERROR: return "Internal controller error";
      case Interrupt::NONE: return "No error";
    }
    return "Unknown error";
  }

  double shoot_current_a_{0.0};
  bool shoot_current_ramp_enabled_{true};
  double shoot_current_initial_a_{5.0};
  double shoot_current_ramp_rate_a_per_sec_{70.0};
  double min_shoot_current_a_{0.1};
  double max_shoot_current_a_{80.0};
  double max_acceleration_distance_mm_{585.0};
  double brake_wait_sec_{0.3};
  double brake_velocity_threshold_rad_s_{0.2};
  double brake_velocity_stable_time_sec_{0.1};
  double brake_timeout_sec_{3.0};
  double velocity_feedback_timeout_sec_{0.2};
  int control_period_ms_{10};
  double feedback_timeout_sec_{0.2};
  double startup_feedback_timeout_sec_{1.0};
  double mode_confirmation_timeout_sec_{0.5};
  double acceleration_timeout_sec_{1.5};
  double position_tolerance_mm_{1.415};
  double position_stable_time_sec_{0.1};
  double origin_return_interval_mm_{1125.0};
  double origin_search_start_offset_mm_{10.0};
  bool origin_return_velocity_ramp_enabled_{false};
  double origin_return_velocity_rad_s_{15.0};
  double origin_return_initial_velocity_rad_s_{5.0};
  double origin_return_velocity_ramp_rate_rad_s2_{30.0};
  double origin_return_slow_zone_width_mm_{0.0};
  double origin_return_slow_velocity_rad_s_{5.0};
  double origin_return_position_stable_time_sec_{0.1};
  double origin_return_position_tolerance_mm_{3.0};
  std::string origin_return_detection_method_{"position"};
  double origin_return_current_threshold_a_{7.0};
  double origin_return_current_stable_time_sec_{0.1};
  double current_feedback_timeout_sec_{3.0};
  double origin_reverse_motion_threshold_mm_{0.1};
  double origin_approach_timeout_sec_{15.0};
  double origin_return_timeout_sec_{15.0};
  double origin_reset_timeout_sec_{0.5};
  double origin_reset_retry_interval_sec_{0.1};
  double active_shoot_current_a_{0.0};
  double target_distance_m_{3.0};
  double target_distance_min_m_{1.0};
  double target_distance_max_m_{8.0};
  double target_distance_step_m_{0.05};
  double distance_model_correction_step_m_{0.01};
  double distance_model_correction_m_{0.0};
  double model_current_a_{0.0};
  double manual_current_offset_a_{0.0};
  double distance_model_outlier_threshold_m_{0.30};
  int distance_model_min_samples_per_current_{3};
  bool distance_model_half_amp_filter_enabled_{false};
  double active_target_distance_m_{3.0};
  bool distance_model_available_{false};
  bool distance_current_mode_{false};
  bool shoot_current_setpoint_valid_{false};
  shoot_belt::DistanceCurrentModel distance_model_;
  double manual_fixed_bucket_current_a_{1.0};
  double manual_bucket_1_current_a_{1.5};
  double manual_bucket_2_current_a_{0.5};
  double manual_bucket_3_current_a_{1.0};
  double manual_move_current_a_{1.0};
  double manual_current_step_a_{1.0};
  double manual_min_current_a_{0.1};
  double manual_max_current_a_{10.0};

  std::string command_topic_;
  std::string feedback_position_topic_;
  std::string feedback_velocity_topic_;
  std::string feedback_current_topic_;
  std::string feedback_mode_topic_;
  std::string feedback_fault_topic_;
  std::string stop_topic_;
  std::string emergency_stop_topic_;
  std::string action_name_;
  std::string timing_event_topic_;
  std::string action_current_setpoint_topic_;
  std::string manual_current_service_name_;
  std::string target_distance_service_name_;
  std::string target_distance_state_topic_;
  std::string distance_model_correction_service_name_;
  std::string distance_model_correction_state_topic_;
  std::string distance_model_summary_csv_;
  std::string distance_model_experiment_date_;
  std::string distance_model_interpolation_method_;
  std::string reset_origin_service_name_;
  std::string manual_current_state_topic_;
  std::string manual_current_offset_topic_;
  std::string operation_state_topic_;
  std::chrono::milliseconds control_period_{10};

  rclcpp::CallbackGroup::SharedPtr feedback_callback_group_;
  rclcpp::CallbackGroup::SharedPtr safety_callback_group_;
  rclcpp::CallbackGroup::SharedPtr origin_reset_callback_group_;
  rclcpp::Publisher<shoot_belt::msg::ShootBeltCommand>::SharedPtr command_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr timing_event_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr action_current_setpoint_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr manual_current_state_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr manual_current_offset_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr target_distance_state_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr
    distance_model_correction_state_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr operation_state_pub_;
  rclcpp::TimerBase::SharedPtr operation_state_timer_;
  rclcpp::TimerBase::SharedPtr startup_initialization_timer_;
  rclcpp::Service<shoot_belt::srv::ManualCurrent>::SharedPtr manual_current_service_;
  rclcpp::Service<shoot_belt::srv::TargetDistance>::SharedPtr target_distance_service_;
  rclcpp::Service<shoot_belt::srv::DistanceModelCorrection>::SharedPtr
    distance_model_correction_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_origin_service_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr position_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr velocity_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr current_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr mode_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr fault_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr stop_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr emergency_stop_sub_;
  rclcpp_action::Server<Action>::SharedPtr action_server_;

  std::mutex manual_current_mutex_;
  std::mutex goal_mutex_;
  OperationState operation_state_{OperationState::RESET_REQUIRED};
  std::mutex worker_mutex_;
  std::thread worker_thread_;
  std::thread startup_initialization_thread_;
  rclcpp::PreShutdownCallbackHandle shutdown_callback_handle_;
  std::atomic<bool> initialization_complete_{false};
  std::atomic<bool> origin_initialization_active_{false};
  std::atomic<bool> startup_abort_requested_{false};
  std::atomic<bool> active_{false};
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> cancel_requested_{false};
  std::atomic<bool> shutdown_requested_{false};
  std::atomic<bool> feedback_fault_{false};
  std::atomic<bool> emergency_stop_active_{false};
  std::atomic<bool> emergency_stop_event_{false};

  std::mutex feedback_mutex_;
  std::mutex command_publish_mutex_;
  FeedbackSnapshot feedback_;
  std::deque<std::pair<TimePoint, double>> current_feedback_samples_;
  std::mutex fault_mutex_;
  std::string feedback_fault_text_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ShootBeltController>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  executor.remove_node(node);
  rclcpp::shutdown();
  return 0;
}
