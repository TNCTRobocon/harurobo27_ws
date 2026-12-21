#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <fcntl.h>
#include <functional>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <memory>
#include <mutex>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <termios.h>
#include <unordered_map>
#include <unistd.h>
#include <utility>
#include <vector>

#include "can_socketcan_common/can_receiver.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sequence_interfaces/action/sequence.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

class ShootBeltMeasurement final : public rclcpp::Node
{
public:
  using Action = sequence_interfaces::action::Sequence;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Action>;
  using SteadyClock = std::chrono::steady_clock;
  using SteadyTime = SteadyClock::time_point;
  using SystemClock = std::chrono::system_clock;

  ShootBeltMeasurement()
  : Node("shoot_belt_measurement")
  {
    action_name_ = declare_parameter<std::string>("action_name", "/shoot_belt/execute");
    timing_event_topic_ = declare_parameter<std::string>(
      "timing_event_topic", "/shoot_belt/timing_event");
    action_current_setpoint_topic_ = declare_parameter<std::string>(
      "action_current_setpoint_topic", "/shoot_belt/action_current_setpoint");
    can_interface_ = declare_parameter<std::string>("can_interface", "can0");
    can_error_log_path_ = declare_parameter<std::string>(
      "can_error_log_path", "/tmp/shoot_belt_measurement_can_rx_error.log");
    can_error_log_interval_sec_ =
      declare_parameter<double>("can_error_log_interval_sec", 1.0);
    start_service_name_ = declare_parameter<std::string>(
      "start_service_name", "/shoot_belt_measurement/start");
    output_directory_ = declare_parameter<std::string>(
      "output_directory", "~/.ros/shoot_belt_measurement");
    measurement_position_mm_ =
      declare_parameter<double>("measurement_position_mm", 300.0);
    temperature_feedback_max_age_sec_ = declare_parameter<double>(
      "temperature_feedback_max_age_sec", 1.0);

    action_server_wait_timeout_sec_ =
      declare_parameter<double>("action_server_wait_timeout_sec", 10.0);
    initial_feedback_max_age_sec_ =
      declare_parameter<double>("initial_feedback_max_age_sec", 0.2);
    current_zero_epsilon_a_ =
      declare_parameter<double>("current_zero_epsilon_a", 0.001);
    position_change_threshold_mm_ =
      declare_parameter<double>("position_change_threshold_mm", 1.0);
    position_change_confirmation_samples_ =
      declare_parameter<int>("position_change_confirmation_samples", 3);

    validateParameters();

    can_receiver_ = std::make_unique<can_socketcan_common::CanReceiver>(
      can_interface_, can_error_log_path_, can_error_log_interval_sec_);
    if (!can_receiver_->is_open()) {
      throw std::runtime_error(
        "Could not open SocketCAN receiver on interface " + can_interface_);
    }

    action_client_ = rclcpp_action::create_client<Action>(this, action_name_);

    start_service_ = create_service<std_srvs::srv::Trigger>(
      start_service_name_,
      std::bind(
        &ShootBeltMeasurement::onStartRequest, this,
        std::placeholders::_1, std::placeholders::_2));

    action_server_timer_ = create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&ShootBeltMeasurement::pollForActionServer, this));
    action_server_timer_->cancel();

    timing_event_sub_ = create_subscription<std_msgs::msg::String>(
      timing_event_topic_, rclcpp::QoS(100),
      std::bind(&ShootBeltMeasurement::onTimingEvent, this, std::placeholders::_1));
    action_current_setpoint_sub_ = create_subscription<std_msgs::msg::String>(
      action_current_setpoint_topic_, rclcpp::QoS(10),
      std::bind(
        &ShootBeltMeasurement::onActionCurrentSetpoint, this, std::placeholders::_1));
    result_finalize_timer_ = create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&ShootBeltMeasurement::finalizePendingResult, this));
    result_finalize_timer_->cancel();

    can_receiver_running_.store(true);
    can_receiver_thread_ = std::thread(
      &ShootBeltMeasurement::canReceiveLoop, this);

    RCLCPP_INFO(
      get_logger(),
      "Measurement node ready. Call %s to send one /shoot_belt/execute Goal and record it.",
      start_service_name_.c_str());
    RCLCPP_INFO(
      get_logger(),
      "Watching SocketCAN interface=%s (command-current ID 0x100, "
      "feedback-current ID 0x231, position ID 0x220, velocity ID 0x210, "
      "temperature ID 0x232)",
      can_interface_.c_str());
  }

  ~ShootBeltMeasurement() override
  {
    node_shutting_down_.store(true);
    can_receiver_running_.store(false);
    if (can_receiver_thread_.joinable()) {
      can_receiver_thread_.join();
    }
    if (distance_input_thread_.joinable()) {
      distance_input_thread_.join();
    }
  }

private:
  struct TimedValue
  {
    bool valid{false};
    float value{0.0F};
    SteadyTime time{};
  };

  struct TimingEvent
  {
    std::string goal_uuid;
    std::string event_name;
    int64_t steady_time_ns{0};
  };

  struct SeriesRow
  {
    double elapsed_since_action_ms{0.0};
    std::string updated_signal;
    bool have_position{false};
    double position_elapsed_ms{0.0};
    double position_mm{0.0};
    double position_age_ms{0.0};
    bool have_velocity{false};
    double velocity_elapsed_ms{0.0};
    double velocity_rad_s{0.0};
    double velocity_age_ms{0.0};
    bool have_current_feedback{false};
    double current_feedback_elapsed_ms{0.0};
    double current_feedback_a{0.0};
    double current_feedback_age_ms{0.0};
  };

  struct MeasurementSnapshot
  {
    bool have_current_can{false};
    bool have_command_current{false};
    bool have_position_change{false};
    bool have_position_confirmation{false};
    bool goal_accepted{false};
    bool have_position_at_action_start{false};
    bool have_velocity_at_action_start{false};
    bool have_position_at_current_can{false};
    bool have_temperature_at_action_start{false};

    SystemClock::time_point action_start_system{};
    SteadyTime service_request_time{};
    bool have_service_request_time{false};
    std::string goal_uuid;
    std::vector<TimingEvent> timing_events;
    SteadyTime action_start{};
    SteadyTime current_can_time{};
    SteadyTime position_change_first_time{};
    SteadyTime position_change_confirmation_time{};

    double position_at_action_start_mm{0.0};
    double velocity_at_action_start_rad_s{0.0};
    double position_at_current_can_mm{0.0};
    double initial_current_a{0.0};
    double command_current_a{0.0};
    double temperature_at_action_start_c{0.0};
    double measurement_position_mm{0.0};
    bool have_angular_velocity_at_position{false};
    double angular_velocity_at_position_rad_s{0.0};
    double action_to_current_can_socketcan_receive_ms{0.0};
    double max_abs_velocity_rad_s{0.0};
    double max_abs_position_delta_from_action_start_mm{0.0};

    int last_action_phase{-1};
    double last_action_progress{0.0};
    std::string action_result_code{"UNKNOWN"};
    std::string action_result_reason;
    std::vector<SeriesRow> rows;
  };

  static float decodeFloat32LE(const std::array<uint8_t, 8> & data)
  {
    const uint32_t bits =
      static_cast<uint32_t>(data[0]) |
      (static_cast<uint32_t>(data[1]) << 8U) |
      (static_cast<uint32_t>(data[2]) << 16U) |
      (static_cast<uint32_t>(data[3]) << 24U);
    float value = 0.0F;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
  }

  static double elapsedMilliseconds(const SteadyTime & start, const SteadyTime & end)
  {
    return std::chrono::duration<double, std::milli>(end - start).count();
  }

  static int64_t steadyTimeNanoseconds(const SteadyTime & time)
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      time.time_since_epoch()).count();
  }

  void recordTimingEventLocked(
    const std::string & goal_uuid,
    const std::string & event_name,
    const SteadyTime & event_time)
  {
    timing_events_.push_back(
      TimingEvent{goal_uuid, event_name, steadyTimeNanoseconds(event_time)});
  }

  void applyCommandCurrentForGoalLocked(const std::string & goal_uuid)
  {
    const auto it = action_current_setpoints_.find(goal_uuid);
    if (it == action_current_setpoints_.end()) {
      return;
    }
    have_command_current_ = true;
    command_current_a_ = it->second;
  }

  void onActionCurrentSetpoint(const std_msgs::msg::String::SharedPtr message)
  {
    const auto separator = message->data.find('|');
    if (separator == std::string::npos || separator == 0U ||
      separator + 1U >= message->data.size())
    {
      RCLCPP_WARN(get_logger(), "Ignoring malformed Action current-setpoint message");
      return;
    }

    const std::string goal_uuid = message->data.substr(0, separator);
    const std::string value_text = message->data.substr(separator + 1U);
    double current_setpoint_a = 0.0;
    try {
      std::size_t parsed_characters = 0U;
      current_setpoint_a = std::stod(value_text, &parsed_characters);
      if (parsed_characters != value_text.size() ||
        !std::isfinite(current_setpoint_a) || current_setpoint_a < 0.0)
      {
        throw std::invalid_argument("invalid current setpoint");
      }
    } catch (const std::exception &) {
      RCLCPP_WARN(get_logger(), "Ignoring Action current-setpoint message with invalid value");
      return;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!timing_capture_active_) {
      return;
    }
    action_current_setpoints_[goal_uuid] = current_setpoint_a;
    if (goal_uuid == measurement_goal_uuid_) {
      applyCommandCurrentForGoalLocked(goal_uuid);
      RCLCPP_INFO(
        get_logger(), "Action command-current setpoint captured: %.4f A",
        command_current_a_);
    }
  }

  void updatePublishBasedPositionChangeLocked(const TimedValue & sample)
  {
    if (!have_current_publish_position_ ||
      have_publish_position_change_confirmation_ ||
      sample.time <= current_publish_time_ ||
      sample.time <= publish_position_last_processed_time_)
    {
      return;
    }

    publish_position_last_processed_time_ = sample.time;
    const double displacement_mm = std::abs(
      static_cast<double>(sample.value) - current_publish_position_mm_);

    if (displacement_mm >= position_change_threshold_mm_) {
      if (publish_position_change_consecutive_samples_ == 0) {
        publish_position_change_candidate_time_ = sample.time;
      }
      ++publish_position_change_consecutive_samples_;

      if (publish_position_change_consecutive_samples_ >=
        position_change_confirmation_samples_)
      {
        have_publish_position_change_confirmation_ = true;
        recordTimingEventLocked(
          measurement_goal_uuid_, "client_position_change_threshold_crossed",
          publish_position_change_candidate_time_);
        recordTimingEventLocked(
          measurement_goal_uuid_, "client_position_change_confirmed", sample.time);

        RCLCPP_INFO(
          get_logger(),
          "Position change from first non-zero current publish confirmed: "
          "delta=%.4f mm, first crossing=%.3f ms, confirmation=%.3f ms",
          displacement_mm,
          elapsedMilliseconds(current_publish_time_,
            publish_position_change_candidate_time_),
          elapsedMilliseconds(current_publish_time_, sample.time));
      }
    } else {
      // Require the configured number of consecutive samples. A transient
      // threshold crossing that falls back is not counted as a confirmed move.
      publish_position_change_consecutive_samples_ = 0;
    }
  }

  void initializePublishBasedPositionChangeLocked(const std::string & goal_uuid)
  {
    if (have_current_publish_position_ || publish_position_baseline_attempted_ ||
      goal_uuid.empty())
    {
      return;
    }

    const auto event = std::find_if(
      timing_events_.begin(), timing_events_.end(),
      [&goal_uuid](const TimingEvent & candidate) {
        return candidate.goal_uuid == goal_uuid &&
          candidate.event_name == "server_first_nonzero_current_published";
      });
    if (event == timing_events_.end()) {
      return;
    }

    publish_position_baseline_attempted_ = true;
    current_publish_time_ = SteadyTime(
      std::chrono::duration_cast<SteadyClock::duration>(
        std::chrono::nanoseconds(event->steady_time_ns)));

    const auto baseline = std::find_if(
      position_history_.rbegin(), position_history_.rend(),
      [this](const TimedValue & sample) {
        return sample.time <= current_publish_time_;
      });
    if (baseline == position_history_.rend()) {
      RCLCPP_WARN(
        get_logger(),
        "No position feedback sample at or before the first non-zero current publish; "
        "publish-to-position-change timing is unavailable");
      return;
    }

    const double baseline_age_sec = std::chrono::duration<double>(
      current_publish_time_ - baseline->time).count();
    if (baseline_age_sec < 0.0 ||
      baseline_age_sec > initial_feedback_max_age_sec_)
    {
      RCLCPP_WARN(
        get_logger(),
        "Position feedback at first non-zero current publish is stale (%.3f s); "
        "publish-to-position-change timing is unavailable",
        baseline_age_sec);
      return;
    }

    have_current_publish_position_ = true;
    current_publish_position_mm_ = static_cast<double>(baseline->value);
    publish_position_last_processed_time_ = current_publish_time_;

    // A timing event can arrive after later CAN position samples because the
    // timing topic and SocketCAN receiver are independent paths. Replay retained
    // samples after the exact publish timestamp so early movement is not missed.
    for (const auto & sample : position_history_) {
      updatePublishBasedPositionChangeLocked(sample);
    }

    RCLCPP_INFO(
      get_logger(),
      "Position baseline at first non-zero current publish: %.4f mm "
      "(sample age %.3f ms, threshold %.3f mm)",
      current_publish_position_mm_, baseline_age_sec * 1000.0,
      position_change_threshold_mm_);
  }

  void onTimingEvent(const std_msgs::msg::String::SharedPtr message)
  {
    const auto first_separator = message->data.find('|');
    if (first_separator == std::string::npos) {
      RCLCPP_WARN(get_logger(), "Ignoring malformed timing event message");
      return;
    }
    const auto second_separator = message->data.find('|', first_separator + 1U);
    if (second_separator == std::string::npos) {
      RCLCPP_WARN(get_logger(), "Ignoring malformed timing event message");
      return;
    }

    TimingEvent event;
    event.goal_uuid = message->data.substr(0, first_separator);
    event.event_name = message->data.substr(
      first_separator + 1U, second_separator - first_separator - 1U);
    try {
      event.steady_time_ns = std::stoll(message->data.substr(second_separator + 1U));
    } catch (const std::exception &) {
      RCLCPP_WARN(get_logger(), "Ignoring timing event with invalid monotonic timestamp");
      return;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);
    if (timing_capture_active_) {
      const bool is_first_nonzero_current_publish =
        event.event_name == "server_first_nonzero_current_published";
      const std::string event_goal_uuid = event.goal_uuid;
      timing_events_.push_back(std::move(event));
      if (is_first_nonzero_current_publish &&
        event_goal_uuid == measurement_goal_uuid_)
      {
        initializePublishBasedPositionChangeLocked(event_goal_uuid);
      }
    }
  }

  void finalizePendingResult()
  {
    result_finalize_timer_->cancel();
    std::string result_code;
    std::string reason;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      if (!pending_result_valid_) {
        return;
      }
      result_code = pending_result_code_;
      reason = pending_result_reason_;
      pending_result_valid_ = false;
    }
    finishMeasurement(result_code, reason);
  }

  static std::string csvEscape(const std::string & value)
  {
    std::string escaped = "\"";
    for (const char character : value) {
      if (character == '"') {
        escaped += "\"\"";
      } else {
        escaped += character;
      }
    }
    escaped += "\"";
    return escaped;
  }

  static std::string formatSystemTime(const SystemClock::time_point & point)
  {
    const auto time = SystemClock::to_time_t(point);
    const auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(
      point.time_since_epoch()).count() % 1000;
    std::tm local_time{};
    localtime_r(&time, &local_time);

    std::ostringstream stream;
    stream << std::put_time(&local_time, "%Y-%m-%d %H:%M:%S")
           << '.' << std::setfill('0') << std::setw(3) << milliseconds;
    return stream.str();
  }

  static void writeOptional(std::ostream & stream, bool valid, double value)
  {
    if (valid) {
      stream << value;
    }
  }

  void validateParameters() const
  {
    if (action_name_.empty() || can_interface_.empty() ||
      can_error_log_path_.empty() || start_service_name_.empty() ||
      output_directory_.empty())
    {
      throw std::invalid_argument("Action, CAN interface, service, and output paths must not be empty");
    }
    if (!std::isfinite(action_server_wait_timeout_sec_) ||
      action_server_wait_timeout_sec_ <= 0.0 ||
      !std::isfinite(initial_feedback_max_age_sec_) ||
      initial_feedback_max_age_sec_ <= 0.0 ||
      !std::isfinite(current_zero_epsilon_a_) || current_zero_epsilon_a_ < 0.0 ||
      !std::isfinite(position_change_threshold_mm_) ||
      position_change_threshold_mm_ <= 0.0 ||
      !std::isfinite(can_error_log_interval_sec_) ||
      can_error_log_interval_sec_ < 0.0 ||
      !std::isfinite(measurement_position_mm_) ||
      measurement_position_mm_ <= 0.0 ||
      !std::isfinite(temperature_feedback_max_age_sec_) ||
      temperature_feedback_max_age_sec_ <= 0.0 ||
      position_change_confirmation_samples_ < 1)
    {
      throw std::invalid_argument("One or more measurement parameters are invalid");
    }
  }

  void onStartRequest(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    const auto service_received_time = SteadyClock::now();
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      if (measurement_active_ || waiting_for_action_server_ ||
        awaiting_distance_input_)
      {
        response->success = false;
        response->message =
          "A measurement is active, waiting to start, or waiting for flight-distance input";
        return;
      }
      timing_events_.clear();
      action_current_setpoints_.clear();
      measurement_goal_uuid_.clear();
      have_command_current_ = false;
      command_current_a_ = 0.0;
      pending_result_valid_ = false;
      service_request_time_ = service_received_time;
      have_service_request_time_ = true;
      timing_capture_active_ = true;
      recordTimingEventLocked("", "client_service_received", service_received_time);
      waiting_for_action_server_ = true;
      action_server_deadline_ = SteadyClock::now() +
        std::chrono::duration_cast<SteadyClock::duration>(
        std::chrono::duration<double>(action_server_wait_timeout_sec_));
    }

    response->success = true;
    response->message =
      "Measurement request accepted. Waiting for the Action server and fresh position feedback.";
    action_server_timer_->reset();
    RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
  }

  void pollForActionServer()
  {
    bool waiting = false;
    bool timed_out = false;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      waiting = waiting_for_action_server_;
      timed_out = waiting && SteadyClock::now() >= action_server_deadline_;
    }
    if (!waiting) {
      action_server_timer_->cancel();
      return;
    }

    if (action_client_->action_server_is_ready()) {
      const auto now = SteadyClock::now();
      bool position_is_fresh = false;
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (latest_position_.valid) {
          const double age = std::chrono::duration<double>(
            now - latest_position_.time).count();
          position_is_fresh = age <= initial_feedback_max_age_sec_;
        }
      }

      if (position_is_fresh) {
        sendMeasurementGoal();
        return;
      }
    }

    if (timed_out) {
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        waiting_for_action_server_ = false;
        timing_capture_active_ = false;
      }
      action_server_timer_->cancel();
      RCLCPP_ERROR(
        get_logger(),
        "Measurement start timed out: Action server was unavailable or fresh position feedback "
        "was not received within %.3f s",
        action_server_wait_timeout_sec_);
    }
  }

  void sendMeasurementGoal()
  {
    Action::Goal goal;
    goal.operation = Action::Goal::OPERATION_FULL_CYCLE;

    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      if (!waiting_for_action_server_ || measurement_active_ ||
        !latest_position_.valid)
      {
        waiting_for_action_server_ = false;
        action_server_timer_->cancel();
        RCLCPP_ERROR(get_logger(), "Cannot start measurement: start state changed unexpectedly");
        return;
      }

      const auto now = SteadyClock::now();
      const double position_age = std::chrono::duration<double>(
        now - latest_position_.time).count();
      if (position_age > initial_feedback_max_age_sec_) {
        // Keep polling until a fresh sample arrives or the start timeout expires.
        return;
      }

      rows_.clear();
      action_start_ = SteadyTime{};
      series_recording_started_ = false;
      have_current_can_ = false;
      have_command_current_ = false;
      command_current_a_ = 0.0;
      have_temperature_at_action_start_ = false;
      temperature_at_action_start_c_ = 0.0;
      action_to_current_can_socketcan_receive_ms_ = 0.0;
      have_current_publish_position_ = false;
      publish_position_baseline_attempted_ = false;
      have_publish_position_change_confirmation_ = false;
      publish_position_change_consecutive_samples_ = 0;
      current_publish_time_ = SteadyTime{};
      publish_position_last_processed_time_ = SteadyTime{};
      publish_position_change_candidate_time_ = SteadyTime{};
      current_publish_position_mm_ = 0.0;
      have_position_change_ = false;
      have_position_confirmation_ = false;
      have_position_at_current_can_ = false;
      have_measurement_position_crossing_ = false;
      have_angular_velocity_at_position_ = false;
      angular_velocity_interpolation_failed_ = false;
      angular_velocity_at_position_rad_s_ = 0.0;
      measurement_crossing_time_ = SteadyTime{};
      measurement_previous_position_ = latest_position_;
      have_measurement_previous_position_ = latest_position_.valid;
      have_velocity_at_action_start_ = false;
      velocity_at_action_start_rad_s_ = 0.0;
      goal_accepted_ = false;
      consecutive_position_change_samples_ = 0;
      last_action_phase_ = -1;
      last_action_progress_ = 0.0;
      max_abs_velocity_rad_s_ = 0.0;
      max_abs_position_delta_from_action_start_mm_ = 0.0;
      action_result_code_ = "PENDING";
      action_result_reason_.clear();

      position_at_action_start_mm_ = latest_position_.value;
      have_position_at_action_start_ = true;
      measurement_active_ = true;
      waiting_for_action_server_ = false;
    }
    action_server_timer_->cancel();

    rclcpp_action::Client<Action>::SendGoalOptions options;
    options.goal_response_callback =
      [this](const GoalHandle::SharedPtr goal_handle)
      {
        if (!goal_handle) {
          {
            std::lock_guard<std::mutex> lock(data_mutex_);
            recordTimingEventLocked(
              "", "client_goal_rejected_response_received", SteadyClock::now());
          }
          RCLCPP_ERROR(get_logger(), "shoot_belt rejected the measurement Action Goal");
          finishMeasurement("REJECTED", "Action Goal was rejected by shoot_belt");
          return;
        }

        const auto response_time = SteadyClock::now();
        const auto goal_uuid = rclcpp_action::to_string(goal_handle->get_goal_id());
        {
          std::lock_guard<std::mutex> lock(data_mutex_);
          measurement_goal_uuid_ = goal_uuid;
          goal_accepted_ = true;
          applyCommandCurrentForGoalLocked(goal_uuid);
          initializePublishBasedPositionChangeLocked(goal_uuid);
          recordTimingEventLocked(
            goal_uuid, "client_goal_response_received", response_time);
        }
        RCLCPP_INFO(get_logger(), "shoot_belt accepted the measurement Action Goal");
      };

    options.feedback_callback =
      [this](
      GoalHandle::SharedPtr,
      const std::shared_ptr<const Action::Feedback> feedback)
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (!measurement_active_) {
          return;
        }
        last_action_phase_ = static_cast<int>(feedback->phase);
        last_action_progress_ = static_cast<double>(feedback->progress);
      };

    options.result_callback =
      [this](const GoalHandle::WrappedResult & result)
      {
        std::string result_code;
        std::string reason;
        switch (result.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            result_code = "SUCCEEDED";
            break;
          case rclcpp_action::ResultCode::CANCELED:
            result_code = "CANCELED";
            break;
          case rclcpp_action::ResultCode::ABORTED:
            result_code = "ABORTED";
            break;
          default:
            result_code = "UNKNOWN";
            break;
        }

        if (result.result) {
          reason = result.result->reason;
          if (!result.result->success && reason.empty()) {
            reason = "Action returned success=false";
          }
        } else {
          reason = "Action result message was empty";
        }
        const auto result_received_time = SteadyClock::now();
        const auto result_goal_uuid = rclcpp_action::to_string(result.goal_id);
        {
          std::lock_guard<std::mutex> lock(data_mutex_);
          if (!result_goal_uuid.empty()) {
            measurement_goal_uuid_ = result_goal_uuid;
            applyCommandCurrentForGoalLocked(result_goal_uuid);
          }
          recordTimingEventLocked(
            measurement_goal_uuid_, "client_action_result_received", result_received_time);
          pending_result_code_ = result_code;
          pending_result_reason_ = reason;
          pending_result_valid_ = true;
        }
        // Allow the reliable server-event topic to deliver its terminal marker
        // before the per-shot CSV snapshot is finalized.
        result_finalize_timer_->reset();
      };

    try {
      RCLCPP_INFO(
        get_logger(),
        "Sending /shoot_belt/execute Goal (operation=%u)",
        static_cast<unsigned>(goal.operation));
      {
        // Capture feedback baselines first. Timestamp the Action send only after
        // the initial time-series row has been prepared, immediately before the
        // async_send_goal() call below.
        std::lock_guard<std::mutex> lock(data_mutex_);
        position_at_action_start_mm_ = latest_position_.value;
        measurement_previous_position_ = latest_position_;
        have_measurement_previous_position_ = latest_position_.valid;
        have_velocity_at_action_start_ = latest_velocity_.valid;
        if (have_velocity_at_action_start_) {
          velocity_at_action_start_rad_s_ =
            static_cast<double>(latest_velocity_.value);
          max_abs_velocity_rad_s_ = std::abs(velocity_at_action_start_rad_s_);
        }
        const auto series_snapshot_time = SteadyClock::now();
        action_start_ = series_snapshot_time;
        appendSeriesRowLocked(series_snapshot_time, "action_start");
        action_start_ = SteadyClock::now();
        series_recording_started_ = true;
        action_start_system_ = SystemClock::now();

        // Latch the newest temperature feedback no later than the Action send
        // timestamp. A stale or unavailable sample is deliberately left blank.
        if (latest_temperature_.valid) {
          const double temperature_age_sec = std::chrono::duration<double>(
            action_start_ - latest_temperature_.time).count();
          if (temperature_age_sec >= 0.0 &&
            temperature_age_sec <= temperature_feedback_max_age_sec_)
          {
            have_temperature_at_action_start_ = true;
            temperature_at_action_start_c_ =
              static_cast<double>(latest_temperature_.value);
            RCLCPP_INFO(
              get_logger(), "Action-start temperature captured: %.2f C (feedback age %.3f s)",
              temperature_at_action_start_c_, temperature_age_sec);
          } else {
            RCLCPP_WARN(
              get_logger(),
              "Temperature feedback is stale at Action start (age %.3f s, maximum %.3f s); "
              "temperature will be blank in summary.csv",
              temperature_age_sec, temperature_feedback_max_age_sec_);
          }
        } else {
          RCLCPP_WARN(
            get_logger(),
            "No temperature feedback received before Action start; "
            "temperature will be blank in summary.csv");
        }
        recordTimingEventLocked("", "client_goal_send_api_called", action_start_);
      }
      (void)action_client_->async_send_goal(goal, options);
    } catch (const std::exception & exception) {
      finishMeasurement(
        "SEND_FAILED", std::string("Failed to send Action Goal: ") + exception.what());
    }
  }

  void canReceiveLoop()
  {
    while (can_receiver_running_.load()) {
      can_socketcan_common::ReceivedCanFrame frame;
      const auto status = can_receiver_->receive(frame, 100);
      if (status == can_socketcan_common::ReceiveStatus::Timeout) {
        continue;
      }
      if (status == can_socketcan_common::ReceiveStatus::Error) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }

      if (frame.extended || frame.remote_request) {
        continue;
      }

      if (frame.can_id != 0x100U && frame.can_id != 0x220U &&
        frame.can_id != 0x210U && frame.can_id != 0x231U &&
        frame.can_id != 0x232U)
      {
        continue;
      }
      if (frame.dlc != 4U) {
        RCLCPP_WARN(
          get_logger(), "Ignoring CAN ID 0x%03X with DLC=%u (expected 4)",
          frame.can_id, static_cast<unsigned>(frame.dlc));
        continue;
      }

      const float value = decodeFloat32LE(frame.data);
      if (!std::isfinite(value)) {
        RCLCPP_WARN(
          get_logger(), "Ignoring non-finite float32 value on CAN ID 0x%03X",
          frame.can_id);
        continue;
      }

      // Timestamp immediately after the SocketCAN receive call returns.
      // All feedback signals therefore use the same steady-clock domain.
      const auto receive_time = SteadyClock::now();
      if (frame.can_id == 0x100U) {
        onCurrentCan(value, receive_time);
      } else if (frame.can_id == 0x231U) {
        onCurrentFeedback(value, receive_time);
      } else if (frame.can_id == 0x220U) {
        onPosition(value, receive_time);
      } else if (frame.can_id == 0x210U) {
        onVelocity(value, receive_time);
      } else if (frame.can_id == 0x232U) {
        onTemperature(value, receive_time);
      }
    }
  }

  void onTemperature(float temperature_c, const SteadyTime & receive_time)
  {
    // Keep temperature feedback current even while no Action is being measured.
    std::lock_guard<std::mutex> lock(data_mutex_);
    latest_temperature_.valid = true;
    latest_temperature_.value = temperature_c;
    latest_temperature_.time = receive_time;
  }

  void onCurrentCan(float current_a, const SteadyTime & receive_time)
  {
    if (std::abs(static_cast<double>(current_a)) <= current_zero_epsilon_a_) {
      return;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!measurement_active_ || have_current_can_) {
      return;
    }

    have_current_can_ = true;
    recordTimingEventLocked(
      measurement_goal_uuid_, "client_first_nonzero_current_can_socketcan_received", receive_time);
    current_can_time_ = receive_time;
    current_can_a_ = static_cast<double>(current_a);
    action_to_current_can_socketcan_receive_ms_ =
      elapsedMilliseconds(action_start_, receive_time);

    // The same SocketCAN receive thread processes position and current frames.
    // Select the latest position sample observed no later than this current frame.
    const auto baseline = std::find_if(
      position_history_.rbegin(), position_history_.rend(),
      [&receive_time](const TimedValue & sample) {
        return sample.time <= receive_time;
      });
    if (baseline != position_history_.rend()) {
      const double baseline_age_sec = std::chrono::duration<double>(
        receive_time - baseline->time).count();
      if (baseline_age_sec <= initial_feedback_max_age_sec_) {
        have_position_at_current_can_ = true;
        position_at_current_can_mm_ = static_cast<double>(baseline->value);
      }
    }

    RCLCPP_INFO(
      get_logger(),
      "First non-zero current CAN received: %.4f A, action-to-SocketCAN-RX=%.3f ms",
      current_can_a_,
      action_to_current_can_socketcan_receive_ms_);
  }

  void onCurrentFeedback(float current_a, const SteadyTime & receive_time)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    latest_current_feedback_.valid = true;
    latest_current_feedback_.value = current_a;
    latest_current_feedback_.time = receive_time;

    // Keep the latest value while idle, but only add samples belonging to
    // the current Action to that Action's time series.
    if (!measurement_active_ || !series_recording_started_ ||
      receive_time < action_start_)
    {
      return;
    }

    appendSeriesRowLocked(receive_time, "current");
  }

  void onPosition(float position_mm, const SteadyTime & now)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    latest_position_.valid = true;
    latest_position_.value = position_mm;
    latest_position_.time = now;
    position_history_.push_back(latest_position_);
    while (position_history_.size() > 1000U) {
      position_history_.pop_front();
    }
    while (!position_history_.empty() &&
      std::chrono::duration<double>(now - position_history_.front().time).count() > 2.0)
    {
      position_history_.pop_front();
    }

    if (!measurement_active_) {
      return;
    }

    if (series_recording_started_) {
      appendSeriesRowLocked(now, "position");
    }
    updatePublishBasedPositionChangeLocked(latest_position_);
    const double action_displacement = std::abs(
      static_cast<double>(position_mm) - position_at_action_start_mm_);
    max_abs_position_delta_from_action_start_mm_ = std::max(
      max_abs_position_delta_from_action_start_mm_, action_displacement);

    // The configured measurement point is a travel distance from this Action's
    // start position, not an absolute encoder coordinate. shoot_belt retains its
    // origin between shots, so this remains repeatable across experiments.
    if (have_current_can_ && !have_measurement_position_crossing_ &&
      have_measurement_previous_position_ && now >= action_start_)
    {
      const double previous_travel_mm = std::abs(
        static_cast<double>(measurement_previous_position_.value) -
        position_at_action_start_mm_);
      const double current_travel_mm = std::abs(
        static_cast<double>(position_mm) - position_at_action_start_mm_);

      if (previous_travel_mm <= measurement_position_mm_ &&
        current_travel_mm >= measurement_position_mm_ &&
        current_travel_mm > previous_travel_mm)
      {
        const double travel_span_mm = current_travel_mm - previous_travel_mm;
        const double fraction =
          (measurement_position_mm_ - previous_travel_mm) / travel_span_mm;
        const double interval_sec = std::chrono::duration<double>(
          now - measurement_previous_position_.time).count();
        measurement_crossing_time_ = measurement_previous_position_.time +
          std::chrono::duration_cast<SteadyClock::duration>(
          std::chrono::duration<double>(interval_sec * fraction));
        have_measurement_position_crossing_ = true;

        if (measurement_crossing_time_ < current_can_time_) {
          angular_velocity_interpolation_failed_ = true;
          RCLCPP_WARN(
            get_logger(),
            "Measurement position %.3f mm was crossed before the first non-zero current command; "
            "angular velocity will not be recorded",
            measurement_position_mm_);
        } else {
          RCLCPP_INFO(
            get_logger(),
            "Measurement travel position %.3f mm crossed; interpolating angular velocity",
            measurement_position_mm_);
          tryCaptureAngularVelocityAtPositionLocked();
        }
      }
    }

    measurement_previous_position_.valid = true;
    measurement_previous_position_.value = position_mm;
    measurement_previous_position_.time = now;
    have_measurement_previous_position_ = true;

    if (!have_current_can_ || !have_position_at_current_can_ ||
      have_position_change_)
    {
      return;
    }

    const double current_can_displacement = std::abs(
      static_cast<double>(position_mm) - position_at_current_can_mm_);

    if (current_can_displacement >= position_change_threshold_mm_) {
      if (consecutive_position_change_samples_ == 0) {
        position_change_first_time_ = now;
      }
      ++consecutive_position_change_samples_;

      if (consecutive_position_change_samples_ >=
        position_change_confirmation_samples_)
      {
        have_position_change_ = true;
        have_position_confirmation_ = true;
        position_change_confirmation_time_ = now;
        RCLCPP_INFO(
          get_logger(),
          "Position change confirmed: delta=%.4f mm, first crossing after CAN=%.3f ms "
          "(confirmation=%.3f ms)",
          current_can_displacement,
          elapsedMilliseconds(current_can_time_, position_change_first_time_),
          elapsedMilliseconds(current_can_time_, position_change_confirmation_time_));
      }
    } else {
      consecutive_position_change_samples_ = 0;
    }
  }

  void tryCaptureAngularVelocityAtPositionLocked()
  {
    if (!have_measurement_position_crossing_ ||
      have_angular_velocity_at_position_ ||
      angular_velocity_interpolation_failed_)
    {
      return;
    }

    const auto upper = std::lower_bound(
      velocity_history_.begin(), velocity_history_.end(), measurement_crossing_time_,
      [](const TimedValue & sample, const SteadyTime & time) {
        return sample.time < time;
      });

    if (upper == velocity_history_.end()) {
      // Wait for the first velocity sample after the interpolated position crossing.
      return;
    }

    if (upper->time == measurement_crossing_time_) {
      have_angular_velocity_at_position_ = true;
      angular_velocity_at_position_rad_s_ = static_cast<double>(upper->value);
    } else {
      if (upper == velocity_history_.begin()) {
        return;
      }

      const auto lower = std::prev(upper);
      const double interval_sec = std::chrono::duration<double>(
        upper->time - lower->time).count();
      if (interval_sec <= 0.0) {
        angular_velocity_interpolation_failed_ = true;
        RCLCPP_WARN(
          get_logger(), "Cannot interpolate angular velocity: invalid sample timestamps");
        return;
      }

      // Reject interpolation across a long feedback gap instead of inventing a value.
      constexpr double kMaximumVelocityInterpolationGapSec = 0.05;
      if (interval_sec > kMaximumVelocityInterpolationGapSec) {
        angular_velocity_interpolation_failed_ = true;
        RCLCPP_WARN(
          get_logger(),
          "Cannot interpolate angular velocity at %.3f mm: velocity sample gap %.3f s "
          "exceeds %.3f s",
          measurement_position_mm_, interval_sec, kMaximumVelocityInterpolationGapSec);
        return;
      }

      const double elapsed_sec = std::chrono::duration<double>(
        measurement_crossing_time_ - lower->time).count();
      const double fraction = elapsed_sec / interval_sec;
      if (fraction < 0.0 || fraction > 1.0) {
        return;
      }

      angular_velocity_at_position_rad_s_ =
        static_cast<double>(lower->value) +
        (static_cast<double>(upper->value) - static_cast<double>(lower->value)) * fraction;
      have_angular_velocity_at_position_ = true;
    }

    RCLCPP_INFO(
      get_logger(),
      "Angular velocity at %.3f mm: %.6f rad/s",
      measurement_position_mm_, angular_velocity_at_position_rad_s_);
  }

  void onVelocity(float velocity_rad_s, const SteadyTime & now)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    latest_velocity_.valid = true;
    latest_velocity_.value = velocity_rad_s;
    latest_velocity_.time = now;

    velocity_history_.push_back(latest_velocity_);
    while (velocity_history_.size() > 2000U) {
      velocity_history_.pop_front();
    }
    while (!velocity_history_.empty() &&
      std::chrono::duration<double>(now - velocity_history_.front().time).count() > 2.0)
    {
      velocity_history_.pop_front();
    }

    if (!measurement_active_) {
      return;
    }

    max_abs_velocity_rad_s_ = std::max(
      max_abs_velocity_rad_s_, std::abs(static_cast<double>(velocity_rad_s)));
    if (series_recording_started_) {
      appendSeriesRowLocked(now, "velocity");
    }
    tryCaptureAngularVelocityAtPositionLocked();
  }

  void appendSeriesRowLocked(const SteadyTime & now, const std::string & source)
  {
    SeriesRow row;
    row.elapsed_since_action_ms = elapsedMilliseconds(action_start_, now);
    row.updated_signal = source;

    if (latest_position_.valid) {
      row.have_position = true;
      row.position_elapsed_ms = elapsedMilliseconds(action_start_, latest_position_.time);
      row.position_mm = static_cast<double>(latest_position_.value);
      row.position_age_ms = elapsedMilliseconds(latest_position_.time, now);
    }

    if (latest_velocity_.valid) {
      row.have_velocity = true;
      row.velocity_elapsed_ms = elapsedMilliseconds(action_start_, latest_velocity_.time);
      row.velocity_rad_s = static_cast<double>(latest_velocity_.value);
      row.velocity_age_ms = elapsedMilliseconds(latest_velocity_.time, now);
    }

    if (latest_current_feedback_.valid &&
      latest_current_feedback_.time >= action_start_ &&
      latest_current_feedback_.time <= now)
    {
      row.have_current_feedback = true;
      row.current_feedback_elapsed_ms = elapsedMilliseconds(
        action_start_, latest_current_feedback_.time);
      row.current_feedback_a =
        static_cast<double>(latest_current_feedback_.value);
      row.current_feedback_age_ms = elapsedMilliseconds(
        latest_current_feedback_.time, now);
    }

    rows_.push_back(std::move(row));
  }

  void finishMeasurement(const std::string & result_code, const std::string & reason)
  {
    MeasurementSnapshot snapshot;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      if (!measurement_active_) {
        return;
      }

      measurement_active_ = false;
      timing_capture_active_ = false;
      action_result_code_ = result_code;
      action_result_reason_ = reason;

      snapshot.have_current_can = have_current_can_;
      snapshot.have_command_current = have_command_current_;
      snapshot.have_position_change = have_position_change_;
      snapshot.have_position_confirmation = have_position_confirmation_;
      snapshot.goal_accepted = goal_accepted_;
      snapshot.have_position_at_action_start = have_position_at_action_start_;
      snapshot.have_velocity_at_action_start = have_velocity_at_action_start_;
      snapshot.have_position_at_current_can = have_position_at_current_can_;
      snapshot.have_temperature_at_action_start = have_temperature_at_action_start_;
      snapshot.action_start_system = action_start_system_;
      snapshot.service_request_time = service_request_time_;
      snapshot.have_service_request_time = have_service_request_time_;
      snapshot.goal_uuid = measurement_goal_uuid_;
      for (const auto & event : timing_events_) {
        if (event.goal_uuid.empty() || snapshot.goal_uuid.empty() ||
          event.goal_uuid == snapshot.goal_uuid)
        {
          snapshot.timing_events.push_back(event);
        }
      }
      snapshot.action_start = action_start_;
      snapshot.current_can_time = current_can_time_;
      snapshot.position_change_first_time = position_change_first_time_;
      snapshot.position_change_confirmation_time = position_change_confirmation_time_;
      snapshot.position_at_action_start_mm = position_at_action_start_mm_;
      snapshot.velocity_at_action_start_rad_s = velocity_at_action_start_rad_s_;
      snapshot.position_at_current_can_mm = position_at_current_can_mm_;
      snapshot.initial_current_a = current_can_a_;
      snapshot.command_current_a = command_current_a_;
      snapshot.temperature_at_action_start_c = temperature_at_action_start_c_;
      snapshot.measurement_position_mm = measurement_position_mm_;
      snapshot.have_angular_velocity_at_position = have_angular_velocity_at_position_;
      snapshot.angular_velocity_at_position_rad_s = angular_velocity_at_position_rad_s_;
      snapshot.action_to_current_can_socketcan_receive_ms =
        action_to_current_can_socketcan_receive_ms_;
      snapshot.max_abs_velocity_rad_s = max_abs_velocity_rad_s_;
      snapshot.max_abs_position_delta_from_action_start_mm =
        max_abs_position_delta_from_action_start_mm_;
      snapshot.last_action_phase = last_action_phase_;
      snapshot.last_action_progress = last_action_progress_;
      snapshot.action_result_code = action_result_code_;
      snapshot.action_result_reason = action_result_reason_;
      snapshot.rows = rows_;
    }

    writeMeasurementFiles(snapshot);

    // Prompt only when the Action was accepted and a non-zero current command
    // was observed. A rejected Goal must not be recorded as a shot.
    if (snapshot.goal_accepted && snapshot.have_current_can) {
      requestFlightDistanceInput(snapshot);
    }
  }

  std::filesystem::path expandOutputDirectory() const
  {
    if (!output_directory_.empty() && output_directory_[0] == '~') {
      const char * home = std::getenv("HOME");
      if (home != nullptr && (output_directory_.size() == 1U ||
        output_directory_[1] == '/'))
      {
        return std::filesystem::path(home) / output_directory_.substr(
          output_directory_.size() == 1U ? 1U : 2U);
      }
    }
    return std::filesystem::path(output_directory_);
  }

  bool readTerminalLine(std::string & line, const std::string & prompt)
  {
    // `ros2 launch` connects a launched node's stdin to an internal pipe and
    // does not forward keyboard input to that pipe. Prefer the controlling
    // terminal in that case, while retaining stdin for direct/piped execution.
    int input_fd = STDIN_FILENO;
    bool close_input_fd = false;
    if (::isatty(input_fd) == 0) {
      const int terminal_fd = ::open("/dev/tty", O_RDONLY | O_CLOEXEC);
      if (terminal_fd >= 0) {
        input_fd = terminal_fd;
        close_input_fd = true;
      }
    }

    struct ScopedFileDescriptor
    {
      int fd;
      ~ScopedFileDescriptor()
      {
        if (fd >= 0) {
          ::close(fd);
        }
      }
    } input_fd_guard{close_input_fd ? input_fd : -1};

    line.clear();

    // A TTY can retain a line typed before this experiment reached its input
    // prompt. Discard pending terminal input before displaying the prompt so
    // that only a fresh response can be assigned to this measurement.
    if (::isatty(input_fd) != 0) {
      int flush_result = 0;
      do {
        flush_result = ::tcflush(input_fd, TCIFLUSH);
      } while (flush_result < 0 && errno == EINTR);

      if (flush_result < 0) {
        RCLCPP_ERROR(
          get_logger(), "Flushing terminal input failed: %s", std::strerror(errno));
        return false;
      }
    }

    std::cout << prompt << std::flush;
    while (!node_shutting_down_.load()) {
      pollfd descriptor{};
      descriptor.fd = input_fd;
      descriptor.events = POLLIN;

      const int result = ::poll(&descriptor, 1, 200);
      if (result == 0) {
        continue;
      }
      if (result < 0) {
        if (errno == EINTR) {
          continue;
        }
        RCLCPP_ERROR(get_logger(), "Polling terminal input failed: %s", std::strerror(errno));
        return false;
      }

      if ((descriptor.revents & POLLIN) != 0) {
        // Read one character at a time so that remaining data in a piped
        // input stream is not consumed and discarded with the first line.
        char character = '\0';
        const ssize_t bytes_read = ::read(input_fd, &character, 1U);
        if (bytes_read == 1) {
          if (character == '\n' || character == '\r') {
            return true;
          }
          line.push_back(character);
          continue;
        }
        if (bytes_read == 0) {
          return !line.empty();
        }
        if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
          continue;
        }
        RCLCPP_ERROR(get_logger(), "Reading terminal input failed: %s", std::strerror(errno));
        return false;
      }

      if ((descriptor.revents & (POLLHUP | POLLERR | POLLNVAL)) != 0) {
        return !line.empty();
      }
    }
    return false;
  }

  static const TimingEvent * findTimingEvent(
    const std::vector<TimingEvent> & events, const std::string & event_name)
  {
    const auto it = std::find_if(
      events.begin(), events.end(), [&event_name](const TimingEvent & event) {
        return event.event_name == event_name;
      });
    return it == events.end() ? nullptr : &(*it);
  }

  static bool timingIntervalMilliseconds(
    const MeasurementSnapshot & snapshot,
    const std::string & start_event,
    const std::string & end_event,
    double & elapsed_ms)
  {
    const auto * start = findTimingEvent(snapshot.timing_events, start_event);
    const auto * end = findTimingEvent(snapshot.timing_events, end_event);
    if (start == nullptr || end == nullptr || end->steady_time_ns < start->steady_time_ns) {
      return false;
    }
    elapsed_ms = static_cast<double>(end->steady_time_ns - start->steady_time_ns) / 1.0e6;
    return true;
  }

  static void writeTimingInterval(
    std::ostream & output,
    const MeasurementSnapshot & snapshot,
    const std::string & start_event,
    const std::string & end_event)
  {
    double elapsed_ms = 0.0;
    if (timingIntervalMilliseconds(snapshot, start_event, end_event, elapsed_ms)) {
      output << elapsed_ms;
    }
  }

  bool appendExperimentSummary(
    const MeasurementSnapshot & snapshot, double distance_m)
  {
    const auto base_directory = expandOutputDirectory();
    std::filesystem::create_directories(base_directory);
    const auto summary_path = base_directory / "summary.csv";
    const std::string expected_header =
      "timestamp,initial_current_a,command_current_a,measurement_position_mm,"
      "angular_velocity_rad_s,distance_m,temperature_c";
    const std::string previous_header =
      "timestamp,initial_current_a,command_current_a,measurement_position_mm,"
      "angular_velocity_rad_s,distance_m";
    const std::string legacy_header =
      "timestamp,command_current_a,measurement_position_mm,angular_velocity_rad_s,distance_m";

    const bool write_header = !std::filesystem::exists(summary_path) ||
      std::filesystem::file_size(summary_path) == 0U;
    if (!write_header) {
      std::ifstream existing(summary_path);
      std::string actual_header;
      if (!existing.is_open() || !std::getline(existing, actual_header)) {
        throw std::runtime_error("Could not read existing summary CSV header");
      }
      if (actual_header == legacy_header || actual_header == previous_header) {
        const bool migrate_legacy_layout = actual_header == legacy_header;
        const auto temporary_path = std::filesystem::path(
          summary_path.string() + ".migrating");
        try {
          std::ifstream old_input(summary_path);
          std::ofstream migrated(temporary_path, std::ios::out | std::ios::trunc);
          std::string line;
          if (!old_input.is_open() || !migrated.is_open() ||
            !std::getline(old_input, line) || line != actual_header)
          {
            throw std::runtime_error("Could not reopen existing summary.csv for migration");
          }
          migrated << expected_header << '\n';
          while (std::getline(old_input, line)) {
            if (line.empty()) {
              migrated << '\n';
              continue;
            }
            if (migrate_legacy_layout) {
              const auto first_separator = line.find(',');
              const auto second_separator = first_separator == std::string::npos ?
                std::string::npos : line.find(',', first_separator + 1U);
              if (second_separator == std::string::npos) {
                throw std::runtime_error("Legacy summary.csv contains a malformed data row");
              }
              // The old command_current_a column stored the first non-zero CAN
              // command. Preserve it as initial_current_a and leave the newer
              // command_current_a and temperature_c fields empty.
              line.insert(second_separator, ",");
            }
            // Previous layouts did not contain temperature_c.
            line += ",";
            migrated << line << '\n';
          }
          migrated.flush();
          if (!old_input.eof() || !migrated.good()) {
            throw std::runtime_error("Failed while migrating existing summary.csv");
          }
          old_input.close();
          migrated.close();
          std::filesystem::rename(temporary_path, summary_path);
        } catch (...) {
          std::error_code remove_error;
          std::filesystem::remove(temporary_path, remove_error);
          throw;
        }
      } else if (actual_header != expected_header) {
        throw std::runtime_error(
          "Existing summary.csv has an unsupported header; refusing to append incompatible data");
      }
    }

    std::ofstream output(summary_path, std::ios::out | std::ios::app);
    if (!output.is_open()) {
      throw std::runtime_error("Could not open " + summary_path.string());
    }

    if (write_header) {
      output << expected_header << '\n';
    }

    output << csvEscape(formatSystemTime(snapshot.action_start_system)) << ','
           << std::fixed << std::setprecision(6);
    writeOptional(output, snapshot.have_current_can, snapshot.initial_current_a);
    output << ',';
    writeOptional(output, snapshot.have_command_current, snapshot.command_current_a);
    output << ',' << snapshot.measurement_position_mm << ',';
    if (snapshot.have_angular_velocity_at_position) {
      output << snapshot.angular_velocity_at_position_rad_s;
    }
    output << ',' << distance_m << ',';
    writeOptional(
      output, snapshot.have_temperature_at_action_start,
      snapshot.temperature_at_action_start_c);
    output << '\n';
    output.flush();
    if (!output.good()) {
      throw std::runtime_error("Failed while writing " + summary_path.string());
    }

    RCLCPP_INFO(
      get_logger(), "Experiment summary appended: %s", summary_path.string().c_str());
    return true;
  }

  void collectFlightDistance(const MeasurementSnapshot & snapshot)
  {
    std::cout << "\n========================================\n"
              << "       SHOOT BELT MEASUREMENT\n"
              << "========================================\n"
              << "日時             : "
              << formatSystemTime(snapshot.action_start_system) << '\n';
    if (snapshot.have_current_can) {
      std::cout << "初期電流         : " << snapshot.initial_current_a << " A\n";
    } else {
      std::cout << "初期電流         : 取得できませんでした\n";
    }
    if (snapshot.have_command_current) {
      std::cout << "指示電流         : " << snapshot.command_current_a << " A\n";
    } else {
      std::cout << "指示電流         : 取得できませんでした\n";
    }
    std::cout << "計測位置         : " << snapshot.measurement_position_mm << " mm\n";
    if (snapshot.have_temperature_at_action_start) {
      std::cout << "Action開始温度   : "
                << snapshot.temperature_at_action_start_c << " C\n";
    } else {
      std::cout << "Action開始温度   : 取得できませんでした\n";
    }

    if (snapshot.have_angular_velocity_at_position) {
      std::cout << "計測角速度       : "
                << snapshot.angular_velocity_at_position_rad_s << " rad/s\n";
    } else {
      std::cout << "計測角速度       : 計測できませんでした\n"
                << "警告             : 角速度欄はCSVで空欄になります\n";
    }

    double distance_m = 0.0;
    std::string line;
    bool saved = false;
    while (!node_shutting_down_.load()) {
      if (!readTerminalLine(line, "飛距離を入力してください [m]: ")) {
        RCLCPP_WARN(
          get_logger(),
          "Terminal input is unavailable or closed; flight distance was not saved");
        break;
      }

      std::istringstream parser(line);
      char trailing_character = '\0';
      if (!(parser >> distance_m) || !std::isfinite(distance_m) ||
        distance_m < 0.0 || (parser >> trailing_character))
      {
        std::cout << "0以上の数値を入力してください（例: 2.35）。\n";
        continue;
      }

      RCLCPP_INFO(
        get_logger(),
        "Flight distance accepted: %.6f m for experiment started at %s",
        distance_m, formatSystemTime(snapshot.action_start_system).c_str());

      try {
        saved = appendExperimentSummary(snapshot, distance_m);
      } catch (const std::exception & exception) {
        RCLCPP_ERROR(
          get_logger(), "Failed to append experiment summary: %s", exception.what());
        std::cout << "CSVへの保存に失敗しました。ログを確認してください。\n";
      }
      break;
    }

    if (saved) {
      std::cout << "実験結果をCSVに保存しました。\n";
    }

    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      awaiting_distance_input_ = false;
    }
  }

  void requestFlightDistanceInput(const MeasurementSnapshot & snapshot)
  {
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      awaiting_distance_input_ = true;
    }

    if (distance_input_thread_.joinable()) {
      distance_input_thread_.join();
    }

    try {
      distance_input_thread_ = std::thread(
        &ShootBeltMeasurement::collectFlightDistance, this, snapshot);
    } catch (const std::exception & exception) {
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        awaiting_distance_input_ = false;
      }
      RCLCPP_ERROR(
        get_logger(), "Could not start flight-distance input thread: %s", exception.what());
    }
  }

  void writeMeasurementFiles(const MeasurementSnapshot & snapshot)
  {
    try {
      const auto base_directory = expandOutputDirectory();
      std::filesystem::create_directories(base_directory);

      const auto start_time = SystemClock::to_time_t(snapshot.action_start_system);
      std::tm local_time{};
      localtime_r(&start_time, &local_time);
      const auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(
        snapshot.action_start_system.time_since_epoch()).count() % 1000;

      std::ostringstream session_name;
      session_name << std::put_time(&local_time, "%Y%m%d_%H%M%S")
                   << '_' << std::setfill('0') << std::setw(3) << milliseconds;
      auto session_directory = base_directory / session_name.str();
      for (unsigned suffix = 1U; std::filesystem::exists(session_directory); ++suffix) {
        session_directory = base_directory /
          (session_name.str() + "_" + std::to_string(suffix));
      }
      std::filesystem::create_directories(session_directory);

      const auto summary_path = session_directory / "summary.csv";
      std::ofstream summary(summary_path);
      if (!summary.is_open()) {
        throw std::runtime_error("Could not open " + summary_path.string());
      }

      const bool have_action_to_position = snapshot.have_position_change;
      const bool have_can_to_position =
        snapshot.have_current_can && snapshot.have_position_change;
      const bool have_can_to_confirmation =
        snapshot.have_current_can && snapshot.have_position_confirmation;

      summary << "action_start_local_time,goal_accepted,action_result_code,action_result_reason,"
              << "initial_position_mm,initial_velocity_rad_s,initial_current_a,command_current_a,"
              << "action_to_current_can_socketcan_receive_ms,"
              << "position_at_current_can_mm,position_change_threshold_mm,"
              << "action_to_position_change_ms,current_can_to_position_change_ms,"
              << "current_can_to_position_confirmation_ms,"
              << "current_publish_to_position_change_ms,"
              << "current_publish_to_position_confirmation_ms,max_abs_velocity_rad_s,"
              << "max_abs_position_delta_from_action_start_mm,last_action_phase,"
              << "last_action_progress,service_to_action_send_ms,"
              << "action_send_to_server_goal_received_ms,"
              << "server_goal_received_to_accept_decision_ms,"
              << "server_accept_decision_to_client_goal_response_ms,"
              << "server_accept_callback_to_worker_ready_ms,"
              << "worker_ready_to_execute_started_ms,"
              << "execute_started_to_initial_feedback_ready_ms,"
              << "initial_feedback_ready_to_current_mode_command_ms,"
              << "current_mode_command_to_mode_feedback_ms,"
              << "mode_feedback_to_first_nonzero_current_publish_ms,"
              << "action_send_to_first_nonzero_current_publish_ms,"
              << "first_nonzero_current_publish_to_socketcan_receive_ms,"
              << "action_send_to_client_result_received_ms,"
              << "server_result_to_client_result_received_ms\n";
      summary << csvEscape(formatSystemTime(snapshot.action_start_system)) << ','
              << (snapshot.goal_accepted ? "true" : "false") << ','
              << csvEscape(snapshot.action_result_code) << ','
              << csvEscape(snapshot.action_result_reason) << ',';
      writeOptional(summary, snapshot.have_position_at_action_start,
        snapshot.position_at_action_start_mm);
      summary << ',';
      writeOptional(summary, snapshot.have_velocity_at_action_start,
        snapshot.velocity_at_action_start_rad_s);
      summary << ',';
      writeOptional(summary, snapshot.have_current_can, snapshot.initial_current_a);
      summary << ',';
      writeOptional(summary, snapshot.have_command_current, snapshot.command_current_a);
      summary << ',';
      writeOptional(summary, snapshot.have_current_can,
        snapshot.action_to_current_can_socketcan_receive_ms);
      summary << ',';
      writeOptional(summary, snapshot.have_position_at_current_can,
        snapshot.position_at_current_can_mm);
      summary << ',' << position_change_threshold_mm_ << ',';
      writeOptional(summary, have_action_to_position,
        elapsedMilliseconds(snapshot.action_start, snapshot.position_change_first_time));
      summary << ',';
      writeOptional(summary, have_can_to_position,
        elapsedMilliseconds(snapshot.current_can_time, snapshot.position_change_first_time));
      summary << ',';
      writeOptional(summary, have_can_to_confirmation,
        elapsedMilliseconds(snapshot.current_can_time, snapshot.position_change_confirmation_time));
      summary << ',';
      writeTimingInterval(
        summary, snapshot, "server_first_nonzero_current_published",
        "client_position_change_threshold_crossed");
      summary << ',';
      writeTimingInterval(
        summary, snapshot, "server_first_nonzero_current_published",
        "client_position_change_confirmed");
      summary << ',' << snapshot.max_abs_velocity_rad_s << ','
              << snapshot.max_abs_position_delta_from_action_start_mm << ','
              << snapshot.last_action_phase << ','
              << snapshot.last_action_progress << ',';
      writeTimingInterval(summary, snapshot,
        "client_service_received", "client_goal_send_api_called");
      summary << ',';
      writeTimingInterval(summary, snapshot,
        "client_goal_send_api_called", "server_goal_callback_received");
      summary << ',';
      writeTimingInterval(summary, snapshot,
        "server_goal_callback_received", "server_goal_accept_decision");
      summary << ',';
      writeTimingInterval(summary, snapshot,
        "server_goal_accept_decision", "client_goal_response_received");
      summary << ',';
      writeTimingInterval(summary, snapshot,
        "server_goal_accepted_callback", "server_worker_ready_for_dispatch");
      summary << ',';
      writeTimingInterval(summary, snapshot,
        "server_worker_ready_for_dispatch", "server_execute_started");
      summary << ',';
      writeTimingInterval(summary, snapshot,
        "server_execute_started", "server_initial_feedback_ready");
      summary << ',';
      writeTimingInterval(summary, snapshot,
        "server_initial_feedback_ready", "server_current_mode_command_published");
      summary << ',';
      writeTimingInterval(summary, snapshot,
        "server_current_mode_command_published", "server_current_mode_feedback_confirmed");
      summary << ',';
      writeTimingInterval(summary, snapshot,
        "server_current_mode_feedback_confirmed", "server_first_nonzero_current_published");
      summary << ',';
      writeTimingInterval(summary, snapshot,
        "client_goal_send_api_called", "server_first_nonzero_current_published");
      summary << ',';
      writeTimingInterval(summary, snapshot,
        "server_first_nonzero_current_published",
        "client_first_nonzero_current_can_socketcan_received");
      summary << ',';
      writeTimingInterval(summary, snapshot,
        "client_goal_send_api_called", "client_action_result_received");
      summary << ',';
      writeTimingInterval(summary, snapshot,
        "server_result_transition_completed", "client_action_result_received");
      summary << '\n';
      summary.close();

      const auto events_path = session_directory / "events.csv";
      std::ofstream events_output(events_path);
      if (!events_output.is_open()) {
        throw std::runtime_error("Could not open " + events_path.string());
      }
      events_output << "event,goal_uuid,steady_clock_ns,"
                    << "elapsed_since_service_request_ms,elapsed_since_action_send_ms\n";
      auto sorted_events = snapshot.timing_events;
      std::sort(sorted_events.begin(), sorted_events.end(),
        [](const TimingEvent & lhs, const TimingEvent & rhs) {
          return lhs.steady_time_ns < rhs.steady_time_ns;
        });
      const auto service_start_ns = snapshot.have_service_request_time ?
        steadyTimeNanoseconds(snapshot.service_request_time) : 0;
      const auto action_start_ns = steadyTimeNanoseconds(snapshot.action_start);
      events_output << std::fixed << std::setprecision(6);
      for (const auto & event : sorted_events) {
        events_output << event.event_name << ',' << csvEscape(event.goal_uuid) << ','
                      << event.steady_time_ns << ',';
        if (snapshot.have_service_request_time && event.steady_time_ns >= service_start_ns) {
          events_output << static_cast<double>(event.steady_time_ns - service_start_ns) / 1.0e6;
        }
        events_output << ',';
        if (event.steady_time_ns >= action_start_ns) {
          events_output << static_cast<double>(event.steady_time_ns - action_start_ns) / 1.0e6;
        }
        events_output << '\n';
      }
      events_output.close();

      const auto series_path = session_directory / "timeseries.csv";
      std::ofstream series(series_path);
      if (!series.is_open()) {
        throw std::runtime_error("Could not open " + series_path.string());
      }

      series << "elapsed_since_action_start_ms,updated_signal,"
             << "position_sample_elapsed_ms,position_mm,position_age_ms,"
             << "velocity_sample_elapsed_ms,velocity_rad_s,velocity_age_ms,"
             << "current_feedback_sample_elapsed_ms,current_feedback_a,"
             << "current_feedback_age_ms\n";
      series << std::fixed << std::setprecision(6);
      for (const auto & row : snapshot.rows) {
        series << row.elapsed_since_action_ms << ','
               << row.updated_signal << ',';
        writeOptional(series, row.have_position, row.position_elapsed_ms);
        series << ',';
        writeOptional(series, row.have_position, row.position_mm);
        series << ',';
        writeOptional(series, row.have_position, row.position_age_ms);
        series << ',';
        writeOptional(series, row.have_velocity, row.velocity_elapsed_ms);
        series << ',';
        writeOptional(series, row.have_velocity, row.velocity_rad_s);
        series << ',';
        writeOptional(series, row.have_velocity, row.velocity_age_ms);
        series << ',';
        writeOptional(series, row.have_current_feedback,
          row.current_feedback_elapsed_ms);
        series << ',';
        writeOptional(series, row.have_current_feedback, row.current_feedback_a);
        series << ',';
        writeOptional(series, row.have_current_feedback, row.current_feedback_age_ms);
        series << '\n';
      }
      series.close();

      RCLCPP_INFO(
        get_logger(),
        "Measurement saved: %s (summary.csv, events.csv, timeseries.csv; %zu feedback rows)",
        session_directory.string().c_str(), snapshot.rows.size());
      if (snapshot.goal_accepted &&
        findTimingEvent(snapshot.timing_events, "server_goal_callback_received") == nullptr)
      {
        RCLCPP_WARN(
          get_logger(),
          "No Action Server timing events were received; rebuild and run the updated shoot_belt node");
      }
      if (!snapshot.have_current_can) {
        RCLCPP_WARN(get_logger(), "No non-zero current CAN frame was observed");
      }
      if (!snapshot.have_position_change) {
        RCLCPP_WARN(
          get_logger(),
          "Position-change threshold (%.3f mm) was not confirmed",
          position_change_threshold_mm_);
      }
      if (!snapshot.have_angular_velocity_at_position) {
        RCLCPP_WARN(
          get_logger(),
          "Angular velocity at the configured travel distance (%.3f mm) was not measured",
          measurement_position_mm_);
      }
    } catch (const std::exception & exception) {
      RCLCPP_ERROR(
        get_logger(), "Failed to save measurement data: %s", exception.what());
    }
  }

  std::string action_name_;
  std::string timing_event_topic_;
  std::string action_current_setpoint_topic_;
  std::string can_interface_;
  std::string can_error_log_path_;
  std::string start_service_name_;
  std::string output_directory_;
  double can_error_log_interval_sec_{1.0};

  double action_server_wait_timeout_sec_{10.0};
  double initial_feedback_max_age_sec_{0.2};
  double current_zero_epsilon_a_{0.001};
  double position_change_threshold_mm_{1.0};
  double measurement_position_mm_{300.0};
  double temperature_feedback_max_age_sec_{1.0};
  int position_change_confirmation_samples_{3};

  rclcpp_action::Client<Action>::SharedPtr action_client_;
  std::unique_ptr<can_socketcan_common::CanReceiver> can_receiver_;
  std::atomic<bool> can_receiver_running_{false};
  std::thread can_receiver_thread_;
  std::thread distance_input_thread_;
  std::atomic<bool> node_shutting_down_{false};
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_service_;
  rclcpp::TimerBase::SharedPtr action_server_timer_;
  rclcpp::TimerBase::SharedPtr result_finalize_timer_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr timing_event_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr action_current_setpoint_sub_;

  std::mutex data_mutex_;
  bool waiting_for_action_server_{false};
  bool measurement_active_{false};
  bool series_recording_started_{false};
  bool goal_accepted_{false};
  bool have_position_at_action_start_{false};
  bool have_velocity_at_action_start_{false};
  bool have_current_can_{false};
  bool have_position_at_current_can_{false};
  bool have_temperature_at_action_start_{false};
  bool have_position_change_{false};
  bool have_position_confirmation_{false};
  bool awaiting_distance_input_{false};
  bool timing_capture_active_{false};
  bool have_service_request_time_{false};
  bool pending_result_valid_{false};
  bool have_measurement_previous_position_{false};
  bool have_measurement_position_crossing_{false};
  bool have_angular_velocity_at_position_{false};
  bool angular_velocity_interpolation_failed_{false};
  bool have_current_publish_position_{false};
  bool publish_position_baseline_attempted_{false};
  bool have_publish_position_change_confirmation_{false};

  SteadyTime action_server_deadline_{};
  SteadyTime service_request_time_{};
  SteadyTime measurement_crossing_time_{};
  TimedValue measurement_previous_position_;
  SteadyTime action_start_{};
  SystemClock::time_point action_start_system_{};
  SteadyTime current_can_time_{};
  SteadyTime position_change_first_time_{};
  SteadyTime position_change_confirmation_time_{};
  SteadyTime current_publish_time_{};
  SteadyTime publish_position_last_processed_time_{};
  SteadyTime publish_position_change_candidate_time_{};

  TimedValue latest_position_;
  TimedValue latest_velocity_;
  TimedValue latest_current_feedback_;
  TimedValue latest_temperature_;
  std::deque<TimedValue> position_history_;
  std::deque<TimedValue> velocity_history_;
  double angular_velocity_at_position_rad_s_{0.0};
  double position_at_action_start_mm_{0.0};
  double velocity_at_action_start_rad_s_{0.0};
  double position_at_current_can_mm_{0.0};
  double current_can_a_{0.0};
  double temperature_at_action_start_c_{0.0};
  double current_publish_position_mm_{0.0};
  int publish_position_change_consecutive_samples_{0};
  bool have_command_current_{false};
  double command_current_a_{0.0};
  double action_to_current_can_socketcan_receive_ms_{0.0};
  int consecutive_position_change_samples_{0};
  double max_abs_velocity_rad_s_{0.0};
  double max_abs_position_delta_from_action_start_mm_{0.0};
  int last_action_phase_{-1};
  double last_action_progress_{0.0};
  std::string action_result_code_{"UNKNOWN"};
  std::string action_result_reason_;
  std::string measurement_goal_uuid_;
  std::unordered_map<std::string, double> action_current_setpoints_;
  std::string pending_result_code_;
  std::string pending_result_reason_;
  std::vector<TimingEvent> timing_events_;
  std::vector<SeriesRow> rows_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ShootBeltMeasurement>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
