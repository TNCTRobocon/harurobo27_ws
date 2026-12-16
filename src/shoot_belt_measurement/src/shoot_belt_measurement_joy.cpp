#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;

class ShootBeltMeasurementJoy final : public rclcpp::Node
{
public:
  ShootBeltMeasurementJoy()
  : Node("shoot_belt_measurement_joy")
  {
    joy_topic_ = declare_parameter<std::string>("joy_topic", "/joy");
    start_service_name_ = declare_parameter<std::string>(
      "start_service_name", "/shoot_belt_measurement/start");
    joy_button_index_ = declare_parameter<int>("joy_button_index", 1);
    service_wait_timeout_sec_ =
      declare_parameter<double>("service_wait_timeout_sec", 2.0);

    if (joy_topic_.empty() || start_service_name_.empty() ||
      joy_button_index_ < 0 || !std::isfinite(service_wait_timeout_sec_) ||
      service_wait_timeout_sec_ <= 0.0)
    {
      throw std::invalid_argument("Invalid Joy-trigger parameters");
    }

    start_client_ =
      create_client<std_srvs::srv::Trigger>(start_service_name_);

    joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
      joy_topic_, rclcpp::QoS(10),
      std::bind(&ShootBeltMeasurementJoy::onJoy, this, std::placeholders::_1));

    service_wait_timer_ = create_wall_timer(
      50ms, std::bind(&ShootBeltMeasurementJoy::trySendStartRequest, this));
    service_wait_timer_->cancel();

    RCLCPP_INFO(
      get_logger(),
      "Measurement trigger ready: %s button[%d] rising edge -> %s",
      joy_topic_.c_str(), joy_button_index_, start_service_name_.c_str());
  }

private:
  void onJoy(const sensor_msgs::msg::Joy::SharedPtr message)
  {
    const auto index = static_cast<std::size_t>(joy_button_index_);
    if (message->buttons.size() <= index) {
      if (!warned_button_missing_) {
        RCLCPP_WARN(
          get_logger(),
          "Joy message has %zu buttons; button[%d] is unavailable",
          message->buttons.size(), joy_button_index_);
        warned_button_missing_ = true;
      }
      return;
    }

    const bool pressed = message->buttons[index] != 0;
    std::lock_guard<std::mutex> lock(mutex_);

    // The first Joy message only initializes the edge detector. Holding the
    // button while this node starts must not trigger an unintended measurement.
    if (!have_previous_button_state_) {
      previous_button_pressed_ = pressed;
      have_previous_button_state_ = true;
      return;
    }

    const bool rising_edge = pressed && !previous_button_pressed_;
    previous_button_pressed_ = pressed;
    if (!rising_edge) {
      return;
    }

    if (request_in_flight_ || request_waiting_for_service_) {
      RCLCPP_WARN(
        get_logger(),
        "Ignoring button[%d] press: a measurement start request is already pending",
        joy_button_index_);
      return;
    }

    request_waiting_for_service_ = true;
    service_wait_deadline_ = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(service_wait_timeout_sec_));
    service_wait_timer_->reset();

    RCLCPP_INFO(
      get_logger(), "Joy button[%d] pressed; waiting for %s",
      joy_button_index_, start_service_name_.c_str());
  }

  void trySendStartRequest()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!request_waiting_for_service_) {
        service_wait_timer_->cancel();
        return;
      }

      if (start_client_->service_is_ready()) {
        request_waiting_for_service_ = false;
        request_in_flight_ = true;
      } else if (std::chrono::steady_clock::now() >= service_wait_deadline_) {
        request_waiting_for_service_ = false;
        service_wait_timer_->cancel();
        RCLCPP_ERROR(
          get_logger(),
          "Could not call %s: service was not available within %.2f seconds",
          start_service_name_.c_str(), service_wait_timeout_sec_);
        return;
      } else {
        return;
      }
    }

    service_wait_timer_->cancel();
    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    try {
      start_client_->async_send_request(
        request,
        [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
          std::lock_guard<std::mutex> lock(mutex_);
          request_in_flight_ = false;
          try {
            const auto response = future.get();
            if (response->success) {
              RCLCPP_INFO(
                get_logger(), "Measurement start accepted: %s",
                response->message.c_str());
            } else {
              RCLCPP_WARN(
                get_logger(), "Measurement start rejected: %s",
                response->message.c_str());
            }
          } catch (const std::exception & exception) {
            RCLCPP_ERROR(
              get_logger(), "Measurement start service response failed: %s",
              exception.what());
          }
        });
    } catch (const std::exception & exception) {
      std::lock_guard<std::mutex> lock(mutex_);
      request_in_flight_ = false;
      RCLCPP_ERROR(
        get_logger(), "Failed to send measurement start request: %s",
        exception.what());
    }
  }

  std::string joy_topic_;
  std::string start_service_name_;
  int joy_button_index_{1};
  double service_wait_timeout_sec_{2.0};
  bool have_previous_button_state_{false};
  bool previous_button_pressed_{false};
  bool warned_button_missing_{false};
  bool request_waiting_for_service_{false};
  bool request_in_flight_{false};
  std::chrono::steady_clock::time_point service_wait_deadline_{};

  std::mutex mutex_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr start_client_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::TimerBase::SharedPtr service_wait_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ShootBeltMeasurementJoy>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
