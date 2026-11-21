#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <exception>
#include <functional>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <string>

#include "arms_grip/srv/set_target_position.hpp"
#include "can_msgs/msg/frame.hpp"
#include "rclcpp/rclcpp.hpp"

class ArmsGripNode final : public rclcpp::Node
{
public:
  using SetTargetPosition = arms_grip::srv::SetTargetPosition;

  ArmsGripNode()
  : Node("arms_grip_node")
  {
    declare_target_position_parameters();

    can_tx_pub_ = create_publisher<can_msgs::msg::Frame>(
      "/can_tx", rclcpp::QoS(10).reliable());

    set_target_position_service_ =
      create_service<SetTargetPosition>(
      "/arms_grip/set_target_position",
      std::bind(
        &ArmsGripNode::handle_set_target_position,
        this,
        std::placeholders::_1,
        std::placeholders::_2));

    RCLCPP_INFO(
      get_logger(),
      "arms_grip ready: /arms_grip/set_target_position -> /can_tx");
  }

private:
  static constexpr std::array<uint32_t, 3> kMotorCanIds{
    0x160U, 0x161U, 0x162U
  };

  void declare_target_position_parameters()
  {
    // NaN means the user has not configured this angle yet.
    // A request for an unconfigured position is rejected instead of
    // accidentally sending a placeholder angle such as 0 degrees.
    const double unset_value = std::numeric_limits<double>::quiet_NaN();

    for (std::size_t motor = 1; motor <= kMotorCanIds.size(); ++motor) {
      for (std::size_t position = 1; position <= 2; ++position) {
        const std::string parameter_name =
          "motor" + std::to_string(motor) +
          ".target_position" + std::to_string(position);
        declare_parameter<double>(parameter_name, unset_value);
      }
    }
  }

  void handle_set_target_position(
    const std::shared_ptr<SetTargetPosition::Request> request,
    std::shared_ptr<SetTargetPosition::Response> response)
  {
    if (!request || !response) {
      RCLCPP_ERROR(get_logger(), "Received an invalid service request/response");
      return;
    }

    if (request->motor_number < 1U ||
        request->motor_number > kMotorCanIds.size()) {
      response->success = false;
      response->message = "motor_number must be in the range 1..3";
      return;
    }

    if (request->target_position_number < 1U ||
        request->target_position_number > 2U) {
      response->success = false;
      response->message = "target_position_number must be in the range 1..2";
      return;
    }

    const std::string parameter_name =
      "motor" + std::to_string(request->motor_number) +
      ".target_position" + std::to_string(request->target_position_number);

    const double target_position_deg =
      get_parameter(parameter_name).as_double();

    if (!std::isfinite(target_position_deg) ||
        std::abs(target_position_deg) >
        static_cast<double>(std::numeric_limits<float>::max())) {
      response->success = false;
      response->message =
        "Target angle is not configured or is outside the float32 range: " +
        parameter_name;
      RCLCPP_WARN(
        get_logger(), "Rejected request: parameter '%s' is not a valid angle",
        parameter_name.c_str());
      return;
    }

    // Do not silently discard a command when the SocketCAN sender is absent.
    if (can_tx_pub_->get_subscription_count() == 0U) {
      response->success = false;
      response->message =
        "No subscriber is connected to /can_tx; start the CAN sender first";
      RCLCPP_WARN(
        get_logger(),
        "Rejected request: no subscriber is connected to /can_tx");
      return;
    }

    const std::size_t motor_index =
      static_cast<std::size_t>(request->motor_number - 1U);
    const uint32_t can_id = kMotorCanIds[motor_index];

    can_msgs::msg::Frame frame;
    frame.header.stamp = now();
    frame.id = can_id;
    frame.is_rtr = false;
    frame.is_extended = false;  // Standard 11-bit CAN identifier.
    frame.is_error = false;
    frame.dlc = 4U;
    frame.data.fill(0U);

    pack_float32_little_endian(
      static_cast<float>(target_position_deg), frame.data.data());

    // Exactly one CAN frame is published per service request.
    // There is no periodic retransmission or arrival-position check.
    can_tx_pub_->publish(frame);

    std::ostringstream message;
    message << std::fixed << std::setprecision(3)
            << "Published motor " << static_cast<unsigned int>(request->motor_number)
            << " target position "
            << static_cast<unsigned int>(request->target_position_number)
            << " (" << target_position_deg << " deg) to CAN ID 0x"
            << std::hex << std::uppercase << can_id
            << ". CAN-bus transmission and motor arrival are not confirmed.";

    response->success = true;
    response->message = message.str();

    RCLCPP_INFO(
      get_logger(),
      "Published one frame: motor=%u, position=%u, CAN ID=0x%03X, target=%.3f deg",
      static_cast<unsigned int>(request->motor_number),
      static_cast<unsigned int>(request->target_position_number),
      can_id,
      target_position_deg);
  }

  static void pack_float32_little_endian(
    const float value,
    uint8_t * data)
  {
    static_assert(sizeof(float) == sizeof(uint32_t), "float must be 32-bit");
    static_assert(std::numeric_limits<float>::is_iec559,
      "float must use IEEE 754 representation");

    uint32_t bits = 0U;
    std::memcpy(&bits, &value, sizeof(bits));

    data[0] = static_cast<uint8_t>((bits >> 0U) & 0xFFU);
    data[1] = static_cast<uint8_t>((bits >> 8U) & 0xFFU);
    data[2] = static_cast<uint8_t>((bits >> 16U) & 0xFFU);
    data[3] = static_cast<uint8_t>((bits >> 24U) & 0xFFU);
  }

  rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_tx_pub_;
  rclcpp::Service<SetTargetPosition>::SharedPtr set_target_position_service_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<ArmsGripNode>();
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("arms_grip"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
