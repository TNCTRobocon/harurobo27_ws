#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

class DiceRollerTestServiceReceiver final : public rclcpp::Node
{
public:
  using Trigger = std_srvs::srv::Trigger;

  DiceRollerTestServiceReceiver()
  : Node("dice_roller_test_service_receiver")
  {
    start_service_name_ = declare_parameter<std::string>(
      "start_service_name", "/dice_roller/start");
    end_service_name_ = declare_parameter<std::string>(
      "end_service_name", "/dice_roller/end");

    start_service_ = create_service<Trigger>(
      start_service_name_,
      std::bind(
        &DiceRollerTestServiceReceiver::on_start, this,
        std::placeholders::_1, std::placeholders::_2));
    end_service_ = create_service<Trigger>(
      end_service_name_,
      std::bind(
        &DiceRollerTestServiceReceiver::on_end, this,
        std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(
      get_logger(),
      "Test service receiver ready: start=%s end=%s",
      start_service_name_.c_str(), end_service_name_.c_str());
  }

private:
  void on_start(
    const std::shared_ptr<Trigger::Request>,
    std::shared_ptr<Trigger::Response> response)
  {
    if (!response) {
      return;
    }

    // Idempotent for safe testing: repeated START requests keep the state RUNNING.
    running_ = true;
    response->success = true;
    response->message = "Test mechanism state: RUNNING";
    RCLCPP_INFO(get_logger(), "START service received -> RUNNING");
  }

  void on_end(
    const std::shared_ptr<Trigger::Request>,
    std::shared_ptr<Trigger::Response> response)
  {
    if (!response) {
      return;
    }

    // Idempotent for safe cleanup: END always leaves the test state STOPPED.
    running_ = false;
    response->success = true;
    response->message = "Test mechanism state: STOPPED";
    RCLCPP_INFO(get_logger(), "END service received -> STOPPED");
  }

  std::string start_service_name_;
  std::string end_service_name_;
  bool running_{false};

  rclcpp::Service<Trigger>::SharedPtr start_service_;
  rclcpp::Service<Trigger>::SharedPtr end_service_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DiceRollerTestServiceReceiver>());
  rclcpp::shutdown();
  return 0;
}
