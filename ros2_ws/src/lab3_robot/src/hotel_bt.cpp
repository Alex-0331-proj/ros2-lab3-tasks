#include <behaviortree_cpp/bt_factory.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>

struct Room {
  bool pillows = false;
  bool sheets = true;
  bool stained = true;
  bool summer = true;
  int cleaning_attempts = 0;
  int succeed_at = 2; // succeeds on the second attempt by default
};

// A non-blocking demonstration of a two-tick cleaning step.
// In a real robot, replace the work with an asynchronous ROS 2 Action client.
class CleanBed final : public BT::StatefulActionNode {
 public:
  CleanBed(const std::string & name, const BT::NodeConfig & config, Room & room)
      : BT::StatefulActionNode(name, config), room_(room) {}
  static BT::PortsList providedPorts() { return {}; }
  BT::NodeStatus onStart() override {
    RCLCPP_INFO(rclcpp::get_logger("hotel_bt"), "Start cleaning attempt");
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override {
    ++room_.cleaning_attempts;
    if (room_.cleaning_attempts >= room_.succeed_at) {
      room_.stained = false;
      RCLCPP_INFO(rclcpp::get_logger("hotel_bt"), "Stain removed after %d attempt(s)", room_.cleaning_attempts);
      return BT::NodeStatus::SUCCESS;
    }
    RCLCPP_WARN(rclcpp::get_logger("hotel_bt"), "Attempt %d did not remove stain", room_.cleaning_attempts);
    return BT::NodeStatus::FAILURE;
  }
  void onHalted() override {}
 private:
  Room & room_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  Room room;
  // Command: ros2 run lab3_robot hotel_bt 4 winter
  if (argc > 1) room.succeed_at = std::max(1, std::atoi(argv[1]));
  if (argc > 2) room.summer = std::string(argv[2]) != "winter";
  BT::BehaviorTreeFactory factory;
  auto success = [] { return BT::NodeStatus::SUCCESS; };
  auto failure = [] { return BT::NodeStatus::FAILURE; };
  factory.registerSimpleCondition("PillowsPresent", [&](BT::TreeNode &) { return room.pillows ? success() : failure(); });
  factory.registerSimpleCondition("SheetsPresent", [&](BT::TreeNode &) { return room.sheets ? success() : failure(); });
  factory.registerSimpleCondition("BedIsClean", [&](BT::TreeNode &) { return !room.stained ? success() : failure(); });
  factory.registerSimpleCondition("SummerSeason", [&](BT::TreeNode &) { return room.summer ? success() : failure(); });
  factory.registerSimpleAction("RestockPillows", [&](BT::TreeNode &) {
    room.pillows = true;
    RCLCPP_INFO(rclcpp::get_logger("hotel_bt"), "Pillows checked/replenished");
    return success();
  });
  factory.registerSimpleAction("RestockSheets", [&](BT::TreeNode &) {
    room.sheets = true;
    RCLCPP_INFO(rclcpp::get_logger("hotel_bt"), "Sheets checked/replenished");
    return success();
  });
  factory.registerBuilder<CleanBed>("CleanBed", [&](const std::string & name, const BT::NodeConfig & config) {
    return std::make_unique<CleanBed>(name, config, room);
  });
  factory.registerSimpleAction("ReplaceLinen", [&](BT::TreeNode &) {
    RCLCPP_INFO(rclcpp::get_logger("hotel_bt"), "Linen replaced");
    return success();
  });
  factory.registerSimpleAction("InstallLightDuvet", [&](BT::TreeNode &) {
    RCLCPP_INFO(rclcpp::get_logger("hotel_bt"), "Light duvet installed for summer");
    return success();
  });
  factory.registerSimpleAction("InstallWarmDuvet", [&](BT::TreeNode &) {
    RCLCPP_INFO(rclcpp::get_logger("hotel_bt"), "Warm duvet installed for winter");
    return success();
  });
  auto xml = ament_index_cpp::get_package_share_directory("lab3_robot") + "/trees/hotel_cleaning.xml";
  auto tree = factory.createTreeFromFile(xml);
  BT::NodeStatus result = BT::NodeStatus::RUNNING;
  for (int tick = 0; tick < 200 && rclcpp::ok() && result == BT::NodeStatus::RUNNING; ++tick) {
    result = tree.tickOnce();
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  RCLCPP_INFO(rclcpp::get_logger("hotel_bt"), "Mission: %s; clean_attempts=%d",
              result == BT::NodeStatus::SUCCESS ? "SUCCESS" : "FAILURE", room.cleaning_attempts);
  rclcpp::shutdown();
  return result == BT::NodeStatus::SUCCESS ? 0 : 1;
}
