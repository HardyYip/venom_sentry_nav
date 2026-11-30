// Gazebo bindings for a neutral cart. This process has no ROS or device outputs.
#include <behaviortree_cpp/bt_factory.h>
#include <iostream>
#include <optional>
#include <string>

int main(int argc, char** argv) try
{
  if (argc != 3) return 2;
  int phase, remaining, cart_ready;
  std::optional<std::string> goal;
  BT::BehaviorTreeFactory factory;
  using BT::InputPort;
  using BT::NodeStatus;
  const auto success = [](BT::TreeNode&) { return NodeStatus::SUCCESS; };

  factory.registerSimpleCondition("IsGameStatus", [&](BT::TreeNode& node) {
    const bool running = phase == node.getInput<int>("expected_game_progress").value()
      && remaining >= node.getInput<int>("min_remain_time").value()
      && remaining <= node.getInput<int>("max_remain_time").value();
    return running ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
  }, {InputPort<int>("expected_game_progress"), InputPort<int>("max_remain_time"),
      InputPort<int>("min_remain_time"), InputPort<std::string>("key_port")});

  // Only simulated cart readiness is available in this navigation fixture.
  factory.registerSimpleCondition("IsStatusOK", [&](BT::TreeNode&) {
    return cart_ready ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
  }, {InputPort<int>("ammo_min"), InputPort<int>("heat_max"), InputPort<int>("hp_min"),
      InputPort<std::string>("key_port")});
  factory.registerSimpleCondition("IsRfidDetected", [](BT::TreeNode&) {
    return NodeStatus::FAILURE; // The fixture has no supply-station detector.
  }, {InputPort<bool>("friendly_supply_zone_exchange"), InputPort<bool>("friendly_supply_zone_non_exchange"),
      InputPort<bool>("center_gain_point"), InputPort<bool>("friendly_fortress_gain_point"),
      InputPort<std::string>("key_port")});
  factory.registerSimpleAction("PublishSpinSpeed", success, {InputPort<double>("spin_speed"),
      InputPort<double>("duration"), InputPort<std::string>("topic_name")});
  factory.registerSimpleAction("PublishTwist", success, {InputPort<double>("v_x"), InputPort<double>("v_y"),
      InputPort<double>("v_yaw"), InputPort<double>("duration"), InputPort<std::string>("topic_name")});
  factory.registerSimpleCondition("PubNav2Goal", [&](BT::TreeNode& node) {
    goal = node.getInput<std::string>("goal").value();
    return NodeStatus::SUCCESS;
  }, {InputPort<std::string>("goal"), InputPort<std::string>("topic_name")});

  factory.registerBehaviorTreeFromFile(argv[1]);
  auto tree = factory.createTree(argv[2]);
  while (std::cin >> phase >> remaining >> cart_ready) {
    goal.reset();
    tree.tickExactlyOnce();
    std::cout << goal.value_or("wait") << std::endl;
  }
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << std::endl;
  return 1;
}
