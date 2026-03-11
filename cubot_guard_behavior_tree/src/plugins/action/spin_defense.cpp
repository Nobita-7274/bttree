/**
 * @file spin_defense.cpp
 * @brief 小陀螺防御状态动作节点实现
 * 
 * 实现细节：
 * - 使用 StatefulActionNode 实现持续执行
 * - onStart(): 初始化并开始发布模式指令
 * - onRunning(): 持续发布模式指令，始终返回 RUNNING
 * - onHalted(): 发布恢复正常模式指令，安全停止防御
 * 
 * 发布频率控制：
 * - 默认 10Hz，确保底盘电控能够及时收到模式指令
 * - 使用时间戳控制发布间隔，避免过度占用带宽
 */

#include "cubot_guard_behavior_tree/plugins/action/spin_defense.hpp"

namespace cubot_guard_behavior_tree
{

SpinDefense::SpinDefense(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config),
  target_mode_("spin_defense"),
  mode_cmd_topic_("/sentry/combat_mode"),
  publish_rate_(10.0),
  initialized_(false)
{
}

SpinDefense::~SpinDefense()
{
  // 确保恢复正常模式
  if (initialized_ && mode_cmd_pub_) {
    publishStopCommand();
  }
}

bool SpinDefense::initializePublisher()
{
  if (initialized_) {
    return true;
  }

  // 获取参数
  if (!getInput("target_mode", target_mode_)) {
    target_mode_ = "spin_defense";
  }

  if (!getInput("mode_cmd_topic", mode_cmd_topic_)) {
    mode_cmd_topic_ = "/sentry/combat_mode";
  }

  if (!getInput("publish_rate", publish_rate_)) {
    publish_rate_ = 10.0;
  }

  // 计算发布周期
  if (publish_rate_ > 0) {
    publish_period_ = std::chrono::microseconds(
      static_cast<int64_t>(1000000.0 / publish_rate_));
  } else {
    publish_period_ = std::chrono::microseconds(100000);  // 默认 10Hz
  }

  // 创建 ROS 2 节点
  if (!node_) {
    node_ = rclcpp::Node::make_shared("spin_defense_bt_node");
  }

  // 创建发布者
  mode_cmd_pub_ = node_->create_publisher<std_msgs::msg::String>(
    mode_cmd_topic_,
    rclcpp::QoS(10).reliable());

  RCLCPP_INFO(
    node_->get_logger(),
    "[SpinDefense] 已初始化: topic=%s, target_mode=%s, rate=%.1f Hz",
    mode_cmd_topic_.c_str(),
    target_mode_.c_str(),
    publish_rate_);

  initialized_ = true;
  return true;
}

void SpinDefense::publishSpinCommand()
{
  if (!mode_cmd_pub_) {
    return;
  }

  std_msgs::msg::String msg;
  msg.data = target_mode_;

  mode_cmd_pub_->publish(msg);
}

void SpinDefense::publishStopCommand()
{
  if (!mode_cmd_pub_) {
    return;
  }

  std_msgs::msg::String msg;
  msg.data = "normal";

  mode_cmd_pub_->publish(msg);

  RCLCPP_INFO(
    node_->get_logger(),
    "[SpinDefense] 已发送停止指令，恢复正常模式");
}

BT::NodeStatus SpinDefense::onStart()
{
  // 初始化发布者
  if (!initializePublisher()) {
    RCLCPP_ERROR(
      node_->get_logger(),
      "[SpinDefense] 初始化失败");
    return BT::NodeStatus::FAILURE;
  }

  // 记录开始时间
  last_publish_time_ = std::chrono::steady_clock::now();

  // 立即发布第一条模式指令
  publishSpinCommand();

  RCLCPP_INFO(
    node_->get_logger(),
    "[SpinDefense] 开始小陀螺防御模式");

  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus SpinDefense::onRunning()
{
  // 处理 ROS 2 回调
  if (node_) {
    rclcpp::spin_some(node_);
  }

  // 检查是否需要发布
  auto now = std::chrono::steady_clock::now();
  auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
    now - last_publish_time_);

  if (elapsed >= publish_period_) {
    publishSpinCommand();
    last_publish_time_ = now;
  }

  // 始终返回 RUNNING，保持行为树驻留在此节点
  // 直到被更高优先级的分支打断
  return BT::NodeStatus::RUNNING;
}

void SpinDefense::onHalted()
{
  // 发送恢复正常模式指令
  publishStopCommand();

  RCLCPP_WARN(
    node_->get_logger(),
    "[SpinDefense] 小陀螺防御被打断，已恢复正常模式");
}

}  // namespace cubot_guard_behavior_tree

// =============================================================================
// BT Plugin Registration (BT.CPP V4)
// =============================================================================
#include "behaviortree_cpp/bt_factory.h"

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<cubot_guard_behavior_tree::SpinDefense>("SpinDefense");
}
