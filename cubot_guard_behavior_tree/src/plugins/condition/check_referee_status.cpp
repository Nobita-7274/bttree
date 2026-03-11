/**
 * @file check_referee_status.cpp
 * @brief 裁判系统状态检测条件节点实现
 * 
 * 实现细节：
 * - 使用原子变量保证线程安全
 * - 包含订阅超时处理机制
 * - 首次未收到数据时返回 FAILURE（假设状态正常）
 */

#include "cubot_guard_behavior_tree/plugins/condition/check_referee_status.hpp"

#include <chrono>

namespace cubot_guard_behavior_tree
{

CheckRefereeStatus::CheckRefereeStatus(
  const std::string & name,
  const BT::NodeConfig & config)
: BT::ConditionNode(name, config),
  is_weakened_(false),
  status_received_(false),
  initialized_(false)
{
}

void CheckRefereeStatus::initializeSubscriber()
{
  if (initialized_) {
    return;
  }

  // 获取 Topic 名称
  if (!getInput("status_topic", status_topic_)) {
    status_topic_ = "/referee/status";
  }

  // 创建 ROS 2 节点（如果尚未创建）
  if (!node_) {
    node_ = rclcpp::Node::make_shared("check_referee_status_bt_node");
  }

  // 创建订阅者
  status_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
    status_topic_,
    rclcpp::SensorDataQoS(),
    std::bind(&CheckRefereeStatus::statusCallback, this, std::placeholders::_1));

  RCLCPP_INFO(
    node_->get_logger(),
    "[CheckRefereeStatus] 已订阅裁判系统状态 Topic: %s",
    status_topic_.c_str());

  initialized_ = true;
}

void CheckRefereeStatus::statusCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  is_weakened_.store(msg->data);
  status_received_.store(true);
}

BT::NodeStatus CheckRefereeStatus::tick()
{
  // 延迟初始化订阅者
  initializeSubscriber();

  // 处理 ROS 2 回调
  if (node_) {
    rclcpp::spin_some(node_);
  }

  // 检查是否收到状态数据
  if (!status_received_.load()) {
    // 首次未收到数据，等待一小段时间
    auto start_time = std::chrono::steady_clock::now();
    while (!status_received_.load()) {
      rclcpp::spin_some(node_);
      auto elapsed = std::chrono::steady_clock::now() - start_time;
      if (elapsed > kSubscriptionTimeout) {
        RCLCPP_WARN_THROTTLE(
          node_->get_logger(),
          *node_->get_clock(),
          5000,  // 5秒节流
          "[CheckRefereeStatus] 等待裁判系统状态数据超时，假设状态正常");
        return BT::NodeStatus::FAILURE;  // 假设状态正常，继续战斗
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  // 获取当前虚弱状态
  bool weakened = is_weakened_.load();

  // 判断是否处于虚弱状态
  if (weakened) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      1000,  // 1秒节流
      "[CheckRefereeStatus] 检测到虚弱状态! -> 触发解控撤退");
    return BT::NodeStatus::SUCCESS;  // 需要解控
  }

  RCLCPP_DEBUG(
    node_->get_logger(),
    "[CheckRefereeStatus] 状态正常");
  return BT::NodeStatus::FAILURE;  // 状态正常，继续战斗
}

}  // namespace cubot_guard_behavior_tree

// =============================================================================
// BT Plugin Registration (BT.CPP V4)
// =============================================================================
#include "behaviortree_cpp/bt_factory.h"

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<cubot_guard_behavior_tree::CheckRefereeStatus>(
    "CheckRefereeStatus");
}
