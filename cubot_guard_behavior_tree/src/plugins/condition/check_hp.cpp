/**
 * @file check_hp.cpp
 * @brief 血量检测条件节点实现
 * 
 * 实现细节：
 * - 使用原子变量保证线程安全
 * - 包含订阅超时处理机制
 * - 首次未收到数据时返回 FAILURE（假设血量充足）
 */

#include "cubot_guard_behavior_tree/plugins/condition/check_hp.hpp"

#include <chrono>

namespace cubot_guard_behavior_tree
{

CheckHP::CheckHP(const std::string & name, const BT::NodeConfig & config)
: BT::ConditionNode(name, config),
  current_hp_(kDefaultHP),
  hp_received_(false),
  initialized_(false)
{
}

void CheckHP::initializeSubscriber()
{
  if (initialized_) {
    return;
  }

  // 获取 Topic 名称
  if (!getInput("hp_topic", hp_topic_)) {
    hp_topic_ = "/referee/hp";
  }

  // 创建 ROS 2 节点（如果尚未创建）
  if (!node_) {
    node_ = rclcpp::Node::make_shared("check_hp_bt_node");
  }

  // 创建订阅者
  hp_sub_ = node_->create_subscription<std_msgs::msg::Int32>(
    hp_topic_,
    rclcpp::SensorDataQoS(),
    std::bind(&CheckHP::hpCallback, this, std::placeholders::_1));

  RCLCPP_INFO(
    node_->get_logger(),
    "[CheckHP] 已订阅血量 Topic: %s",
    hp_topic_.c_str());

  initialized_ = true;
}

void CheckHP::hpCallback(const std_msgs::msg::Int32::SharedPtr msg)
{
  current_hp_.store(msg->data);
  hp_received_.store(true);
}

BT::NodeStatus CheckHP::tick()
{
  // 延迟初始化订阅者
  initializeSubscriber();

  // 处理 ROS 2 回调
  if (node_) {
    rclcpp::spin_some(node_);
  }

  // 获取血量阈值
  int hp_threshold = 140;
  if (!getInput("hp_threshold", hp_threshold)) {
    RCLCPP_WARN_ONCE(
      node_->get_logger(),
      "[CheckHP] 未能获取 hp_threshold 参数，使用默认值: %d",
      hp_threshold);
  }

  // 检查是否收到血量数据
  if (!hp_received_.load()) {
    // 首次未收到数据，等待一小段时间
    auto start_time = std::chrono::steady_clock::now();
    while (!hp_received_.load()) {
      rclcpp::spin_some(node_);
      auto elapsed = std::chrono::steady_clock::now() - start_time;
      if (elapsed > kSubscriptionTimeout) {
        RCLCPP_WARN_THROTTLE(
          node_->get_logger(),
          *node_->get_clock(),
          5000,  // 5秒节流
          "[CheckHP] 等待血量数据超时，假设血量充足");
        return BT::NodeStatus::FAILURE;  // 假设血量充足，继续战斗
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  // 获取当前血量
  int hp = current_hp_.load();

  // 判断是否需要撤退
  if (hp <= hp_threshold) {
    RCLCPP_INFO_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      1000,  // 1秒节流
      "[CheckHP] 血量过低! 当前: %d, 阈值: %d -> 触发撤退",
      hp, hp_threshold);
    return BT::NodeStatus::SUCCESS;  // 需要撤退
  }

  RCLCPP_DEBUG(
    node_->get_logger(),
    "[CheckHP] 血量正常: %d > %d",
    hp, hp_threshold);
  return BT::NodeStatus::FAILURE;  // 血量充足，继续战斗
}

}  // namespace cubot_guard_behavior_tree

// =============================================================================
// BT Plugin Registration (BT.CPP V4)
// =============================================================================
#include "behaviortree_cpp/bt_factory.h"

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<cubot_guard_behavior_tree::CheckHP>("CheckHP");
}
