/**
 * @file check_rfid.cpp
 * @brief RFID 踩点确认条件节点实现
 * 
 * 实现细节：
 * - 支持布尔模式和数值模式两种 RFID 状态检测
 * - 使用原子变量保证线程安全
 * - 包含超时保护机制，避免机器人永远等待
 * - 超时后返回 FAILURE，行为树可以选择重新导航或采取其他措施
 * 
 * RoboMaster 场地交互模块说明：
 * - 补给区 RFID 用于确认机器人是否真正进入补给区
 * - Nav2 导航存在容差误差，需要 RFID 二次确认
 */

#include "cubot_guard_behavior_tree/plugins/condition/check_rfid.hpp"

#include <chrono>

namespace cubot_guard_behavior_tree
{

CheckRFID::CheckRFID(const std::string & name, const BT::NodeConfig & config)
: BT::ConditionNode(name, config),
  is_on_supply_zone_(false),
  rfid_received_(false),
  timeout_ms_(5000),
  supply_zone_id_(0),
  initialized_(false),
  waiting_started_(false)
{
}

void CheckRFID::initializeSubscriber()
{
  if (initialized_) {
    return;
  }

  // 获取参数
  if (!getInput("status_topic", status_topic_)) {
    status_topic_ = "/referee/rfid";
  }
  if (!getInput("timeout_ms", timeout_ms_)) {
    timeout_ms_ = 5000;
  }
  if (!getInput("supply_zone_id", supply_zone_id_)) {
    supply_zone_id_ = 0;
  }

  // 创建 ROS 2 节点
  if (!node_) {
    node_ = rclcpp::Node::make_shared("check_rfid_bt_node");
  }

  // 根据模式创建订阅者
  if (supply_zone_id_ == 0) {
    // 布尔模式：订阅 std_msgs/Bool
    rfid_bool_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      status_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&CheckRFID::rfidBoolCallback, this, std::placeholders::_1));
    
    RCLCPP_INFO(
      node_->get_logger(),
      "[CheckRFID] 使用布尔模式，已订阅 Topic: %s",
      status_topic_.c_str());
  } else {
    // 数值模式：订阅 std_msgs/UInt8
    rfid_uint8_sub_ = node_->create_subscription<std_msgs::msg::UInt8>(
      status_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&CheckRFID::rfidUInt8Callback, this, std::placeholders::_1));
    
    RCLCPP_INFO(
      node_->get_logger(),
      "[CheckRFID] 使用数值模式，已订阅 Topic: %s, 目标区域 ID: %d",
      status_topic_.c_str(),
      supply_zone_id_);
  }

  initialized_ = true;
}

void CheckRFID::rfidBoolCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  is_on_supply_zone_.store(msg->data);
  rfid_received_.store(true);
}

void CheckRFID::rfidUInt8Callback(const std_msgs::msg::UInt8::SharedPtr msg)
{
  // 检查当前区域 ID 是否匹配己方补给区
  is_on_supply_zone_.store(static_cast<int>(msg->data) == supply_zone_id_);
  rfid_received_.store(true);
}

BT::NodeStatus CheckRFID::tick()
{
  // 延迟初始化订阅者
  initializeSubscriber();

  // 处理 ROS 2 回调
  if (node_) {
    rclcpp::spin_some(node_);
  }

  // 首次 tick 时开始计时
  if (!waiting_started_) {
    waiting_started_ = true;
    wait_start_time_ = std::chrono::steady_clock::now();
    RCLCPP_INFO(
      node_->get_logger(),
      "[CheckRFID] 开始等待 RFID 检测，超时时间: %d ms",
      timeout_ms_);
  }

  // 检查是否收到 RFID 数据
  if (rfid_received_.load()) {
    // 检查是否在补给区
    if (is_on_supply_zone_.load()) {
      RCLCPP_INFO(
        node_->get_logger(),
        "[CheckRFID] 已检测到己方补给区 RFID，确认踩点成功!");
      
      // 重置状态，为下次使用做准备
      waiting_started_ = false;
      is_on_supply_zone_.store(false);
      
      return BT::NodeStatus::SUCCESS;
    }
  }

  // 检查超时
  auto now = std::chrono::steady_clock::now();
  auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
    now - wait_start_time_);
  
  if (elapsed.count() >= timeout_ms_) {
    RCLCPP_WARN(
      node_->get_logger(),
      "[CheckRFID] 等待 RFID 超时 (%d ms)，可能未正确进入补给区!",
      timeout_ms_);
    
    // 重置状态
    waiting_started_ = false;
    
    return BT::NodeStatus::FAILURE;
  }

  // 继续等待
  RCLCPP_DEBUG_THROTTLE(
    node_->get_logger(),
    *node_->get_clock(),
    500,  // 500ms 节流
    "[CheckRFID] 正在等待 RFID 检测... (已等待 %ld ms)",
    elapsed.count());

  return BT::NodeStatus::RUNNING;
}

}  // namespace cubot_guard_behavior_tree

// =============================================================================
// BT Plugin Registration (BT.CPP V4)
// =============================================================================
#include "behaviortree_cpp/bt_factory.h"

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<cubot_guard_behavior_tree::CheckRFID>("CheckRFID");
}
