/**
 * @file check_referee_status.hpp
 * @brief 裁判系统状态检测条件节点 - 监控虚弱状态
 * 
 * 功能：
 * - 订阅裁判系统状态 Topic (/referee/status)
 * - 当处于虚弱状态时返回 SUCCESS，触发解控逻辑
 * - 当状态正常时返回 FAILURE，继续执行其他分支
 * 
 * RoboMaster 2026 新规：虚弱状态需要回补给区解控
 * 
 * BT.CPP V4 兼容
 */

#ifndef CUBOT_GUARD_BEHAVIOR_TREE__PLUGINS__CONDITION__CHECK_REFEREE_STATUS_HPP_
#define CUBOT_GUARD_BEHAVIOR_TREE__PLUGINS__CONDITION__CHECK_REFEREE_STATUS_HPP_

#include <string>
#include <memory>
#include <atomic>
#include <chrono>

#include "behaviortree_cpp/condition_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace cubot_guard_behavior_tree
{

/**
 * @brief CheckRefereeStatus - 裁判系统状态检测条件节点
 * 
 * 输入端口:
 *   - status_topic: 裁判系统状态 Topic 名称 (默认: /referee/status)
 * 
 * 返回:
 *   - SUCCESS: 处于虚弱状态，需要回补给区解控
 *   - FAILURE: 状态正常，可以继续战斗
 */
class CheckRefereeStatus : public BT::ConditionNode
{
public:
  /**
   * @brief 构造函数
   * @param name 节点名称
   * @param config 节点配置
   */
  CheckRefereeStatus(const std::string & name, const BT::NodeConfig & config);

  /**
   * @brief 析构函数
   */
  ~CheckRefereeStatus() override = default;

  /**
   * @brief 提供端口列表 (BT.CPP V4 必须实现)
   * @return 端口列表
   */
  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("status_topic", "/referee/status", 
        "裁判系统虚弱状态 Topic (std_msgs/Bool)"),
    };
  }

  /**
   * @brief 节点执行逻辑
   * @return 节点状态
   */
  BT::NodeStatus tick() override;

private:
  /**
   * @brief 初始化 ROS 2 订阅者
   */
  void initializeSubscriber();

  /**
   * @brief 状态回调函数
   * @param msg 状态消息 (true = 虚弱状态)
   */
  void statusCallback(const std_msgs::msg::Bool::SharedPtr msg);

  // ROS 2 节点与订阅者
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr status_sub_;

  // 状态变量
  std::atomic<bool> is_weakened_;
  std::atomic<bool> status_received_;
  
  // 配置
  std::string status_topic_;
  bool initialized_;

  // 超时配置
  static constexpr auto kSubscriptionTimeout = std::chrono::seconds(2);
};

}  // namespace cubot_guard_behavior_tree

#endif  // CUBOT_GUARD_BEHAVIOR_TREE__PLUGINS__CONDITION__CHECK_REFEREE_STATUS_HPP_
