/**
 * @file check_hp.hpp
 * @brief 血量检测条件节点 - 监控裁判系统血量数据
 * 
 * 功能：
 * - 订阅裁判系统血量 Topic (/referee/hp)
 * - 当血量 <= 阈值时返回 SUCCESS，触发保命逻辑
 * - 当血量 > 阈值时返回 FAILURE，继续执行其他分支
 * 
 * BT.CPP V4 兼容
 */

#ifndef CUBOT_GUARD_BEHAVIOR_TREE__PLUGINS__CONDITION__CHECK_HP_HPP_
#define CUBOT_GUARD_BEHAVIOR_TREE__PLUGINS__CONDITION__CHECK_HP_HPP_

#include <string>
#include <memory>
#include <atomic>
#include <chrono>

#include "behaviortree_cpp/condition_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"

namespace cubot_guard_behavior_tree
{

/**
 * @brief CheckHP - 血量检测条件节点
 * 
 * 输入端口:
 *   - hp_threshold: 血量阈值，当血量 <= 此值时返回 SUCCESS
 *   - hp_topic: 血量 Topic 名称 (默认: /referee/hp)
 * 
 * 返回:
 *   - SUCCESS: 血量 <= 阈值，需要撤退回血
 *   - FAILURE: 血量 > 阈值，可以继续战斗
 */
class CheckHP : public BT::ConditionNode
{
public:
  /**
   * @brief 构造函数
   * @param name 节点名称
   * @param config 节点配置
   */
  CheckHP(const std::string & name, const BT::NodeConfig & config);

  /**
   * @brief 析构函数
   */
  ~CheckHP() override = default;

  /**
   * @brief 提供端口列表 (BT.CPP V4 必须实现)
   * @return 端口列表
   */
  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<int>("hp_threshold", 140, "血量阈值，低于或等于此值触发撤退"),
      BT::InputPort<std::string>("hp_topic", "/referee/hp", "裁判系统血量 Topic"),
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
   * @brief 血量回调函数
   * @param msg 血量消息
   */
  void hpCallback(const std_msgs::msg::Int32::SharedPtr msg);

  // ROS 2 节点与订阅者
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr hp_sub_;

  // 状态变量
  std::atomic<int> current_hp_;
  std::atomic<bool> hp_received_;
  
  // 配置
  std::string hp_topic_;
  bool initialized_;

  // 超时配置
  static constexpr int kDefaultHP = 600;  // 默认满血值
  static constexpr auto kSubscriptionTimeout = std::chrono::seconds(2);
};

}  // namespace cubot_guard_behavior_tree

#endif  // CUBOT_GUARD_BEHAVIOR_TREE__PLUGINS__CONDITION__CHECK_HP_HPP_
