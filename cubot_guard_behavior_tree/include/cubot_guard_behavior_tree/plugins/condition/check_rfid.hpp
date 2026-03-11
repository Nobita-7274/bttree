/**
 * @file check_rfid.hpp
 * @brief RFID 踩点确认条件节点 - 监控场地交互模块卡状态
 * 
 * 功能：
 * - 订阅裁判系统 RFID 状态 Topic (/referee/rfid)
 * - 当检测到踩在己方补给区 RFID 时返回 SUCCESS
 * - 未检测到时返回 RUNNING，持续等待（带超时保护）
 * 
 * RoboMaster 2026 规则要求：
 * "此后,在其检测到己方补给区场地交互模块卡时,'虚弱'和无敌状态解除。"
 * 
 * BT.CPP V4 兼容
 */

#ifndef CUBOT_GUARD_BEHAVIOR_TREE__PLUGINS__CONDITION__CHECK_RFID_HPP_
#define CUBOT_GUARD_BEHAVIOR_TREE__PLUGINS__CONDITION__CHECK_RFID_HPP_

#include <string>
#include <memory>
#include <atomic>
#include <chrono>

#include "behaviortree_cpp/condition_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int8.hpp"

namespace cubot_guard_behavior_tree
{

/**
 * @brief CheckRFID - RFID 踩点确认条件节点
 * 
 * 输入端口:
 *   - status_topic: RFID 状态 Topic 名称 (默认: /referee/rfid)
 *   - timeout_ms: 等待超时时间 (毫秒，默认: 5000)
 *   - supply_zone_id: 己方补给区 RFID ID (默认: 1，0 表示使用布尔模式)
 * 
 * 返回:
 *   - SUCCESS: 已检测到己方补给区 RFID
 *   - RUNNING: 正在等待 RFID 检测
 *   - FAILURE: 等待超时，未检测到 RFID
 * 
 * 支持两种消息类型:
 *   1. std_msgs/Bool: true 表示检测到补给区
 *   2. std_msgs/UInt8: 数值匹配 supply_zone_id 表示检测到
 */
class CheckRFID : public BT::ConditionNode
{
public:
  /**
   * @brief 构造函数
   * @param name 节点名称
   * @param config 节点配置
   */
  CheckRFID(const std::string & name, const BT::NodeConfig & config);

  /**
   * @brief 析构函数
   */
  ~CheckRFID() override = default;

  /**
   * @brief 提供端口列表 (BT.CPP V4 必须实现)
   * @return 端口列表
   */
  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("status_topic", "/referee/rfid", 
        "RFID 状态 Topic"),
      BT::InputPort<int>("timeout_ms", 5000, 
        "等待超时时间 (毫秒)"),
      BT::InputPort<int>("supply_zone_id", 0, 
        "己方补给区 RFID ID (0 表示使用布尔模式)"),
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
   * @brief 布尔类型 RFID 状态回调函数
   * @param msg 状态消息 (true = 检测到补给区)
   */
  void rfidBoolCallback(const std_msgs::msg::Bool::SharedPtr msg);

  /**
   * @brief 数值类型 RFID 状态回调函数
   * @param msg 状态消息 (区域 ID)
   */
  void rfidUInt8Callback(const std_msgs::msg::UInt8::SharedPtr msg);

  // ROS 2 节点与订阅者
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr rfid_bool_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr rfid_uint8_sub_;

  // 状态变量
  std::atomic<bool> is_on_supply_zone_;
  std::atomic<bool> rfid_received_;
  
  // 配置
  std::string status_topic_;
  int timeout_ms_;
  int supply_zone_id_;
  bool initialized_;

  // 等待计时
  bool waiting_started_;
  std::chrono::steady_clock::time_point wait_start_time_;
};

}  // namespace cubot_guard_behavior_tree

#endif  // CUBOT_GUARD_BEHAVIOR_TREE__PLUGINS__CONDITION__CHECK_RFID_HPP_
