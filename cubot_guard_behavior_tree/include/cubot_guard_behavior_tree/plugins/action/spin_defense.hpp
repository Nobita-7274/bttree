/**
 * @file spin_defense.hpp
 * @brief 小陀螺防御状态动作节点 - 持续自转防御
 * 
 * 功能：
 * - 持续向状态话题发布模式字符串，通知底盘电控开启或关闭防御模式
 * - 始终返回 RUNNING 状态，使行为树驻留在此节点
 * - 直到被更高优先级分支（保命分支）打断
 * 
 * 战术用途：
 * - 在控制区内持续旋转，增加被击中难度
 * - 保持火力瞄准系统可以 360 度扫描敌人
 * 
 * BT.CPP V4 兼容 - 使用 StatefulActionNode
 */

#ifndef CUBOT_GUARD_BEHAVIOR_TREE__PLUGINS__ACTION__SPIN_DEFENSE_HPP_
#define CUBOT_GUARD_BEHAVIOR_TREE__PLUGINS__ACTION__SPIN_DEFENSE_HPP_

#include <string>
#include <memory>
#include <chrono>

#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace cubot_guard_behavior_tree
{

/**
 * @brief SpinDefense - 小陀螺防御状态动作节点
 * 
 * 输入端口:
 *   - target_mode: 通知底盘电控的目标模式 (默认: "spin_defense")
 *   - mode_cmd_topic: 状态指令 Topic (默认: /sentry/combat_mode)
 *   - publish_rate: 发布频率 (Hz，默认: 10.0)
 * 
 * 返回:
 *   - RUNNING: 持续执行自转
 *   - SUCCESS: 不会返回（除非被打断后 halt）
 *   - FAILURE: 初始化失败
 */
class SpinDefense : public BT::StatefulActionNode
{
public:
  /**
   * @brief 构造函数
   * @param name 节点名称
   * @param config 节点配置
   */
  SpinDefense(const std::string & name, const BT::NodeConfig & config);

  /**
   * @brief 析构函数
   */
  ~SpinDefense() override;

  /**
   * @brief 提供端口列表 (BT.CPP V4 必须实现)
   * @return 端口列表
   */
  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("target_mode", "spin_defense", "通知底盘电控的目标模式"),
      BT::InputPort<std::string>("mode_cmd_topic", "/sentry/combat_mode", "状态指令 Topic"),
      BT::InputPort<double>("publish_rate", 10.0, "状态指令发布频率 (Hz)"),
    };
  }

  /**
   * @brief 节点开始执行时调用
   * @return 节点状态
   */
  BT::NodeStatus onStart() override;

  /**
   * @brief 节点持续执行时调用
   * @return 节点状态
   */
  BT::NodeStatus onRunning() override;

  /**
   * @brief 节点被打断时调用
   */
  void onHalted() override;

private:
  /**
   * @brief 初始化 ROS 2 发布者
   * @return 是否成功
   */
  bool initializePublisher();

  /**
   * @brief 发布自转速度指令
   */
  void publishSpinCommand();

  /**
   * @brief 发布停止指令
   */
  void publishStopCommand();

  // ROS 2 节点与发布者
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_cmd_pub_;

  // 配置参数
  std::string target_mode_;
  std::string mode_cmd_topic_;
  double publish_rate_;
  
  // 状态
  bool initialized_;
  std::chrono::steady_clock::time_point last_publish_time_;
  std::chrono::microseconds publish_period_;
};

}  // namespace cubot_guard_behavior_tree

#endif  // CUBOT_GUARD_BEHAVIOR_TREE__PLUGINS__ACTION__SPIN_DEFENSE_HPP_
