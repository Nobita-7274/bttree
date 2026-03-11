/**
 * @file condition_dynamic_recover.hpp
 * @brief 动态回血条件节点 - 残局压哨逻辑
 *
 * 业务逻辑：
 * - 比赛初期：回血需满 100%
 * - 比赛快结束：降低回血要求（动态阈值）以争取时间出战
 * - 使用滞回比较器 (Schmitt Trigger) 防止状态反复跳变
 */

#ifndef CUBOT_GUARD_BEHAVIOR_TREE__CONDITION_DYNAMIC_RECOVER_HPP_
#define CUBOT_GUARD_BEHAVIOR_TREE__CONDITION_DYNAMIC_RECOVER_HPP_

#include <string>

#include "behaviortree_cpp/condition_node.h"
#include "rclcpp/rclcpp.hpp"

namespace cubot_guard_behavior_tree
{

/**
 * @brief ConditionDynamicRecover - 动态回血条件节点
 *
 * 输入 (Blackboard):
 *   - hp: 当前血量百分比 (0-100)
 *   - match_remaining_time: 比赛剩余时间 (秒)
 *
 * 参数:
 *   - low_threshold: 低阈值，低于此值必须回血 (默认 20)
 *   - default_high_threshold: 默认高阈值 (默认 100)
 *   - endgame_hp_ratio: 残局血量系数 (默认 1.5)
 *   - hysteresis: 滞回宽度 (默认 5)
 *
 * 逻辑:
 *   动态目标 = min(100, remaining_time * endgame_hp_ratio)
 *   使用滞回比较器防止状态抖动
 *
 * 返回:
 *   - SUCCESS: 需要回血
 *   - FAILURE: 不需要回血，可以出战
 */
class ConditionDynamicRecover : public BT::ConditionNode
{
public:
  ConditionDynamicRecover(
    const std::string & name,
    const BT::NodeConfig & config);

  static BT::PortsList providedPorts()
  {
    return {
      // 输入端口 (从 Blackboard 读取)
      BT::InputPort<double>("hp", "当前血量百分比 (0-100)"),
      BT::InputPort<double>("match_remaining_time", "比赛剩余时间 (秒)"),

      // 参数端口
      BT::InputPort<double>("low_threshold", 20.0, "低阈值，低于此值必须回血"),
      BT::InputPort<double>("default_high_threshold", 100.0, "默认高阈值"),
      BT::InputPort<double>("endgame_hp_ratio", 1.5, "残局血量系数"),
      BT::InputPort<double>("hysteresis", 5.0, "滞回宽度"),
    };
  }

  BT::NodeStatus tick() override;

private:
  /**
   * @brief 计算动态血量目标
   * @param remaining_time 比赛剩余时间
   * @return 目标血量百分比
   */
  double computeDynamicTarget(double remaining_time) const;

  /**
   * @brief 滞回比较器
   * @param current_hp 当前血量
   * @param target_hp 目标血量
   * @return true 需要回血, false 可以出战
   */
  bool schmittTrigger(double current_hp, double target_hp);

  // 参数缓存
  double low_threshold_;
  double default_high_threshold_;
  double endgame_hp_ratio_;
  double hysteresis_;

  // 滞回状态
  bool need_recover_state_;
  bool is_first_tick_;
};

}  // namespace cubot_guard_behavior_tree

#endif  // CUBOT_GUARD_BEHAVIOR_TREE__CONDITION_DYNAMIC_RECOVER_HPP_
