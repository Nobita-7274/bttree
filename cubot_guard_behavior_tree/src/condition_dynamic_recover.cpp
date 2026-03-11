/**
 * @file condition_dynamic_recover.cpp
 * @brief 动态回血条件节点实现
 *
 * 残局压哨模式：
 * - 比赛初期：回血需满 100%
 * - 比赛快结束：降低回血要求（动态阈值）以争取时间出战
 *
 * 公式: Target = min(100, remaining_time * endgame_hp_ratio)
 *
 * 滞回比较器 (Schmitt Trigger):
 * - 上升沿: hp >= target + hysteresis/2 -> 可出战
 * - 下降沿: hp <= target - hysteresis/2 -> 需回血
 */

#include "cubot_guard_behavior_tree/condition_dynamic_recover.hpp"

#include <algorithm>
#include <cmath>

namespace cubot_guard_behavior_tree
{

ConditionDynamicRecover::ConditionDynamicRecover(
  const std::string & name,
  const BT::NodeConfig & config)
: BT::ConditionNode(name, config),
  low_threshold_(20.0),
  default_high_threshold_(100.0),
  endgame_hp_ratio_(1.5),
  hysteresis_(5.0),
  need_recover_state_(true),
  is_first_tick_(true)
{
}

BT::NodeStatus ConditionDynamicRecover::tick()
{
  // ==========================================================================
  // 读取输入端口
  // ==========================================================================
  double hp = 0.0;
  double remaining_time = 180.0;  // 默认 3 分钟

  if (!getInput("hp", hp)) {
    // 如果读取失败，假设需要回血
    return BT::NodeStatus::SUCCESS;
  }

  getInput("match_remaining_time", remaining_time);
  getInput("low_threshold", low_threshold_);
  getInput("default_high_threshold", default_high_threshold_);
  getInput("endgame_hp_ratio", endgame_hp_ratio_);
  getInput("hysteresis", hysteresis_);

  // ==========================================================================
  // 低血量强制回血
  // ==========================================================================
  if (hp < low_threshold_) {
    need_recover_state_ = true;
    return BT::NodeStatus::SUCCESS;  // 需要回血
  }

  // ==========================================================================
  // 计算动态目标
  // ==========================================================================
  double target_hp = computeDynamicTarget(remaining_time);

  // ==========================================================================
  // 滞回比较器判断
  // ==========================================================================
  bool should_recover = schmittTrigger(hp, target_hp);

  if (should_recover) {
    return BT::NodeStatus::SUCCESS;  // 需要回血
  } else {
    return BT::NodeStatus::FAILURE;  // 可以出战
  }
}

double ConditionDynamicRecover::computeDynamicTarget(double remaining_time) const
{
  // ==========================================================================
  // 残局压哨公式
  // ==========================================================================
  //
  // 比赛剩余时间越少，血量要求越低
  //
  // 例如 endgame_hp_ratio = 1.5:
  //   - 剩余 180s: target = min(100, 180*1.5) = 100
  //   - 剩余 60s:  target = min(100, 60*1.5)  = 90
  //   - 剩余 30s:  target = min(100, 30*1.5)  = 45
  //   - 剩余 10s:  target = min(100, 10*1.5)  = 15
  //
  // ==========================================================================

  double dynamic_target = remaining_time * endgame_hp_ratio_;
  return std::clamp(dynamic_target, low_threshold_, default_high_threshold_);
}

bool ConditionDynamicRecover::schmittTrigger(double current_hp, double target_hp)
{
  // ==========================================================================
  // 滞回比较器 (Schmitt Trigger)
  // ==========================================================================
  //
  // 目的：防止在阈值附近反复切换状态
  //
  // 状态机:
  //   need_recover_state_ == true (正在回血/需要回血):
  //     - 当 hp >= target + hysteresis/2 时，切换到 false (可出战)
  //
  //   need_recover_state_ == false (可以出战):
  //     - 当 hp <= target - hysteresis/2 时，切换到 true (需回血)
  //
  // ==========================================================================

  double upper_threshold = target_hp + hysteresis_ / 2.0;
  double lower_threshold = target_hp - hysteresis_ / 2.0;

  // 首次执行时初始化状态
  if (is_first_tick_) {
    is_first_tick_ = false;
    need_recover_state_ = (current_hp < target_hp);
  }

  if (need_recover_state_) {
    // 当前状态：需要回血
    // 只有当血量超过上阈值时才切换
    if (current_hp >= upper_threshold) {
      need_recover_state_ = false;  // 血量够了，可以出战
    }
  } else {
    // 当前状态：可以出战
    // 只有当血量低于下阈值时才切换
    if (current_hp <= lower_threshold) {
      need_recover_state_ = true;  // 血量不够，需要回血
    }
  }

  return need_recover_state_;
}

}  // namespace cubot_guard_behavior_tree

// =============================================================================
// BT Plugin Registration
// =============================================================================
#include "behaviortree_cpp/bt_factory.h"

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<cubot_guard_behavior_tree::ConditionDynamicRecover>(
    "ConditionDynamicRecover");
}
