// Registers the online evaluator as a component (and the mot_evaluator executable).
//
//   ros2 launch bagbridge_eval evaluate_tracking.launch.py bag:=/data/.../tracked_people/ctdet_dla/1_1.bag

#include "bagbridge_eval/mot_evaluator_node.hpp"

#include <rclcpp_components/register_node_macro.hpp>

RCLCPP_COMPONENTS_REGISTER_NODE(bagbridge_eval::MotEvaluatorNode)
