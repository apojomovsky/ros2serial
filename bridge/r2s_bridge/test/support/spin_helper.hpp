// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// One spin of one test node. rclcpp::spin_some(node) is deprecated on
// Rolling in favour of an executor the caller owns, so the tests spin
// through this helper instead: a fresh single-threaded executor per call
// matches what the free function did, keeping each call independent.
#ifndef SUPPORT__SPIN_HELPER_HPP_
#define SUPPORT__SPIN_HELPER_HPP_

#include <chrono>
#include <memory>
#include <type_traits>

#include <rclcpp/rclcpp.hpp>

namespace r2s_bridge
{
namespace test
{

// Spins the node until its ready callbacks run, through an executor this
// call owns. Named spin_node because rclcpp already declares spin_some for
// these argument types, which would make that name ambiguous here.
inline void spin_node(rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.spin_some(std::chrono::milliseconds(0));
}

// Nodes held as rclcpp::Node forward to the interface overload above.
inline void spin_node(rclcpp::Node::SharedPtr node)
{
  spin_node(node->get_node_base_interface());
}

// Node subclasses such as the bridge forward the same way, so every test
// node type resolves to exactly one overload.
template<typename NodeT>
inline typename std::enable_if<std::is_base_of<rclcpp::Node, NodeT>::value>::type
spin_node(std::shared_ptr<NodeT> node)
{
  spin_node(node->get_node_base_interface());
}

}  // namespace test
}  // namespace r2s_bridge

#endif  // SUPPORT__SPIN_HELPER_HPP_
