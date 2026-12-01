// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// Spins the shipped Bridge component under a chosen executor, for ticket
// 719. The component library arrives through R2S_BENCH_COMPONENT_LIB (the
// installed libr2s_bridge_component.so the bridge build produces) and the
// executor through R2S_BENCH_EXECUTOR: `single` runs a single-threaded
// executor, the shipped behavior, while `events` runs rclcpp's
// EventsCBGExecutor with one thread. One thread keeps every callback
// serialized, so the link table and the session poll stay on the
// single-threaded contract the bridge relies on; the benchmark records
// which executor ran. R2S_BENCH_DIRECT builds the node with make_shared
// instead of the loader, as a cross-check that the loader path is sound.
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>

#include <class_loader/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp>
#include <rclcpp_components/node_factory.hpp>

#include "r2s_bridge/bridge.hpp"

namespace
{

std::string required_env(const char * name)
{
  const char * value = std::getenv(name);
  if (value == nullptr || value[0] == '\0') {
    throw std::runtime_error(std::string("executor_bridge: ") + name + " is not set");
  }
  return value;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const std::string library = required_env("R2S_BENCH_COMPONENT_LIB");
  const std::string executor = required_env("R2S_BENCH_EXECUTOR");

  class_loader::ClassLoader loader(library);
  const auto names = loader.getAvailableClasses<rclcpp_components::NodeFactory>();
  if (names.size() != 1u) {
    throw std::runtime_error("executor_bridge: expected one node factory");
  }
  // The wrapper owns the full node while the base interface only borrows
  // it: a temporary wrapper would destroy the Bridge at the semicolon and
  // leave the executor spinning a zombie base with no entities. Both stay
  // alive until shutdown, the way a component container keeps its nodes.
  rclcpp_components::NodeInstanceWrapper wrapper;
  std::shared_ptr<r2s_bridge::Bridge> owned;
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node;
  const char * direct = std::getenv("R2S_BENCH_DIRECT");
  if (direct != nullptr && direct[0] != '\0') {
    owned = std::make_shared<r2s_bridge::Bridge>();
    node = owned->get_node_base_interface();
    fprintf(stderr, "executor_bridge: direct node %s\n", node->get_name());
  } else {
    auto factory = loader.createInstance<rclcpp_components::NodeFactory>(names.front());
    wrapper = factory->create_node_instance(rclcpp::NodeOptions());
    node = wrapper.get_node_base_interface();
    fprintf(
      stderr, "executor_bridge: factory node %s/%s\n", node->get_name(), node->get_namespace());
  }

  if (executor == "single") {
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node);
    exec.spin();
  } else if (executor == "events") {
    rclcpp::executors::EventsCBGExecutor exec(rclcpp::ExecutorOptions(), 1u);
    exec.add_node(node);
    exec.spin();
  } else {
    throw std::runtime_error("executor_bridge: unknown executor '" + executor + "'");
  }
  rclcpp::shutdown();
  return 0;
}
