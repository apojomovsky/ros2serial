// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The topic verdict: type support loading and hash check, through the
// installed rosidl_typesupport_cpp library.
#include "r2s_bridge/type_support.hpp"

#include <algorithm>
#include <exception>
#include <map>
#include <memory>
#include <string>

#include "r2s_bridge/action_types.hpp"
#include "rclcpp/typesupport_helpers.hpp"
#include "rcpputils/shared_library.hpp"

namespace r2s_bridge
{
namespace
{

// One cache key per verdict kind: the kind byte, the type name and the
// announced hash, so a new hash or a new name loads again ([SES-38]).
std::string cache_key(
  char kind, const std::string & type_name,
  const std::array<std::uint8_t, 8> & type_hash)
{
  std::string key;
  key.reserve(type_name.size() + 9u);
  key.push_back(kind);
  key.append(type_name);
  key.append(reinterpret_cast<const char *>(type_hash.data()), type_hash.size());
  return key;
}  // GCOV_EXCL_LINE: the body runs at every call, the brace never counts

}  // namespace

std::uint8_t resolve_topic_type(const TopicInfo & info)
{
  try {
    // The library stays loaded while the handle is read below; the H6
    // converter keeps its own libraries for the plans it caches.
    const std::shared_ptr<rcpputils::SharedLibrary> library =
      rclcpp::get_typesupport_library(info.type_name, "rosidl_typesupport_cpp");
    // Both calls throw when the type does not load, so a null check
    // would never fire; the catch below is the only error path.
    const rosidl_message_type_support_t *handle =
      rclcpp::get_message_typesupport_handle(info.type_name, "rosidl_typesupport_cpp", *library);
    const rosidl_type_hash_t *installed = handle->get_type_hash_func(handle);
    // Only the 8 wire bytes decide ([CTL-12]); the other 24 are ignored.
    const bool matches =
      std::equal(info.type_hash.begin(), info.type_hash.end(), std::begin(installed->value));
    return matches ? kTopicStatusOk : kTopicStatusHashMismatch;
  } catch (const std::exception &) {
    // A malformed name, a missing package and an unloadable library all
    // refuse the topic the same way ([CTL-13]).
    return kTopicStatusUnknownType;
  }
}

std::uint8_t resolve_service_type(const ServiceInfo & info)
{
  try {
    const std::shared_ptr<rcpputils::SharedLibrary> library =
      rclcpp::get_typesupport_library(info.type_name, "rosidl_typesupport_cpp");
    const rosidl_service_type_support_t *handle =
      rclcpp::get_service_typesupport_handle(info.type_name, "rosidl_typesupport_cpp", *library);
    const rosidl_type_hash_t *installed = handle->get_type_hash_func(handle);
    // Only the 8 wire bytes decide ([CTL-12]); the other 24 are ignored.
    const bool matches =
      std::equal(info.type_hash.begin(), info.type_hash.end(), std::begin(installed->value));
    return matches ? kServiceStatusOk : kServiceStatusHashMismatch;
  } catch (const std::exception &) {
    // A malformed name, a missing package and an unloadable library all
    // refuse the service the same way ([SVR-7]).
    return kServiceStatusUnknownType;
  }
}

std::uint8_t resolve_action_type(const ActionInfo & info)
{
  try {
    const ActionTypes types(info.type_name);
    const std::array<std::uint8_t, 8> installed = types.type_hash();
    // Only the 8 wire bytes decide ([CTL-12]); the other 24 are ignored.
    const bool matches = std::equal(
      info.type_hash.begin(), info.type_hash.end(), installed.begin());
    return matches ? kActionStatusOk : kActionStatusHashMismatch;
  } catch (const std::exception &) {  // GCOV_EXCL_BR_LINE: body runs, arc miscounted
    // A malformed name, a missing package and an unloadable library all
    // refuse the action the same way ([ACT-7]).
    return kActionStatusUnknownType;
  }
}

std::uint8_t TypeVerdictCache::resolve_topic(const TopicInfo & info, TopicLoader load)
{
  const auto found = verdicts_.find(cache_key('t', info.type_name, info.type_hash));
  if (found != verdicts_.end()) {
    return found->second;
  }
  const std::uint8_t verdict = load(info);
  verdicts_.emplace(cache_key('t', info.type_name, info.type_hash), verdict);
  return verdict;
}

std::uint8_t TypeVerdictCache::resolve_service(const ServiceInfo & info, ServiceLoader load)
{
  const auto found = verdicts_.find(cache_key('s', info.type_name, info.type_hash));
  if (found != verdicts_.end()) {
    return found->second;
  }
  const std::uint8_t verdict = load(info);
  verdicts_.emplace(cache_key('s', info.type_name, info.type_hash), verdict);
  return verdict;
}

std::uint8_t TypeVerdictCache::resolve_action(const ActionInfo & info, ActionLoader load)
{
  const auto found = verdicts_.find(cache_key('a', info.type_name, info.type_hash));
  if (found != verdicts_.end()) {
    return found->second;
  }
  const std::uint8_t verdict = load(info);
  verdicts_.emplace(cache_key('a', info.type_name, info.type_hash), verdict);
  return verdict;
}

void TypeVerdictCache::clear()
{
  verdicts_.clear();
}

}  // namespace r2s_bridge
