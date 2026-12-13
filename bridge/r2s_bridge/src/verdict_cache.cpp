// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The verdict cache behind every handshake ([SES-38]): pure map logic over
// injected loaders, so the ROS-free mutation harness links it directly.
#include <map>
#include <string>

#include "r2s_bridge/type_support.hpp"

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
