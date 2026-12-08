// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The topic verdict: loads the installed type support of one announced
// topic and checks the MCU's hash against it ([SES-16], [CTL-12], [CTL-13]).
// The service verdict below does the same for one announced service
// ([SVR-7]).
#ifndef R2S_BRIDGE__TYPE_SUPPORT_HPP_
#define R2S_BRIDGE__TYPE_SUPPORT_HPP_

#include <cstdint>
#include <functional>
#include <map>
#include <string>

#include "r2s_bridge/session.hpp"

namespace r2s_bridge
{

/// The TOPIC_STATUS verdict for one announced topic.
/**
 * ok when the installed hash matches, unknown type when the type does not
 * load, hash mismatch otherwise. Never throws; a failed load is verdict
 * 1. Needs no node: it opens the installed library and closes it again
 * when done.
 *
 * \param[in] info the announced topic to judge.
 * \return The verdict, one of the kTopicStatus codes.
 */
std::uint8_t resolve_topic_type(const TopicInfo & info);

/// The SVC_STATUS verdict for one announced service.
/**
 * Ok when the installed service hash matches, unknown type when the service
 * type does not load, hash mismatch otherwise. Never throws; a failed load
 * is verdict 1. Needs no node: it opens the installed library and closes
 * it again when done.
 *
 * \param[in] info the announced service to judge.
 * \return The verdict, one of the kServiceStatus codes.
 */
std::uint8_t resolve_service_type(const ServiceInfo & info);

/// The ACT_STATUS verdict for one announced action.
/**
 * Ok when the installed action hash matches, unknown type when the action
 * type does not load, hash mismatch otherwise. Never throws; a failed load
 * is verdict 1. Needs no node: it opens the installed library and closes
 * it again when done.
 *
 * \param[in] info the announced action to judge.
 * \return The verdict, one of the kActionStatus codes.
 */
std::uint8_t resolve_action_type(const ActionInfo & info);

/// The verdict cache behind every handshake ([SES-38]).
/**
 * One entry per type name and announced hash, kept for the life of the
 * bridge: every re-handshake reuses the stored verdict instead of loading
 * the type support again. Refusals are verdicts like any other, so an
 * unknown type loads once too. No lock of its own: every call runs under
 * the session lock.
 */
class TypeVerdictCache
{
public:
  /// Loads one topic verdict on a cache miss.
  using TopicLoader = std::function<std::uint8_t(const TopicInfo &)>;
  /// Loads one service verdict on a cache miss.
  using ServiceLoader = std::function<std::uint8_t(const ServiceInfo &)>;
  /// Loads one action verdict on a cache miss.
  using ActionLoader = std::function<std::uint8_t(const ActionInfo &)>;

  /// The cached verdict for one announced topic.
  /**
   * The loader runs once per type name and hash; every later call with
   * the same name and hash answers from the cache.
   *
   * \param[in] info the announced topic to judge.
   * \param[in] load the loader for a cache miss.
   * \return The verdict, one of the kTopicStatus codes.
   */
  std::uint8_t resolve_topic(const TopicInfo & info, TopicLoader load);

  /// The cached verdict for one announced service.
  /**
   * The loader runs once per type name and hash; every later call with
   * the same name and hash answers from the cache.
   *
   * \param[in] info the announced service to judge.
   * \param[in] load the loader for a cache miss.
   * \return The verdict, one of the kServiceStatus codes.
   */
  std::uint8_t resolve_service(const ServiceInfo & info, ServiceLoader load);

  /// The cached verdict for one announced action.
  /**
   * The loader runs once per type name and hash; every later call with
   * the same name and hash answers from the cache.
   *
   * \param[in] info the announced action to judge.
   * \param[in] load the loader for a cache miss.
   * \return The verdict, one of the kActionStatus codes.
   */
  std::uint8_t resolve_action(const ActionInfo & info, ActionLoader load);

  /// Drops every cached verdict.
  void clear();

private:
  std::map<std::string, std::uint8_t> verdicts_;
};

}  // namespace r2s_bridge

#endif  // R2S_BRIDGE__TYPE_SUPPORT_HPP_
