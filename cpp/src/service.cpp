// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* service: the registry behind the ROS 2-named service API. It holds the
 * RAM service table the core announces and the records the request pump
 * dispatches through. The core itself keeps no function pointer; the
 * callbacks live here. Without R2S_WITH_SERVICES the core carries no
 * services channel, so this stays an empty translation unit and the
 * sketches that need none are untouched. */
/* A staged library enables this channel in its r2s_config.h, which the IDE
 * route compiles with and no flag reaches, so the guard below reads the
 * config before anything else. */
#include "r2s/r2s_arch.h"

#ifdef R2S_WITH_SERVICES

#include "r2s/service.hpp"

#include "r2s/registry.hpp"
#include "r2s/r2s_services.h"

/* The RAM the services cost, named so a size report can find it: the table
 * the core announces, and the records beside it. */
extern "C" {
r2s_service_t r2s_service_table[R2S_SERVICE_MAX_COUNT];
}

/* One server's typed dispatch, kept beside the entry it announces. */
struct service_server_record
{
  void *server;
  void (*dispatch_request)(void *, uint8_t, uint8_t, const uint8_t *, uint16_t);
  void (*dispatch_flush)(void *);
};

extern "C" {
service_server_record r2s_service_servers[R2S_SERVICE_MAX_COUNT];
}

namespace
{
/* The registry: the entries the table holds and the flag the firmware
 * asks about. The bound lives in the shared helper, so every channel
 * refuses post-bind registration through the same flag. */
struct registry
{
  uint8_t count;
  uint8_t error;
};

registry reg;
/* One frame-sized scratch buffer for the channel: every server encodes
 * its pending answer here at flush time, and the pump takes requests
 * here, so the channel carries one buffer no matter how many servers the
 * firmware serves. */
uint8_t scratch[R2S_MAX_FRAME];
} // namespace

namespace r2s
{
namespace service
{
namespace detail
{
uint8_t register_server(
  const void *owner, const char *service_name, const char *type_name,
  const uint8_t *type_hash, void *record,
  void (*dispatch_request)(void *, uint8_t, uint8_t, const uint8_t *, uint16_t),
  void (*dispatch_flush)(void *))
{
  uint8_t i;
  r2s_service_t entry;

  if (!r2s::detail::registry_admit(owner, reg.error)) {
    return 0xFFu;
  }
  if (reg.count >= R2S_SERVICE_MAX_COUNT) {
    reg.error = 1u;
    return 0xFFu;
  }
  if (service_name == nullptr || type_name == nullptr || type_hash == nullptr ||
    record == nullptr || dispatch_request == nullptr || dispatch_flush == nullptr)
  {
    reg.error = 1u;
    return 0xFFu;
  }
  for (i = 0u; i < 8u; i++) {
    entry.type_hash[i] = type_hash[i];
  }
  entry.type_name = type_name;
  entry.service_name = service_name;
  entry.role = R2S_SVC_SERVER;
  r2s_service_table[reg.count] = entry;
  if (r2s_services_configure_ram(r2s_service_table, (uint8_t)(reg.count + 1u)) != R2S_OK) {
    reg.error = 1u;
    return 0xFFu;
  }
  r2s_service_servers[reg.count].server = record;
  r2s_service_servers[reg.count].dispatch_request = dispatch_request;
  r2s_service_servers[reg.count].dispatch_flush = dispatch_flush;
  return reg.count++;
}

void unregister_server(uint8_t index)
{
  if (index >= reg.count) {
    return;
  }
  r2s_service_servers[index].server = NULL;
  r2s_service_servers[index].dispatch_request = NULL;
  r2s_service_servers[index].dispatch_flush = NULL;
  if (r2s::detail::registry_is_bound()) {
    reg.error = 1u;
  }
}

uint8_t register_client(
  const void *owner, const char *service_name, const char *type_name,
  const uint8_t *type_hash)
{
  uint8_t i = 0u;
  r2s_service_t entry = {};

  if (!r2s::detail::registry_admit(owner, reg.error)) {
    return 0xFFu;
  }
  if (reg.count >= R2S_SERVICE_MAX_COUNT) {
    reg.error = 1u;
    return 0xFFu;
  }
  if (service_name == nullptr || type_name == nullptr || type_hash == nullptr) {
    reg.error = 1u;
    return 0xFFu;
  }
  for (i = 0u; i < 8u; i++) {
    entry.type_hash[i] = type_hash[i];
  }
  entry.type_name = type_name;
  entry.service_name = service_name;
  entry.role = R2S_SVC_CLIENT;
  r2s_service_table[reg.count] = entry;
  if (r2s_services_configure_ram(r2s_service_table, (uint8_t)(reg.count + 1u)) != R2S_OK) {
    reg.error = 1u;
    return 0xFFu;
  }
  r2s_service_servers[reg.count].server = NULL;
  r2s_service_servers[reg.count].dispatch_request = NULL;
  r2s_service_servers[reg.count].dispatch_flush = NULL;
  return reg.count++;
}

bool registration_error(void)
{
  return reg.error != 0u;
}

uint8_t * scratch_buffer(void)
{
  return scratch;
}

void pump_services(void)
{
  uint8_t i;

  for (i = 0u; i < reg.count; i++) {
    if (r2s_service_servers[i].dispatch_flush != NULL) {
      r2s_service_servers[i].dispatch_flush(r2s_service_servers[i].server);
    }
  }
  for (;; ) {
    uint8_t index = 0xFFu;
    uint8_t req_id = 0xFFu;
    uint16_t len = 0u;
    uint8_t j;

    /* Taken into the shared buffer: the dispatch decodes it into the
     * server's request value before anything encodes over it, and the
     * blocking call keeps its own stack buffer while this pump runs. */
    if (r2s_service_take_request(&index, &req_id, scratch, R2S_MAX_FRAME,
      &len) != R2S_OK)
    {
      return;
    }
    for (j = 0u; j < reg.count; j++) {
      if (j == index && r2s_service_servers[j].dispatch_request != NULL) {
        r2s_service_servers[j].dispatch_request(r2s_service_servers[j].server, index, req_id,
          scratch, len);
        break;
      }
    }
  }
}
} // namespace detail
} // namespace service
} // namespace r2s

#ifdef R2S_TESTING
extern "C" void r2s_service_test_reset(void)
{
  uint8_t i;

  for (i = 0u; i < R2S_SERVICE_MAX_COUNT; i++) {
    r2s_service_table[i].type_name = NULL;
    r2s_service_table[i].service_name = NULL;
    r2s_service_table[i].role = 0u;
    r2s_service_servers[i].server = NULL;
    r2s_service_servers[i].dispatch_request = NULL;
    r2s_service_servers[i].dispatch_flush = NULL;
  }
  reg.count = 0u;
  reg.error = 0u;
  r2s::detail::registry_test_reset();
}
#endif

#endif
