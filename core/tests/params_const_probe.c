// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Must fail: a const parameter table cannot configure. The call below
 * passes a flash-placed table the way the old signature invited; the
 * writable signature refuses it under -Werror. The ctest check beside it
 * passes only when this file does not compile. */
#include "r2s/r2s.h"
#include "r2s/r2s_params.h"

static const r2s_param_t params_const_probe_table[] = {
  {"led", R2S_PARAM_BOOL, 0u, 0u, {.b = 1u}, {.b = 0u}},
};

int main(void)
{
  return (int)r2s_params_configure(params_const_probe_table, 1u);
}
