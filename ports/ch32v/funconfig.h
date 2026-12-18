// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* ch32fun configuration for the ros2serial CH32V003/CH32V002 firmware.
 * Included by the vendored ch32fun.h on every target build and on the
 * host test. The parts run at 48 MHz from the internal oscillator
 * through the fixed x2 PLL; the firmware never prints, so both printf
 * paths stay off and the null stubs keep _write linked. */
#ifndef R2S_CH32V_FUNCONFIG_H
#define R2S_CH32V_FUNCONFIG_H

#define FUNCONF_USE_HSI 1
#define FUNCONF_USE_PLL 1
#define FUNCONF_SYSTEM_CORE_CLOCK 48000000
#define FUNCONF_USE_DEBUGPRINTF 0
#define FUNCONF_USE_UARTPRINTF 0
#define FUNCONF_NULL_PRINTF 1

#endif
