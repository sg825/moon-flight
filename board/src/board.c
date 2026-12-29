/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2022-03-28     shelton      first version
 */

#include "board.h"

#include "at32f435_437_wk_config.h"

void system_clock_config(void)
{
    wk_system_clock_config();
}
