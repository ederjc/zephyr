/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/poweroff.h>

#include <cmsis_core.h>
#include <cy_syspm.h>

void z_sys_poweroff(void)
{
	/* Hibernate keeps only the backup domain and the wakeup logic; any
	 * wakeup (pin, RTC alarm or XRES) restarts the device through reset.
	 */
	(void)Cy_SysPm_SystemEnterHibernate();

	/* A registered SysPm callback can veto entry, and this must not return. */
	for (;;) {
		__WFI();
	}
}
