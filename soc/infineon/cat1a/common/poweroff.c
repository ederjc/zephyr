/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/sys/poweroff.h>

#include <cmsis_core.h>
#include <cy_syspm.h>
#include <cy_syslib.h>

LOG_MODULE_REGISTER(soc_poweroff, CONFIG_SOC_LOG_LEVEL);

/* A registered SysPm callback, such as the RTC's while a backup-domain write
 * is synchronized, rejects Hibernate only for a few low-frequency clock cycles.
 */
#define POWEROFF_ENTRY_ATTEMPTS   10U
#define POWEROFF_RETRY_DELAY_MS   1U
/* Generous bound for the transition after the Hibernate request. */
#define POWEROFF_ENTRY_TIMEOUT_MS 100U

void z_sys_poweroff(void)
{
	cy_en_syspm_status_t status = CY_SYSPM_FAIL;

	/* Hibernate keeps only the backup domain and the wakeup logic; any
	 * wakeup (pin, RTC alarm or XRES) restarts the device through reset.
	 */
	for (uint32_t attempt = 0U; attempt < POWEROFF_ENTRY_ATTEMPTS; attempt++) {
		status = Cy_SysPm_SystemEnterHibernate();
		if (status == CY_SYSPM_SUCCESS) {
			break;
		}
		Cy_SysLib_Delay(POWEROFF_RETRY_DELAY_MS);
	}

	if (status == CY_SYSPM_SUCCESS) {
		/* The I/O state is frozen and the transition is under way. */
		Cy_SysLib_Delay(POWEROFF_ENTRY_TIMEOUT_MS);
	}

	/* Hibernate was rejected or not entered. A reset is the only way out that
	 * does not depend on a wakeup source, and it is reported as a software reset.
	 */
	LOG_PANIC();
	LOG_ERR("Hibernate entry failed (%d), resetting", (int)status);
	NVIC_SystemReset();
}
